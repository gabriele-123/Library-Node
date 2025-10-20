import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy  # For QoS settings
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

# Import API modules for drone control
from ros2_library.connect import connect, close_connection
from ros2_library.mode import set_mode
from ros2_library.arm import arm, disarm
from ros2_library.takeoff import takeoff
from ros2_library.land import land
from ros2_library.rth import rth
from ros2_library.rtl import rtl
from ros2_library.position import get_global_position
from ros2_library.goto import go_to
from ros2_library.move_xyz import move_xyz
from ros2_library.move_NED import move_NED
from ros2_library.yaw import set_yaw

from std_msgs.msg import String, Float64, Bool
from geometry_msgs.msg import Vector3  # Vector of three Float64 values
from std_srvs.srv import Trigger, SetBool

# Import custom service definitions
from ros2_library_interfaces.srv import Float32cust, Stringcust, Vector3cust

import subprocess
import socket
import threading

import sys


"""connection wifi control on shall ubuntu
def is_wifi_connected():
    try:
        result = subprocess.check_output(['iwgetid', '-r'], stderr=subprocess.STDOUT)
        ssid = result.decode().strip()
        return bool(ssid)
    except subprocess.CalledProcessError:
        return False
"""

#connection wifi control on windows system
def is_connected(host="8.8.8.8", port=53, timeout=3):
    try:
        socket.setdefaulttimeout(timeout)
        socket.socket(socket.AF_INET, socket.SOCK_STREAM).connect((host, port))
        return True
    except socket.error as ex:
        return False

class LibraryNode(Node):
    def __init__(self, namespace):
        super().__init__('library_node2')
        
        # callback groups for three threads
        self.services_topics_group = MutuallyExclusiveCallbackGroup()  # general topics and services
        self.position_group = MutuallyExclusiveCallbackGroup()         # for the timer that publish position 
        self.wifi_group = MutuallyExclusiveCallbackGroup()             # for the timer of checking wifi connection

        # Command queue management: event to allow/disable command callbacks and services
        # when i lose connection and do rth i let the queue empty by calling callbacks but not executing commands
        self.cmd_allowed = threading.Event()
        self.cmd_allowed.set() #flag True     

        #boolean variable to ensure that once the connection is lost a single rth is performed 
        #(ensure not loop until connection is re-established)
        self.rth_in_progress = False
        self.rth_height = 10.0 #default height for rth

        connection = connect("udp:0.0.0.0:14552")  # "0.0.0.0:14551" - "0.0.0.0:14530" - "udpout:192.168.0.159:14530"
        if connection[0]:  # if True --> connected with success
            self.the_connection = connection[1]

            # save the "home" position
            home_return = get_global_position(self.the_connection)
            if home_return[0]:
                self.home_position = home_return[1]

            # Service for mode change (custom String service)
            self.mode_server = self.create_service(Stringcust, namespace + 'change_mode', self.mode_callback, callback_group=self.services_topics_group)
            
            # Service for arm/disarm (standard SetBool service)
            self.arm_server = self.create_service(SetBool, namespace + 'arm_command', self.arm_callback, callback_group=self.services_topics_group)
            
            # Service for takeoff (custom Float32 service)
            self.takeoff_server = self.create_service(Float32cust, namespace + 'takeoff_command', self.takeoff_callback, callback_group=self.services_topics_group)
            
            # Service for landing (standard Trigger service)
            self.land_server = self.create_service(Trigger, namespace + 'land_command', self.land_callback, callback_group=self.services_topics_group)
            
            # Service for RTH (Return to Home and stay hovering) (standard Trigger service)
            self.rth_server = self.create_service(Trigger, namespace + 'rth_command', self.rth_callback, callback_group=self.services_topics_group)

            # Service for RTL (Return to Launch, return to home + land + disarm) (standard Trigger service)
            self.rtl_server = self.create_service(Trigger, namespace + 'rtl_command', self.rtl_callback, callback_group=self.services_topics_group)

            # Service for home position (the same for all nodes of the copter) (Vector3 service)
            self.home_pos_server = self.create_service(Vector3cust, namespace + 'home_position', self.home_pos_callback, callback_group=self.services_topics_group)

            
            # Publisher for Position with a Best Effort QoS profile
            position_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST
            )
            self.position_publisher = self.create_publisher(Vector3, namespace + 'get_position', position_qos, callback_group=self.position_group)
            timer_period = 0.1  # Publish every 100 ms
            # Timer for position publishing, thread callback group 'position_group'
            self.timer = self.create_timer(timer_period, self.publish_position, callback_group=self.position_group)

            # Subscribers using default (Reliable) QoS
            # Create a subscriber for the "goto_command" topic
            self.goto_subscriber = self.create_subscription(Vector3, namespace + 'goto_command', self.goto_callback, 10, callback_group=self.services_topics_group)
            
            # Create two subscribers for move commands (topics)
            self.movexyz_subscriber = self.create_subscription(Vector3, namespace + 'movexyz_command', self.movexyz_callback, 10, callback_group=self.services_topics_group)
            self.moveNED_subscriber = self.create_subscription(Vector3, namespace + 'moveNED_command', self.moveNED_callback, 10, callback_group=self.services_topics_group)
            
            # Create a subscriber for the "yaw_command" topic
            self.yaw_subscriber = self.create_subscription(Float64, namespace + 'yaw_command', self.yaw_callback, 10, callback_group=self.services_topics_group)
            
            # Publisher for the "end_command" for topics, it publishes when a topic movement command is terminated
            self.end_command_publisher = self.create_publisher(Bool, namespace + 'end_command', 10, callback_group=self.services_topics_group)

            # Timer for wifi connection control (every 2 seconds), thread callback group 'wifi_group'
            self.wifi_timer = self.create_timer(2.0, self.check_wifi_connection, callback_group=self.wifi_group)
        else:
            print(connection[1])  # print the error



    def mode_callback(self, request, response):
        if not self.cmd_allowed.is_set():
            response.success = False
            response.message = "change_mode ignored: system in RTH"
            return response
        string_mode = request.data
        return_value = set_mode(self.the_connection, string_mode)
        if return_value[0]:
            response.success = True
            response.message = f"MODE {string_mode}"
        else:
            response.success = False
            response.message = f"Library error: {return_value[1]}"
        return response

    def arm_callback(self, request, response):
        if not self.cmd_allowed.is_set():
            response.success = False
            response.message = "arm_command ignored: system in RTH"
            return response
        arm_request = request.data
        if arm_request:
            return_value = arm(self.the_connection)
            if return_value[0]:
                response.success = True
                response.message = "Armed"
            else:
                response.success = False
                response.message = f"Library error: {return_value[1]}"
        else:
            return_value = disarm(self.the_connection)
            if return_value[0]:
                response.success = True
                response.message = "Disarmed"
            else:
                response.success = False
                response.message = f"Library error: {return_value[1]}"
        return response

    def takeoff_callback(self, request, response):
        if not self.cmd_allowed.is_set():
            response.success = False
            response.message = "takeoff_command ignored: system in RTH"
            return response
        altitude = request.data
        return_value = takeoff(self.the_connection, altitude)
        if return_value[0]:
            response.success = True
            response.message = f"Takeoff executed at {altitude}"
        else:
            response.success = False
            response.message = f"Library error: {return_value[1]}" 
        return response

    def land_callback(self, request, response):
        if not self.cmd_allowed.is_set():
            response.success = False
            response.message = "land_command ignored: system in RTH"
            return response
        return_value = land(self.the_connection)
        if return_value[0]:
            response.success = True
            response.message = "Landed"
        else:
            response.success = False
            response.message = f"Library error: {return_value[1]}"
        return response

    def rth_callback(self, request, response):
        if not self.cmd_allowed.is_set():
            response.success = False
            response.message = "rth_command ignored: system already in RTH"
            return response
        home_lat, home_lon, home_alt = self.home_position
        return_value = rth(self.the_connection, home_lat, home_lon, self.rth_height)
        if return_value[0]:
            response.success = True
            response.message = "Returned to home"
        else:
            response.success = False
            response.message = f"Library error: {return_value[1]}"
        return response

    def rtl_callback(self, request, response):
        if not self.cmd_allowed.is_set():
            response.success = False
            response.message = "rtl_command ignored: system already in RTH"
            return response
        return_value = rtl(self.the_connection)
        if return_value[0]:
            response.success = True
            response.message = "Returned to launch"
        else:
            response.success = False
            response.message = f"Library error: {return_value[1]}"
        return response

    def home_pos_callback(self, request, response):
        response.x = self.home_position[0] 
        response.y = self.home_position[1]
        response.z = self.home_position[2]
        return response

    def publish_position(self):
        # Publish the drone's global position 
        return_value = get_global_position(self.the_connection)
        if return_value[0]:
            position_data = return_value[1]
            msg = Vector3()
            msg.x = position_data[0]  
            msg.y = position_data[1]  
            msg.z = position_data[2]  
            self.position_publisher.publish(msg)

    def goto_callback(self, msg):
        if not self.cmd_allowed.is_set():
            self.get_logger().warn("goto command ignored: system in RTH")
            return
        go_to(self.the_connection, msg.x, msg.y, msg.z)
        #command terminated
        msg = Bool()
        msg.data = True
        self.end_command_publisher.publish(msg)

    def movexyz_callback(self, msg):
        if not self.cmd_allowed.is_set():
            self.get_logger().warn("move_xyz command ignored: system in RTH")
            return
        move_xyz(self.the_connection, msg.x, msg.y, msg.z)
        #command terminated
        msg = Bool()
        msg.data = True
        self.end_command_publisher.publish(msg)

    def moveNED_callback(self, msg):
        if not self.cmd_allowed.is_set():
            self.get_logger().warn("move_NED command ignored: system in RTH")
            return
        move_NED(self.the_connection, msg.x, msg.y, msg.z)
        #command terminated
        msg = Bool()
        msg.data = True
        self.end_command_publisher.publish(msg)

    def yaw_callback(self, msg):
        if not self.cmd_allowed.is_set():
            self.get_logger().warn("yaw command ignored: system in RTH")
            return
        angle_radians = msg.data
        set_yaw(self.the_connection, angle_radians)




    def check_wifi_connection(self):
        if not is_connected():
            self.get_logger().info("Lost connection")
            #check that it is possible to send commands and that it is the first rth (for not loop it)
            if self.cmd_allowed.is_set() and not self.rth_in_progress:
                self.cmd_allowed.clear() # Block further flight commands (to exhaust the queue)
                self.rth_in_progress = True #the first rth is in progress
                return_value = rth(self.the_connection, self.home_position[0], self.home_position[1], self.rth_height)
                if return_value[0]:
                    #if RTH succeeded, schedule a one‑shot timer to re‑enable commands
                    self.get_logger().info("RTH completed, timer active to re-enable commands")
                    #the timer is used to empty the queue
                    self._enable_timer = self.create_timer(10.0, self.enable_commands_once, callback_group=self.wifi_group)
                else:
                    #if RTH not succeeded, schedule a one‑shot timer to re‑enable commands
                    self.get_logger().info("ERROR: RTH NOT completed, timer active to re-enable commands")
                    #the timer is used to empty the queue
                    self._enable_timer = self.create_timer(10.0, self.enable_commands_once, callback_group=self.wifi_group)

    def enable_commands_once(self):
        if is_connected() and not self.cmd_allowed.is_set():
            self.cmd_allowed.set() #allow flight commands again
            self.rth_in_progress = False  #clear the “in progress” flag
            self.get_logger().info("Re-enabling commands")
            self._enable_timer.cancel() #clean up the one‑shot timer
        else:
            self.get_logger().info("Connection still absent, commands still disabled")



def main(args=None):
    if len(sys.argv) > 1: #namespace from CLI (ex 'copter1')
        namespace = sys.argv[1] + '/movement/'
        rclpy.init(args=args)
        node = LibraryNode(namespace)
        # MultiThreadedExecutor with 3 threads 
        # first callback group for general topics/services, second for position and the last for check wifi connection.
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        executor.spin()
        node.destroy_node()
        rclpy.shutdown()
    else:
        print("Execute: ros2 run ros2_library 'node' 'namespace_copter'")
    

if __name__ == '__main__':
    main()
    
