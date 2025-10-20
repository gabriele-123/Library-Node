from ros2_library import connect
import math
from pymavlink import mavutil


def land(the_connection):

    try:
            the_connection.mav.command_long_send(
                the_connection.target_system,  #ID of the system
                the_connection.target_component,  #ID of the component
                mavutil.mavlink.MAV_CMD_NAV_LAND,  #land command
                0,  #waiting the confirmation
                0,  #parameter1: type of alignment
                0,  #parameter2: coordinates (X, Y, Z)
                0,  #parameter3: distance of land
                0,  #parameter4: speed of land
                0,  #parameter5: pitch angle
                0,  #parameter6: roll angle
                0   #parameter7: yaw angle
            )

            msg = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=10)
            if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                return True, None #sequence of landing started
    
    except Exception as e:
        return False, e #error during the land