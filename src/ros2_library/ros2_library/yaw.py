import time
import math
from ros2_library import connect
from pymavlink import mavutil

#the function set_yaw accept degrees
def set_yaw( the_connection, yaw: float, yaw_speed: float = 10, direction: int = 0, abs_rel: int = 1 ): # direction: 1 clockwise and -1 counterclockwise
    try:
        
        the_connection.mav.command_long_send(
            the_connection.target_system,
            the_connection.target_component,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,0,yaw,yaw_speed,direction,abs_rel,0,0,0
        )

        #command sent
        
        set_yaw_ack = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=10)
        if set_yaw_ack:
            val = [182,182]
            while True:
                #receiving attitude data (in radians)
                msg = the_connection.recv_match(type='ATTITUDE', blocking=True, timeout=10)
                
                val[0] = val[1]
                #converting radians in degrees
                val[1] = int(msg.yaw * 180 / 3.14159265)
                
                if val[0] == val[1]:
                    #yaw reached
                    break
                
                

        else:
            print("Errore, YAW ACK non ricevuto")

        
    except Exception as e:
        print(f"Errore nell'invio del comando di YAW:{e}")



