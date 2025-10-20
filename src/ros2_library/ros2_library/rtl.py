from ros2_library import connect
import math
from pymavlink import mavutil

def rtl( the_connection ):

    try:
        the_connection.mav.command_long_send(
            the_connection.target_system,
            the_connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            0,
            0, 0, 0, 0, 0, 0, 0
        )

        msg = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=10)
        if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return True, None #copter return to the launch point
    except Exception as e:
        return False, e #error returning to launch point


def set_home( the_connection, lat, long, alt):
    
    try:
        the_connection.mav.command_long_send(
            the_connection.target_system, #ID of the system
            the_connection.target_component, #ID of the component
            mavutil.mavlink.MAV_CMD_DO_SET_HOME, #command send to set the launch point
            0, #waiting confirm
            0, #using specific location
            0,
            0,
            0,
            lat*1e7, #parameter2: latitude of the new launch point
            long*1e7,  #parameter3: longitude of the new launch point
            alt*1000  #parameter4: altitude of the new launch point
        )

    except Exception as e:
        return False, e #error changing return point