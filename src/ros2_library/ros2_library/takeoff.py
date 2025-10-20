from pymavlink import mavutil
from ros2_library import connect
from ros2_library import mode
from ros2_library import arm
import time

# Modalità di volo consentite per il decollo
mode_en = ['STABILIZE', 'GUIDED', 'LOITER', 'POSHOLD']

def takeoff(the_connection, altitude):
    
    mode_act = mode.get_mode(the_connection)
    
    if mode_act in mode_en:
        if arm.check_if_arm(the_connection):

            try:
                the_connection.mav.command_long_send(
                    the_connection.target_system,
                    the_connection.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0,
                    0, 0, 0, 0, 0, 0,
                    altitude  #altitude of takeoff
                )

                msg = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=10)
                if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    return True, None #takeoff accepted
                else:
                    return False, "ack_not_received" #takeoff failed
    
            except Exception as e:
                return False, e

        else:
            return False, "copter_not_armed"

    else:
        return False, "wrong_fly_mode"  

