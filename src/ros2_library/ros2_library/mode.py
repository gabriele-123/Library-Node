from pymavlink import mavutil
from ros2_library import connect

#list of available mode strings
mode_list = [
    'STABILIZE', #0
    'ACRO', #1
    'ALT_HOLD', #2
    'AUTO', #3
    'GUIDED', #4
    'LOITER', #5
    'RTL', #6
    'CIRCLE', #7
    'LAND', #8
    'DRIFT', #9
    'SPORT', #10
    'FLIP', #11
    'AUTOTUNE', #12
    'POSHOLD', #13
    'BRAKE', #14
    'THROW', #15
    'AVOID_ADSB', #16
    'GUIDED_NOGPS', #17
    'SMART_RTL', #18
    'FLOWHOLD', #19
    'FOLLOW', #20
    'ZIGZAG', #21
    'SYSTEMID', #22
    'AUTOROTATE', #23
    'AUTO_RTL', #24
    'TURTLE'#25
]

def set_mode(the_connection, mode):
    #ensure the input is a string of a valid mode
    if mode not in mode_list:
        return False, "unknown_mode" 

    if mode not in the_connection.mode_mapping():
        return False, "unsupported_mode" #control if the copter supports that mode

    #changing mode
    try:
        mode_id = the_connection.mode_mapping()[mode]

        the_connection.mav.command_long_send(
            the_connection.target_system, 
            the_connection.target_component, 
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0, 
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 
            mode_id, 
            0, 0, 0, 0, 0
        )

        #waiting for the ACK
        ack_msg = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=10)
        if ack_msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return True, None  #mode changed successfully
        else:
            return False, "ack_not_received"

    except Exception as e:
        return False, e  #error during the change of mode



def get_mode(the_connection):
    heartbeat = the_connection.recv_match(type='HEARTBEAT', blocking=True)

    #extract the current mode from the HEARTBEAT message
    mode = heartbeat.custom_mode
    return mode_list[mode] if mode < len(mode_list) else "UNKNOWN"


