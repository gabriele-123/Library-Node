from pymavlink import mavutil
from ros2_library import connect
from ros2_library import mode
import time 

mode_en = ['STABILIZE','GUIDED','ACRO','ALT_HOLD','LOITER','POSHOLD']

armed = False

def arm(the_connection):
    mode_act = mode.get_mode(the_connection)
    
    global armed
    armed = False

    if not check_if_arm(the_connection):
        if mode_act in mode_en: 
            #arming the copter

            try:
                the_connection.mav.command_long_send(
                    the_connection.target_system,
                    the_connection.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1,   #arm command
                    0, 0, 0, 0, 0, 0
                )
        
                msg = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=10 )
                if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    armed = True
                    return True, None #armed  
                else:
                    return False, "ack_not_received" #error, ack not recieved
                    
            except Exception as e:
                return False, e #error during the arm
        else:
            return False, "wrong_fly_mode" #change mode to arm
    else:
        return False, "already_armed" #copter already armed

def disarm(the_connection):
    mode_act = mode.get_mode(the_connection)
    
    global armed
    

    if check_if_arm(the_connection):
        if mode_act in mode_en:
            #disarming the copter

            try:
                the_connection.mav.command_long_send(
                    the_connection.target_system,
                    the_connection.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    0,   #disarm command 
                    0, 0, 0, 0, 0, 0
                )
        
                msg = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=15 )
                if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    armed = False
                    return True, None #disarmed
                else:
                    return False, "ack_not_received" #error, ack not recieved
                    
            except Exception as e:
                return False, e #error during the disarm
        else:
            return False, "wrong_fly_mode" #change mode to arm
    else:
        return False, "already_disarmed" #copter already disarmed

def check_if_arm(the_connection):
    msg = the_connection.recv_match(type = 'HEARTBEAT',blocking = True)
    if msg:
        system_status = msg.system_status
        if system_status == mavutil.mavlink.MAV_STATE_ACTIVE or armed:
            return True
    
    return False