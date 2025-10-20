from pymavlink import mavutil
from ros2_library import connect
from ros2_library import mode
from ros2_library import arm
from ros2_library import takeoff
import time
import math

mode_en = ['GUIDED','AUTO']

def target_xyz(the_connection):
    current_pos = [0, 0, 0]
    prev_pos = [0, 0, 0]
    movement_detected = False  #variable to detect if the movement has started
    
    while True:
        msg = the_connection.recv_match(type='LOCAL_POSITION_NED', blocking=True)
        if msg:
            prev_pos = current_pos
            current_pos = [msg.x, msg.y, msg.z]
            #check if the location is changed, and start tracking the movement
            
            if prev_pos != [0,0,0]:
                if distance( prev_pos, current_pos ) < 0.5:
                    if movement_detected:
                        #copter stopped, destination reached
                        break
                else:
                    movement_detected = True
            time.sleep(2)

                
#function to move forward x meters, go right y meters, move up z meters 
# vx, vy, vz speed to move
def move_xyz(the_connection, x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0):
     
    mode_act = mode.get_mode(the_connection)
    
    if mode_act in mode_en:
        if arm.check_if_arm(the_connection):
            #perform the movement

            try:

                the_connection.mav.set_position_target_local_ned_send(
                    0,  #time boot ms
                    the_connection.target_system,  #System ID
                    the_connection.target_component,  #Component ID
                    mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,  #NED frame bound to the vehicle body
                    0b110000000000 ,  #flags (position 3D and speed)
                    x, y, z,  #position target (X,Y,Z)
                    vx,vy,vz,  #speed (X, Y, Z)
                    0, 0, 0,   #acceleration
                    0,0 #Yaw
                )
                #command sent to move the copter
                target_xyz(the_connection)
            
            except Exception as e:
                print(f"Errore durante il movimento: {e}")

        else:
            print("Errore, armare il drone prima di muoverlo!!")    

    else:
        print("La modalità di volo attuale non consente il movimento del drone")

def distance(current_pos, target_pos):
    north_diff = target_pos[0] - current_pos[0]
    east_diff = target_pos[1] - current_pos[1]
    down_diff = target_pos[2] - current_pos[2]
    
    #calculating Euclidean 3D distance
    return math.sqrt(north_diff**2 + east_diff**2 + down_diff**2)

def is_at_target(current_pos,target_pos,threshold = 1):
    dist = distance(current_pos,target_pos)
    return dist <= threshold