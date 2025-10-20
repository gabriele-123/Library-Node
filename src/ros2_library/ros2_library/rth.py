from pymavlink import mavutil
from ros2_library import connect
from ros2_library import mode
from ros2_library import arm
from ros2_library import takeoff
import time
import math

mode_en = ['GUIDED','AUTO']

def rth(the_connection, lat, lon, alt): #go to home coordinates
     
    mode_act = mode.get_mode(the_connection)
    
    if mode_act in mode_en:
        if arm.check_if_arm(the_connection):
            #performing the movement

            try:
                the_connection.mav.set_position_target_global_int_send(
                    0,  #time of system in second (normally 0)
                    the_connection.target_system,   #ID of the vehicle (normally 0 for the fisrt copter)
                    0, #reference system (0 for the Earth)
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,  #reference system (relative altitude to home position)
                    0b110111111000,  #type of movement parameters (position and speed)
                    int(lat * 1e7),  #latitude in 1E7
                    int(lon * 1e7),  #longitude in 1E7
                    alt,  # altitude in millimeters
                    50,        #speed along X (cm/s)
                    50,        #speed along Y (cm/s)
                    50,        #speed along Z (cm/s)
                    0,               
                    0,
                    0,
                    0,
                    0
                )

                time.sleep(5)

                #command sent for the movement

                while True:
                    msg = the_connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
                    if msg:
                        current_lat = msg.lat / 10**7
                        current_lon = msg.lon / 10**7
                        current_alt = msg.relative_alt / 1000

                        if is_at_target(current_lat,current_lon,lat,lon):
                            return True, None#position reached with success
                            break

            except Exception as e:
                return False, e

        else:
            return False, "copter_not_arm" 

    else:
       return False, "wrong_flying_mode"

#function for calculate the distance between two geographic coordinates (in meters)
def haversine(lat1, lon1, lat2, lon2):
    R = 6371000  #radius of the Earth in meters
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)

    a = math.sin(delta_phi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    return R * c  #distance in meters

def is_at_target(current_lat, current_lon, target_lat, target_lon, threshold=1.0):
    dist = haversine(current_lat, current_lon, target_lat, target_lon)
    return dist <= threshold




