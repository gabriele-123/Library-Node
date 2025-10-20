from pymavlink import mavutil
from ros2_library import connect

def get_global_position ( the_connection ):
    
    try:

        the_connection.mav.request_data_stream_send(the_connection.target_system, the_connection.target_component,
                                         mavutil.mavlink.MAV_DATA_STREAM_POSITION, 1, 1)

        message = the_connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True,  timeout = 10)

        lat = message.lat / 1e7  #latitude is in hundred millionths of a degree
        lon = message.lon / 1e7  #longitude is in hundred millionths of a degree
        alt = message.alt / 1000  #altitude is in millimetres
        return True, [float(lat), float(lon), float(alt)] 

    except Exception as e:
        return False, e #error while receiving the gloabl coordinates