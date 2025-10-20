from pymavlink import mavutil
import time

def connect(connection_str : str, timeout : float = 10 ):
    """
    connect establish a connection with a copter 

    Args:
        connection_str (str): connection String, obligatory
        timeout (float, optional): maximum time for waiting the connection
    Returns:
        mavutil.mavlink_connection: object connected to the copter (if the connection succeded)
        else return None

    """
    try:
        the_connection = mavutil.mavlink_connection(connection_str,timeout=timeout)
        #connection stabilized, waiting for heartbeat
    except Exception as e:
        return False, e #connection failed

    try:
        msg = the_connection.recv_match(type = 'HEARTBEAT',blocking = True,timeout = timeout)
        if msg:
            return True, the_connection #heartbeat recived by the system, conecction success
        else:
            return False, "connection_failed"
    except Exception as e:
        return False, e #timeout, no heartbeat recived in the timeout second


def close_connection( the_connection ):
    the_connection.close() #connection closed with success
    return True, None



