from pymavlink import mavutil
from ros2_library import connect

def get_all_parameters(the_connection):
    try:
        # send the request for all the parameters
        the_connection.mav.param_request_list_send(
            the_connection.target_system,
            the_connection.target_component
        )

        params = {}
        received = 0
        total = None

        while True:
            message = the_connection.recv_match(type='PARAM_VALUE', blocking=True, timeout=5)
            if message is None:
                break  # timeout achived

            param_id = message.param_id.decode('utf-8').strip('\x00')
            params[param_id] = message.param_value
            received += 1
            total = message.param_count

            if total is not None and received >= total:
                break  # all parameters recived

        return True, params

    except Exception as e:
        return False, e
