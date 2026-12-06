"""Command-line control of flight_recorder.

  ros2 run flight_recorder recorder_ctl start [--tag indoor_rc]
  ros2 run flight_recorder recorder_ctl stop
  ros2 run flight_recorder recorder_ctl status

Exit code 0 on success, 1 if the recorder refused, 2 if it is not reachable.
"""
import argparse
import json
import sys

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import Trigger


def call(node, srv_type, name, req, timeout):
    cli = node.create_client(srv_type, name)
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result()


def main(argv=None):
    ap = argparse.ArgumentParser(prog='recorder_ctl')
    ap.add_argument('cmd', choices=['start', 'stop', 'status'])
    ap.add_argument('--tag', default=None, help='session name suffix (start only)')
    ap.add_argument('--node', default='/flight_recorder')
    ap.add_argument('--timeout', type=float, default=15.0)
    a = ap.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('recorder_ctl')
    try:
        if a.cmd == 'start' and a.tag is not None:
            req = SetParameters.Request()
            req.parameters = [Parameter(name='session_tag', value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=a.tag))]
            if call(node, SetParameters, f'{a.node}/set_parameters', req, a.timeout) is None:
                print(f'{a.node} not reachable', file=sys.stderr)
                return 2
        res = call(node, Trigger, f'{a.node}/{a.cmd}', Trigger.Request(), a.timeout)
        if res is None:
            print(f'{a.node}/{a.cmd} not reachable (is flight_record.launch.py running?)',
                  file=sys.stderr)
            return 2
        if a.cmd == 'status':
            print(json.dumps(json.loads(res.message), indent=2))
            return 0
        print(('OK: ' if res.success else 'REFUSED: ') + res.message)
        return 0 if res.success else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
