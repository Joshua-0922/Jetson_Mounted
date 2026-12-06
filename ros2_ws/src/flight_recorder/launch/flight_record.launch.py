"""Camera + flight recorder (+ optional Micro XRCE-DDS Agent for the Pixhawk USB link).

  ros2 launch flight_recorder flight_record.launch.py                 # waits for a command
  ros2 launch flight_recorder flight_record.launch.py autostart:=true # records immediately
  ros2 launch flight_recorder flight_record.launch.py record_on_arm:=true

Then:  ros2 run flight_recorder recorder_ctl start|stop|status
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    L = LaunchConfiguration
    rec_args = {
        'output_dir': ('~/flight_logs', str), 'session_tag': ('', str),
        'save_fps': ('0.0', float), 'format': ('jpg', str), 'jpeg_quality': ('95', int),
        'writer_threads': ('2', int), 'queue_size': ('60', int),
        'min_free_gb': ('2.0', float), 'autostart': ('false', bool),
        'record_on_arm': ('false', bool), 'px4': ('true', bool),
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, (v, _) in rec_args.items()]
    decls += [
        DeclareLaunchArgument('camera', default_value='true',
                              description='start imx219_camera (false if it already runs)'),
        DeclareLaunchArgument('fps', default_value='30'),
        DeclareLaunchArgument('agent', default_value='true',
                              description='start MicroXRCEAgent for the Pixhawk USB link'),
        DeclareLaunchArgument('agent_dev', default_value='/dev/pixhawk'),
        DeclareLaunchArgument('agent_baud', default_value='921600'),
    ]
    params = {k: ParameterValue(L(k), value_type=t) for k, (_, t) in rec_args.items()}

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('imx219_camera'), 'launch', 'camera.launch.py')),
        launch_arguments={'fps': L('fps')}.items(),
        condition=IfCondition(L('camera')))
    agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'serial', '--dev', L('agent_dev'), '-b', L('agent_baud')],
        name='xrce_agent', output='screen', condition=IfCondition(L('agent')))
    recorder = Node(package='flight_recorder', executable='recorder_node',
                    name='flight_recorder', parameters=[params], output='screen')
    return LaunchDescription(decls + [agent, camera, recorder])
