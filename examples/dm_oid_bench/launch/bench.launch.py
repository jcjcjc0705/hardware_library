"""DM + OID bench bring-up.

    ros2 launch dm_oid_bench bench.launch.py                 # real hardware
    ros2 launch dm_oid_bench bench.launch.py hardware:=mock  # no hardware
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('dm_oid_bench')
    bringup = get_package_share_directory('robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='real', description='real or mock'),
        DeclareLaunchArgument(
            'port', default_value='/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00',
            description='USB2CAN serial port'),
        DeclareLaunchArgument('controllers_file', default_value=os.path.join(share, 'config', 'controllers.yaml')),
        IncludeLaunchDescription(
            os.path.join(bringup, 'launch', 'bringup.launch.py'),
            launch_arguments={
                'description_file': os.path.join(share, 'urdf', 'dm_oid_bench.urdf.xacro'),
                'description_args': ['port:=', LaunchConfiguration('port')],
                'controllers_file': LaunchConfiguration('controllers_file'),
                'controllers': 'joint_state_broadcaster mit_controller wheel_controller',
                'hardware': LaunchConfiguration('hardware'),
            }.items(),
        ),
    ])
