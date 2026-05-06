from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('mycar_sensor_rs_d435i'))
    config_dir = pkg_share / 'config'

    return LaunchDescription([
        Node(
            package='mycar_sensor_rs_d435i',
            executable='d435i_sensor_node',
            name='d435i_sensor_node',
            output='screen',
            parameters=[
                str(config_dir / 'rgb.yaml'),
                str(config_dir / 'depth.yaml'),
                str(config_dir / 'imu.yaml'),
                str(config_dir / 'calibration_1280x720.yaml'),
            ],
        )
    ])
