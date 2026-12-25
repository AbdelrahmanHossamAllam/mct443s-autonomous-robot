"""Start the EKF: /odom + /imu -> /odometry/filtered."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = get_package_share_directory('localization') + '/config/ekf.yaml'
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_localization_node',
             output='screen', parameters=[config, {'use_sim_time': sim_time}],
             on_exit=Shutdown())])
