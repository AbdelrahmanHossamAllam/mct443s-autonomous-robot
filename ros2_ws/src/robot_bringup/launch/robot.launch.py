"""Start the REAL robot, on the Raspberry Pi. Keep the robot still for the first 3 seconds.

ros2 launch robot_bringup robot.launch.py                          sensors only, no driving
ros2 launch robot_bringup robot.launch.py task:=1 drive:=true      lane following
ros2 launch robot_bringup robot.launch.py task:=2 drive:=true      obstacle avoidance
Add speed:=0.3 to drive slower. Ctrl+C stops the robot.

The ESP32 link, webcam and robot model replace Gazebo. All other nodes are the simulation's.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from robot_description.robot_params import params_path
import xacro


def node(package, name, condition=None, **extra):
    # If any node ends, everything stops. Without messages the ESP32 stops the motors.
    return Node(package=package, executable=name, output='screen', condition=condition,
                parameters=[extra], on_exit=Shutdown())


def generate_launch_description():
    drive = IfCondition(LaunchConfiguration('drive'))
    change_lanes = IfCondition(PythonExpression([
        "'", LaunchConfiguration('task'), "' == '2' and '",
        LaunchConfiguration('drive'), "' == 'true'"]))
    urdf = xacro.process_file(
        get_package_share_directory('robot_description') + '/urdf/robot.urdf.xacro',
        mappings={'params': params_path()}).toxml()
    ekf = get_package_share_directory('localization') + '/launch/localization.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('speed', default_value='0.5'),
        node('robot_state_publisher', 'robot_state_publisher', robot_description=urdf),
        node('robot_driver', 'esp32_link_node'),
        node('robot_driver', 'webcam_node'),
        node('robot_driver', 'motor_driver_node'),
        node('robot_driver', 'wheel_odometry_node'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(ekf),
                                 launch_arguments={'use_sim_time': 'false'}.items()),
        node('lane_detection', 'lane_detection_node'),
        node('motion_controller', 'motion_controller_node', drive,
             speed=ParameterValue(LaunchConfiguration('speed'), value_type=float)),
        node('obstacle_detection', 'obstacle_detection_node'),
        node('lane_change', 'lane_change_decision_node', change_lanes),
    ])
