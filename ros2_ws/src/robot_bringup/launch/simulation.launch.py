"""Start the whole system in Gazebo.

ros2 launch robot_bringup simulation.launch.py task:=2               (with window)
ros2 launch robot_bringup simulation.launch.py task:=2 gui:=false    (no window)
Add rviz:=true to see what the robot knows.
Other arguments (light, x, y, yaw, box1_x, box2_x, seed) go to gazebo.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, name):
    path = f'{get_package_share_directory(package)}/launch/{name}'
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path))


def node(package, name, condition=None, **extra):
    return Node(package=package, executable=name, output='screen', condition=condition,
                parameters=[{'use_sim_time': True, **extra}])


def generate_launch_description():
    # A VS Code (snap) terminal sets library paths that stop Gazebo and RViz from opening
    no_snap = [SetEnvironmentVariable(k, '') for k, v in os.environ.items()
               if '/snap/' in v and k.startswith(('GTK', 'GIO'))]
    rviz = IfCondition(LaunchConfiguration('rviz'))
    two_lanes = PythonExpression(["'", LaunchConfiguration('task'), "' == '2'"])
    change_lanes = IfCondition(PythonExpression([
        "'", LaunchConfiguration('task'), "' == '2' and '",
        LaunchConfiguration('drive'), "' == 'true'"]))
    return LaunchDescription(no_snap + [
        DeclareLaunchArgument('drive', default_value='true',
                              description='false = sensors only, robot waits for /cmd_vel'),
        DeclareLaunchArgument('task', default_value='0'),
        DeclareLaunchArgument('rviz', default_value='false'),
        include('gazebo_sim', 'gazebo.launch.py'),
        node('robot_driver', 'motor_driver_node'),
        node('robot_driver', 'wheel_odometry_node'),
        include('localization', 'localization.launch.py'),
        node('lane_detection', 'lane_detection_node'),
        node('motion_controller', 'motion_controller_node',
             IfCondition(LaunchConfiguration('drive'))),
        node('obstacle_detection', 'obstacle_detection_node'),
        node('lane_change', 'lane_change_decision_node', change_lanes),
        node('robot_visualization', 'environment_markers_node', rviz,
             two_lanes=ParameterValue(two_lanes, value_type=bool)),
        Node(package='rviz2', executable='rviz2', condition=rviz,
             parameters=[{'use_sim_time': True}],
             arguments=['-d', get_package_share_directory('robot_visualization')
                        + '/rviz/robot_view.rviz']),
    ])
