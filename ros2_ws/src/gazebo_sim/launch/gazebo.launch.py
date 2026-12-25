"""Start Gazebo, the robot model and the simulated hardware only."""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from gazebo_sim.world_generator import make_world
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_description.robot_params import load_params, params_path
import xacro


def setup(context):
    share = get_package_share_directory('gazebo_sim')
    robot = get_package_share_directory('robot_description')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    params = load_params()
    # The world is rebuilt from the config file at every start
    task = int(arg('task'))
    sdf = make_world(task, params, float(arg('light')),
                     float(arg('box1_x')) if arg('box1_x') else None,
                     float(arg('box2_x')) if arg('box2_x') else None,
                     arg('overhead').lower() == 'true')
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
        f.write(sdf)
        world = f.name
    # Task 2 starts in the right lane; y is the offset from that lane's centre
    y = float(arg('y')) - (params['track']['lane_width'] / 2 if task == 2 else 0.0)
    flags = '-r -v 2 ' + ('' if arg('gui').lower() == 'true' else '-s --headless-rendering ')
    urdf = xacro.process_file(os.path.join(robot, 'urdf', 'robot.urdf.xacro'),
                              mappings={'params': params_path()}).toxml()
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': flags + world, 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'amr', '-topic', 'robot_description',
                        '-x', arg('x'), '-y', str(y), '-z', '0.005', '-Y', arg('yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/overhead@sensor_msgs/msg/Image[gz.msgs.Image']
             if arg('overhead').lower() == 'true' else [],
             parameters=[{'config_file': os.path.join(share, 'config', 'gazebo_bridge.yaml'),
                          'use_sim_time': True}]),
        Node(package='gazebo_sim', executable='camera_noise_node', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='gazebo_sim', executable='ultrasonic_sim_node', output='screen',
             parameters=[{'use_sim_time': True, 'seed': int(arg('seed'))}]),
        Node(package='gazebo_sim', executable='encoder_sim_node', output='screen',
             parameters=[{'use_sim_time': True, 'seed': int(arg('seed'))}]),
    ]


def generate_launch_description():
    defaults = {'task': '0', 'light': '0.8', 'box1_x': '', 'box2_x': '',
                'overhead': 'false', 'seed': '0', 'gui': 'true', 'x': '0.0', 'y': '0.0', 'yaw': '0.0'}
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)])
