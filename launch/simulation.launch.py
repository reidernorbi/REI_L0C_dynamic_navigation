import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    os.environ['TURTLEBOT3_MODEL'] = 'waffle'

    pkg_dir = get_package_share_directory('rei_l0c_dynamic_navigation')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')

    world_path = os.path.join(pkg_dir, 'worlds', 'dynamic_obstacles.world')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_path}.items(),
    )

    robot_state_pub = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    spawn_tb3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, 'launch', 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': '-3.5',
            'y_pose': '0.0',
        }.items(),
    )

    delayed_spawn_tb3 = TimerAction(
        period=5.0,
        actions=[spawn_tb3],
    )

    obstacle_mover = Node(
        package='rei_l0c_dynamic_navigation',
        executable='obstacle_mover_node',
        name='obstacle_mover_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'max_speed': 0.45,
            'frequency_hz': 0.12,
        }],
    )

    return LaunchDescription([
        gazebo,
        robot_state_pub,
        delayed_spawn_tb3,
        obstacle_mover,
    ])
