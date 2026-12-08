import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory('rei_l0c_dynamic_navigation')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    map_path = os.path.join(pkg_dir, 'maps', 'arena_map.yaml')
    params_path = os.path.join(pkg_dir, 'config', 'nav2_dynamic_params.yaml')

    goal_b_x_arg = DeclareLaunchArgument(
        'goal_b_x',
        default_value='3.5',
        description='B celpont X koordinataja a map keretben'
    )
    goal_b_y_arg = DeclareLaunchArgument(
        'goal_b_y',
        default_value='0.0',
        description='B celpont Y koordinataja a map keretben'
    )

    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'simulation.launch.py')
        )
    )

    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'True',
            'map': map_path,
            'params_file': params_path,
        }.items(),
    )

    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'rviz_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'True',
        }.items(),
    )

    dynamic_nav_node = Node(
        package='rei_l0c_dynamic_navigation',
        executable='dynamic_nav_node',
        name='dynamic_nav_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'goal_a_x': -3.5,
            'goal_a_y': 0.0,
            'goal_b_x': ParameterValue(LaunchConfiguration('goal_b_x'), value_type=float),
            'goal_b_y': ParameterValue(LaunchConfiguration('goal_b_y'), value_type=float),
            'return_to_start': True,
            'max_retries': 3,
        }],
    )

    return LaunchDescription([
        goal_b_x_arg,
        goal_b_y_arg,
        simulation_launch,
        TimerAction(period=7.0, actions=[nav2_bringup_launch]),
        TimerAction(period=9.0, actions=[rviz_launch]),
        TimerAction(period=14.0, actions=[dynamic_nav_node]),
    ])
