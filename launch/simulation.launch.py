"""Start Gazebo, the robot, SLAM, Nav2, the detector and RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV2_NODES = {
    'controller_server': 'nav2_controller',
    'planner_server': 'nav2_planner',
    'behavior_server': 'nav2_behaviors',
    'bt_navigator': 'nav2_bt_navigator',
}


def include(package, launch_file, condition=None, **arguments):
    """Include a launch file from another package."""
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def spawn(name, model, x, y, z='0.0'):
    """Put a model from this package into the simulation."""
    here = get_package_share_directory('explore_and_find')
    return Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', name, '-file', os.path.join(here, 'models', model, 'model.sdf'),
                   '-x', x, '-y', y, '-z', z],
    )


def generate_launch_description():
    here = get_package_share_directory('explore_and_find')
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    config = os.path.join(here, 'config')
    sim_time = {'use_sim_time': True}

    navigation = [
        Node(package=package, executable=name, name=name,
             parameters=[os.path.join(config, 'nav2_params.yaml')])
        for name, package in NAV2_NODES.items()
    ]
    navigation.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        # Without the heartbeat check, a jumping system clock (as in WSL)
        # cannot shut the navigation down.
        parameters=[sim_time, {'autostart': True, 'bond_timeout': 0.0,
                               'node_names': list(NAV2_NODES)}],
    ))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        DeclareLaunchArgument('object_x', default_value='4.3',
                              description='Position of the object in the simulation'),
        DeclareLaunchArgument('object_y', default_value='-3.2',
                              description='Position of the object in the simulation'),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(tb3_gazebo, 'models')),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(here, 'models')),

        include('gazebo_ros', 'gzserver.launch.py',
                world=os.path.join(here, 'worlds', 'apartment.world')),
        include('gazebo_ros', 'gzclient.launch.py',
                condition=IfCondition(LaunchConfiguration('gui'))),
        include('turtlebot3_gazebo', 'robot_state_publisher.launch.py', use_sim_time='true'),
        spawn('waffle_pi', 'waffle_pi_explorer', '-4.2', '0.0', '0.01'),
        spawn('object', 'fire_hydrant',
              LaunchConfiguration('object_x'), LaunchConfiguration('object_y')),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[os.path.join(config, 'slam_params.yaml')],
        ),
        *navigation,
        Node(
            package='explore_and_find',
            executable='detector_node',
            parameters=[os.path.join(config, 'mission.yaml'), sim_time],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(here, 'rviz', 'mission.rviz')],
            parameters=[sim_time],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
