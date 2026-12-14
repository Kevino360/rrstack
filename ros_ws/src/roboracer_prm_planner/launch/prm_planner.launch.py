"""PRM planner, by default together with Gazebo + SLAM + RViz.

  ros2 launch roboracer_prm_planner prm_planner.launch.py                  # Gazebo + SLAM + RViz + planner
  ros2 launch roboracer_prm_planner prm_planner.launch.py sim:=false       # planner only (SLAM runs elsewhere)
  ros2 launch roboracer_prm_planner prm_planner.launch.py map:=/path/track.yaml   # saved map, no SLAM

In RViz: "2D Pose Estimate" sets the start, "2D Goal Pose" sets the goal, the path is drawn in green.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('roboracer_prm_planner')
    slam_pkg = get_package_share_directory('roboracer_slam')
    gazebo_pkg = get_package_share_directory('roboracer_gazebo')

    map_file = LaunchConfiguration('map')
    sim = LaunchConfiguration('sim')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    has_map = IfCondition(PythonExpression(["'", map_file, "' != ''"]))
    # Gazebo + SLAM only when sim:=true and no saved map is given (two /map sources would clash)
    run_sim = IfCondition(PythonExpression(["'", sim, "' == 'true' and '", map_file, "' == ''"]))

    sim_slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'sim_slam_rviz.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'use_rviz': 'false',          # we start our own RViz with map + path displays
            'use_sim_time': use_sim_time,
        }.items(),
        condition=run_sim,
    )

    planner = Node(
        package='roboracer_prm_planner', executable='prm_planner_node', name='prm_planner',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'prm_params.yaml'),
                    {'use_sim_time': use_sim_time}])

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg, 'rviz', 'prm_planner.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz))

    # Only when map:= is given: serve the saved map on /map
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        output='screen', condition=has_map,
        parameters=[{'yaml_filename': map_file, 'use_sim_time': use_sim_time}])
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map', output='screen', condition=has_map,
        parameters=[{'autostart': True, 'node_names': ['map_server'],
                     'use_sim_time': use_sim_time}])

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true',
                              description='start Gazebo + SLAM (ignored when map:= is given)'),
        DeclareLaunchArgument('map', default_value='',
                              description='saved map .yaml; empty = live /map from SLAM'),
        DeclareLaunchArgument('world', default_value=os.path.join(
                                  gazebo_pkg, 'worlds', 'roboracer_track.world'),
                              description='Gazebo world file'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true in Gazebo, false on the real car'),

        sim_slam,
        planner,
        map_server,
        lifecycle,
        # RViz after Gazebo is up, same delay idea as the SLAM launch file
        TimerAction(period=9.0, actions=[rviz_node]),
    ])
