import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnExecutionComplete
from launch_ros.actions import Node

def generate_launch_description():

    pkg_pathfinder = get_package_share_directory('pathfinder')

    # Declare launch arguments
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock'
    )
    
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_pathfinder, 'worlds', 'maze.world'),
        description='Gazebo world file'
    )

    # Process the URDF xacro file
    xacro_file = os.path.join(pkg_pathfinder,'description','robot.urdf.xacro')
    urdf = xacro.process_file(xacro_file)
    
    # Robot State Publisher node
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': urdf.toxml(), 'use_sim_time': True}]
    )

    # Gazebo launch file
    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
                    launch_arguments={'world': world_arg.default_value}.items()
    )

    # Spawn entity in Gazebo
    spawn_entity = Node(
                package='gazebo_ros', 
                executable='spawn_entity.py',
                output='screen',
                arguments=['-topic', 'robot_description',   # The the robot description is published by the rsp node on the /robot_description topic
                           '-entity', 'pathfinder',        # The name of the entity to spawn
                           '-robot_namespace', ''], # Empty namespace for single robot
    )

    # SLAM Toolbox node
    slam_params_file = os.path.join(pkg_pathfinder,'config', 'slam_params_online_async.yaml')
    slam = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(pkg_pathfinder,'launch','slam_online_async_launch.py')]), 
                launch_arguments={'params_file': slam_params_file,
                                  'use_sim_time': 'true'}.items()
    )

    # Wall Follower Node
    wall_follower_node = Node(
        package='pathfinder',
        executable='wall_follower_node.py',
        name='wall_follower',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # RViz node
    rviz_config_file = os.path.join(pkg_pathfinder, 'config', 'view_nav2_slam.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': True}]
    )

    # Launch everything!
    return LaunchDescription([
        use_sim_time,
        world_arg,
        rsp,
        gazebo,
        spawn_entity, # Spawn the robot first
        slam, # Start SLAM
        wall_follower_node, # Start the wall follower
        rviz_node # Start RViz
    ])
