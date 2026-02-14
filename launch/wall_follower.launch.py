from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pathfinder',
            executable='wall_follower_node.py',
            name='wall_follower',
            output='screen',
            parameters=[
                {'target_distance': 0.5},  # meters from the wall
                {'linear_speed': 0.2},     # m/s
                {'kp_angular': 1.5},      # Proportional gain for angular velocity
                {'ki_angular': 0.0},       # Integral gain for angular velocity
                {'kd_angular': 0.1},       # Derivative gain for angular velocity
                {'follow_side': 'right'}  # 'left' or 'right'
            ]
        )
    ])