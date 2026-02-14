#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import numpy as np

class WallFollowerNode(Node):
    def __init__(self):
        super().__init__('wall_follower_node')

        # Declare parameters
        self.declare_parameter('target_distance', 0.5) # meters from the wall
        self.declare_parameter('linear_speed', 0.2)     # m/s
        self.declare_parameter('kp_angular', 1.5)      # Proportional gain for angular velocity
        self.declare_parameter('ki_angular', 0.0)      # Integral gain for angular velocity
        self.declare_parameter('kd_angular', 0.1)      # Derivative gain for angular velocity
        self.declare_parameter('follow_side', 'right') # 'left' or 'right'

        # Get parameter values
        self.target_distance = self.get_parameter('target_distance').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.kp_angular = self.get_parameter('kp_angular').value
        self.ki_angular = self.get_parameter('ki_angular').value
        self.kd_angular = self.get_parameter('kd_angular').value
        self.follow_side = self.get_parameter('follow_side').value

        # --- PID control variables ---
        self.last_error = 0.0
        self.integral_error = 0.0
        self.dt = 0.05 # Control loop frequency (20 Hz)

        # --- ROS 2 publishers and subscribers ---
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        # Store latest scan data
        self.latest_scan = None

        # Control loop timer (20 Hz)
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(f"Wall Follower Node initialized. Following {self.follow_side} wall.")

    def scan_callback(self, msg: LaserScan):
        """Callback for receiving LaserScan messages."""
        self.latest_scan = msg

    def get_wall_distance_and_angle(self, scan_data: LaserScan):
        """
        Processes lidar scan data to find wall distance and angle.
        For a differential drive robot, we'll take a sector of the lidar
        on the designated side.
        """
        if self.follow_side == 'right':
            # Assuming lidar angles are from -pi to pi (or 0 to 2pi, adjust accordingly)
            # Right side would typically be around -pi/2 to 0, or 3pi/2 to 2pi
            # Let's consider a sector from -pi/2 (270 deg) to -pi/4 (315 deg)
            start_angle_rad = -np.pi / 2
            end_angle_rad = -np.pi / 4
        elif self.follow_side == 'left':
            # Left side would typically be around 0 to pi/2 (0 to 90 deg)
            start_angle_rad = np.pi / 4
            end_angle_rad = np.pi / 2
        else:
            self.get_logger().warn("Invalid follow_side parameter. Using 'right' as default.")
            start_angle_rad = -np.pi / 2
            end_angle_rad = -np.pi / 4

        # Calculate indices corresponding to the angle sector
        # angle_min is the start angle of the scan
        # angle_increment is the angular distance between measurements
        start_idx = int((start_angle_rad - scan_data.angle_min) / scan_data.angle_increment)
        end_idx = int((end_angle_rad - scan_data.angle_min) / scan_data.angle_increment)

        # Ensure indices are within valid bounds
        start_idx = max(0, min(start_idx, len(scan_data.ranges) - 1))
        end_idx = max(0, min(end_idx, len(scan_data.ranges) - 1))

        # Extract relevant ranges and filter out invalid values (inf, nan, 0.0)
        relevant_ranges = []
        relevant_angles = []
        for i in range(start_idx, end_idx + 1):
            r = scan_data.ranges[i]
            if scan_data.range_min <= r <= scan_data.range_max and not np.isnan(r):
                relevant_ranges.append(r)
                # Calculate the actual angle for this point
                angle = scan_data.angle_min + i * scan_data.angle_increment
                relevant_angles.append(angle)
        
        if not relevant_ranges:
            self.get_logger().warn("No valid ranges found in the specified sector for wall following.")
            return None, None

        # Simple approach: find the minimum distance and its angle in the sector
        # This assumes the closest point is part of the wall we want to follow
        min_dist_idx = np.argmin(relevant_ranges)
        distance_to_wall = relevant_ranges[min_dist_idx]
        angle_to_wall = relevant_angles[min_dist_idx] # Angle relative to robot's forward (0)

        # For a wall parallel to the robot, angle_to_wall should be +/- pi/2
        # Error will be how far off we are from being perpendicular to the wall
        # Desired angle is 0 (robot facing parallel to wall, lidar beam perpendicular)
        # However, for control, it's often easier to think about keeping a specific point
        # on the wall at the target distance.
        
        # A more robust approach for angle error is to fit a line or use two points
        # For simplicity with a single closest point, let's derive angle error
        # based on the relative angle to the target_distance.

        # The error is how much the actual distance deviates from the target distance
        error = self.target_distance - distance_to_wall
        
        # We also want to align parallel to the wall.
        # A simple heuristic for angular correction based on angle_to_wall:
        # If angle_to_wall is, say, -pi/2 (right side), and the point is ahead of the perpendicular,
        # we might need to turn more towards the wall. This is complex with a single point.
        # Let's simplify and use the distance error directly for PID.

        # A better angular error for keeping parallel to the wall:
        # Take two points on the wall. One perpendicular, one slightly ahead/behind.
        # Let's refine the sector for two points:
        # Point A: directly to the side (e.g., -pi/2 for right)
        # Point B: slightly forward (e.g., -pi/3 for right)

        if self.follow_side == 'right':
            # Angle for perpendicular range (e.g., directly right of robot)
            perp_angle_rad = -np.pi / 2 
            # Angle for range slightly forward (e.g., 30 deg forward from perpendicular)
            forward_angle_rad = -np.pi / 3 
        else: # left
            perp_angle_rad = np.pi / 2
            forward_angle_rad = np.pi / 3
        
        # Get indices
        perp_idx = int((perp_angle_rad - scan_data.angle_min) / scan_data.angle_increment)
        forward_idx = int((forward_angle_rad - scan_data.angle_min) / scan_data.angle_increment)

        # Ensure indices are valid
        perp_idx = max(0, min(perp_idx, len(scan_data.ranges) - 1))
        forward_idx = max(0, min(forward_idx, len(scan_data.ranges) - 1))

        # Get distances
        dist_perp = scan_data.ranges[perp_idx]
        dist_forward = scan_data.ranges[forward_idx]

        # Filter invalid ranges
        if not (scan_data.range_min <= dist_perp <= scan_data.range_max and not np.isnan(dist_perp)):
            dist_perp = None
        if not (scan_data.range_min <= dist_forward <= scan_data.range_max and not np.isnan(dist_forward)):
            dist_forward = None

        if dist_perp is None and dist_forward is None:
            self.get_logger().warn("No valid perpendicular or forward ranges for angle calculation.")
            return None, None
        elif dist_perp is None:
            # Fallback if perpendicular reading is bad
            distance_to_wall = dist_forward
            angle_error_component = 0 # Assume parallel if only one point
        elif dist_forward is None:
            # Fallback if forward reading is bad
            distance_to_wall = dist_perp
            angle_error_component = 0 # Assume parallel if only one point
        else:
            # Calculate actual distance to wall and angle error
            distance_to_wall = dist_perp

            # Angle difference between the two lidar beams used
            angle_diff = abs(forward_angle_rad - perp_angle_rad)
            if angle_diff == 0: # Avoid division by zero if angles are identical
                angle_error_component = 0
            else:
                # Use trigonometry to estimate angle error relative to wall
                # This estimates the angle of the wall relative to the robot's heading
                # A positive angle_error_component means the robot is angled away from the wall
                # or the wall is veering away
                angle_error_component = np.arctan2(dist_forward - dist_perp, self.target_distance * np.tan(angle_diff))
                # Adjust sign based on follow_side to make positive error mean "turn more towards wall"
                if self.follow_side == 'left':
                    angle_error_component *= -1 # Invert for left wall

        return distance_to_wall, angle_error_component


    def control_loop(self):
        """Main control loop for wall following."""
        twist_msg = Twist()
        
        if self.latest_scan is None:
            self.get_logger().warn("No scan data received yet. Publishing zero velocity.")
            self.cmd_vel_publisher.publish(twist_msg)
            return

        distance_to_wall, angle_error_component = self.get_wall_distance_and_angle(self.latest_scan)

        if distance_to_wall is None:
            # No wall detected, or invalid readings. Try to turn to find wall.
            self.get_logger().info("No valid wall detected. Turning to find wall.")
            twist_msg.linear.x = 0.0
            twist_msg.angular.z = 0.3 if self.follow_side == 'left' else -0.3 # Turn towards where wall should be
            self.cmd_vel_publisher.publish(twist_msg)
            # Reset PID terms when not actively following a wall
            self.last_error = 0.0
            self.integral_error = 0.0
            return

        # Calculate distance error
        distance_error = self.target_distance - distance_to_wall

        # Combine distance error and angle error component
        # A positive combined_error means we are too far from the wall or angled away
        combined_error = distance_error + angle_error_component * 0.5 # Scale angle component

        # PID calculations for angular velocity
        self.integral_error += combined_error * self.dt
        derivative_error = (combined_error - self.last_error) / self.dt
        
        angular_velocity = (self.kp_angular * combined_error +
                            self.ki_angular * self.integral_error +
                            self.kd_angular * derivative_error)
        
        self.last_error = combined_error

        # Set linear and angular velocities
        twist_msg.linear.x = self.linear_speed
        twist_msg.angular.z = angular_velocity

        self.cmd_vel_publisher.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    wall_follower_node = WallFollowerNode()
    rclpy.spin(wall_follower_node)
    wall_follower_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()