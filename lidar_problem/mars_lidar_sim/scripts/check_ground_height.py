#!/usr/bin/python3
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2

from rclpy.qos import qos_profile_sensor_data

class GroundHeightChecker(Node):
    def __init__(self, target_distance):
        super().__init__('ground_height_checker')
        self.target_dist = float(target_distance)
        self.subscription = self.create_subscription(
            PointCloud2,
            '/lidar/points',
            self.listener_callback,
            qos_profile=qos_profile_sensor_data)
        self.get_logger().info(f"Checking terrain height at {self.target_dist:.1f}m directly in front of the LiDAR...")

    def listener_callback(self, msg):
        target_x = self.target_dist
        closest_point = None
        min_dist_diff = float('inf')
        
        # Extract X, Y, Z from the PointCloud2 message
        # The lidar frame typically has X pointing forward, Y left, Z up.
        # We look for points directly forward (+x axis)
        
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            x, y, z = p[0], p[1], p[2]
            
            # Filter for points directly in front of the rover (narrow corridor laterally on Y-axis)
            if abs(y) < 0.2:
                # Find the point closest to our requested distance directly ahead
                dist_diff = abs(x - target_x)
                if dist_diff < min_dist_diff:
                    min_dist_diff = dist_diff
                    closest_point = (x, y, z)
                    
        if closest_point and min_dist_diff < 0.5:
            x, y, z = closest_point
            # Z represents the vertical offset relative to the Lidar center plane.
            # Negative means below the lidar. Positive means a hill or rock above the lidar view parallel line.
            self.get_logger().info(
                f"Location {target_x}m forward -> Terrain relative height: Z = {z:.3f} m "
                f"(Measured at x={x:.2f}, y={y:.2f})"
            )
        else:
            self.get_logger().warning(
                f"No ground points detected near {target_x}m directly ahead! (Closest point diff: {min_dist_diff:.2f}m)"
            )

def get_height_at(distance):
    """Entry point for testing from other scripts."""
    rclpy.init()
    node = GroundHeightChecker(distance)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: ros2 run mars_lidar_sim check_ground_height.py <distance_in_meters>")
        print("Example: python3 check_ground_height.py 3.0")
        sys.exit(1)
        
    try:
        dist = float(sys.argv[1])
    except ValueError:
        print("Error: Distance must be a numeric value.")
        sys.exit(1)

    get_height_at(dist)
