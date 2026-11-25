import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class LidarFilterNode(Node):
    def __init__(self):
        super().__init__('lidar_filter_node')
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.listener_callback,
            10)
        self.publisher_ = self.create_publisher(LaserScan, '/scan_filtered', 10)

    def listener_callback(self, msg):
        # Create a copy of the message to modify
        filtered_msg = msg
        ranges = list(msg.ranges)

        # Iterate through the laser readings
        for i in range(len(ranges)):
            # Calculate the angle of the current index (in radians)
            angle = msg.angle_min + (i * msg.angle_increment)
            
            # Normalize angle to be between -pi and pi
            angle = math.atan2(math.sin(angle), math.cos(angle))
            
            # If the angle is NOT between 0 and 60 degrees (1.047 rad), set it to infinity
            if not (0.0 <= angle <= 1.047):
                ranges[i] = float('inf') # Marks it as empty / ignored by navigation

        filtered_msg.ranges = ranges
        self.publisher_.publish(filtered_msg)

def main(args=None):
    rclpy.init(args=args)
    node = LidarFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
