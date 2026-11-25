#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class IntelCameraSubscriber(Node):
    def __init__(self):
        super().__init__('intel_camera_subscriber')
        # Subscribing to the target topic
        self.subscription = self.create_subscription(
            Image,
            '/camera_intel/image_raw',
            self.listener_callback,
            10)
        self.bridge = CvBridge()
        self.get_logger().info("Subscribed to /camera_intel/image_raw (BGR8 stream)")

    def listener_callback(self, msg):
        try:
            # 1. Convert the ROS 2 Image message to an OpenCV BGR image
            # 'bgr8' is OpenCV's native format, ensuring the displayed colors are correct.
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            
            # 2. Render the live window
            cv2.imshow("Subscribed Color Stream", cv_image)
            cv2.waitKey(1)
            
        except Exception as e:
            self.get_logger().error(f"Failed to process frame: {str(e)}")

def main(args=None):
    rclpy.init(args=args)
    node = IntelCameraSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Crucial to release and close window panels cleanly upon exit
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()