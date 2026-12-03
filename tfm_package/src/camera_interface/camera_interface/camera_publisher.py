import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import pyrealsense2 as rs
import numpy as np
from cv_bridge import CvBridge

class IntelCameraPublisher(Node):
    def __init__(self):
        super().__init__('intel_camera_publisher')
        # Create publisher to the requested topic
        self.publisher_ = self.create_publisher(Image, '/camera_intel/image_raw', 10)
        self.bridge = CvBridge()
        
        # Check if any Intel RealSense devices are connected
        ctx = rs.context()
        devices = ctx.query_devices()
        if len(devices) == 0:
            self.get_logger().fatal("Intel RealSense camera is not connected! Terminating node.")
            raise SystemExit("Intel RealSense camera is not connected!")
        
        # Configure Intel RealSense Pipeline
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        
        # Enable left infrared stream (stream index 1 is Left, index 2 is Right)
        # Using a standard 640x480 resolution at 30 FPS
        self.config.enable_stream(rs.stream.color, 424, 240, rs.format.rgb8, 15)
        
        # Start pipeline
        self.pipeline.start(self.config)
        self.get_logger().info("Intel RealSense D435i pipeline started.")
        
        # Timer to capture and publish frames (30 Hz)
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

    def timer_callback(self):
        try:
            # Wait for coherent set of frames
            frames = self.pipeline.wait_for_frames()
            color_frame = frames.get_color_frame() # Get color frame
            
            if not color_frame:
                return

            # Convert images to numpy arrays
            img_data = np.asanyarray(color_frame.get_data())
            
            # Convert NumPy array to ROS 2 Image message
            ros_image = self.bridge.cv2_to_imgmsg(img_data, encoding="rgb8")
            ros_image.header.frame_id = "camera_color_frame"
            ros_image.header.stamp = self.get_clock().now().to_msg()
            
            # Publish
            self.publisher_.publish(ros_image)
            
        except Exception as e:
            self.get_logger().error(f"Error publishing frame: {str(e)}")

    def destroy_node(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = IntelCameraPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()