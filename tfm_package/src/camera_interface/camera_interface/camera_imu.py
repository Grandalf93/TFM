import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import pyrealsense2 as rs
import threading

class RealSenseGyroPublisher(Node):
    def __init__(self):
        super().__init__('realsense_gyro_publisher')
        
        # Publisher for the IMU topic
        self.imu_pub = self.create_publisher(Imu, '/camera/camera/imu', 10)
        
        # Configure the RealSense Pipeline for only Gyro stream
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        
        # Enable only the Gyroscope stream @ 200Hz (supported on all models)
        try:
            self.config.enable_stream(rs.stream.gyro, 0, rs.format.motion_xyz32f, 200)
            self.pipeline.start(self.config)
            self.get_logger().info("[+] RealSense D435i Gyro Pipeline started successfully.")
        except Exception as e:
            self.get_logger().error(f"[-] Failed to start RealSense pipeline: {e}")
            raise e

        # Use a background thread to poll the sensor and prevent blocking ROS 2 callbacks
        self.running = True
        self.thread = threading.Thread(target=self.run_gyro_loop)
        self.thread.start()

    def run_gyro_loop(self):
        """Continuously polls the RealSense hardware for new gyroscope frames."""
        while self.running and rclpy.ok():
            try:
                # wait_for_frames() gathers synchronized sensor packets
                frames = self.pipeline.wait_for_frames(timeout_ms=1000)
                gyro_frame = frames.first_or_default(rs.stream.gyro)
                
                if gyro_frame:
                    gyro_data = gyro_frame.as_motion_frame().get_motion_data()
                    
                    # Assemble the ROS 2 Imu message
                    imu_msg = Imu()
                    imu_msg.header.stamp = self.get_clock().now().to_msg()
                    imu_msg.header.frame_id = 'camera_gyro_optical_frame'
                    
                    # Convert Gyroscope (Angular velocity in rad/s)
                    imu_msg.angular_velocity.x = gyro_data.x
                    imu_msg.angular_velocity.y = gyro_data.y
                    imu_msg.angular_velocity.z = gyro_data.z
                    
                    # ROS Standard: Set first elements of unavailable covariances to -1.0
                    imu_msg.orientation_covariance[0] = -1.0
                    imu_msg.linear_acceleration_covariance[0] = -1.0
                    
                    # Publish to the topic /camera/camera/imu
                    self.imu_pub.publish(imu_msg)
                    
            except RuntimeError:
                # Handle timeout frame drops smoothly (commonly occurs on heavy CPU load)
                continue
            except Exception as e:
                self.get_logger().error(f"Unexpected error in Gyro loop: {e}")

    def stop(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join()
        try:
            self.pipeline.stop()
        except Exception as e:
            self.get_logger().warn(f"Could not stop pipeline cleanly: {e}")
        self.get_logger().info("[+] RealSense Gyro Pipeline stopped.")


def main(args=None):
    rclpy.init(args=args)
    node = RealSenseGyroPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()