import math
from time import sleep
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from BMI160_i2c import Driver

# Sensitivity scale factors from Bosch BMI160 Datasheet (for ±250 °/s and ±2g)
GYRO_SCALE = 131.2      # LSB / (°/s)
ACCEL_SCALE = 16384.0   # LSB / g
GRAVITY = 9.80665       # m/s^2

class ImuPublisherNode(Node):
    def __init__(self):
        super().__init__('imu_publisher_node')
        
        self.get_logger().info('Initializing BMI160 on I2C bus 7...')
        self.sensor = Driver(0x68, bus=7)
        
        # Call the calibration method
        self.calibrate_sensor()
        
        # Create Publisher for /imu_state_topic
        self.publisher_ = self.create_publisher(Imu, '/imu_state_topic', 10)
        
        # Create a timer to query and publish data at 10 Hz (every 0.1 seconds)
        self.timer = self.create_timer(0.1, self.publish_imu_data)
        self.get_logger().info('IMU Publisher Node started and publishing to /imu_state_topic...')

    def calibrate_sensor(self):
        self.get_logger().info('Calibrating... Keep the sensor completely flat and still!')
        sleep(1)

        # 1. Calibrate Gyroscope (automatically enables gyro offset compensation)
        self.sensor.autoCalibrateGyroOffset()

        # 2. Calibrate Accelerometer (assumes flat surface: X=0g, Y=0g, Z=+1g)
        self.sensor.autoCalibrateXAccelOffset(0)
        self.sensor.autoCalibrateYAccelOffset(0)
        self.sensor.autoCalibrateZAccelOffset(1)
        self.sensor.setAccelOffsetEnabled(True)

        self.get_logger().info('Calibration complete!\n')

    def publish_imu_data(self):
        # Fetch raw motion values from the sensor
        data = self.sensor.getMotion6()

        # Convert raw LSB to rad/s
        gx_rad = math.radians(data[0] / GYRO_SCALE)
        gy_rad = math.radians(data[1] / GYRO_SCALE)
        gz_rad = math.radians(data[2] / GYRO_SCALE)

        # Convert raw LSB to m/s^2
        ax_ms2 = (data[3] / ACCEL_SCALE) * GRAVITY
        ay_ms2 = (data[4] / ACCEL_SCALE) * GRAVITY
        az_ms2 = (data[5] / ACCEL_SCALE) * GRAVITY

        # Construct the ROS 2 Imu message
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        # Angular velocity
        msg.angular_velocity.x = gx_rad
        msg.angular_velocity.y = gy_rad
        msg.angular_velocity.z = gz_rad

        # Linear acceleration
        msg.linear_acceleration.x = ax_ms2
        msg.linear_acceleration.y = ay_ms2
        msg.linear_acceleration.z = az_ms2

        # Populate orientation with a default identity quaternion (since orientation is not measured directly)
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = 0.0
        msg.orientation.w = 1.0

        # Publish the message
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ImuPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('IMU node stopped manually.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()