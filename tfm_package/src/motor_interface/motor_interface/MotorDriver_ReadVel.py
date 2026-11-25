import rclpy
from rclpy.node import Node
from dynamixel_sdk import *
from sensor_msgs.msg import JointState
from custom_interfaces.msg import WheelSpeed
import math

# Protocol 2.0 control table addresses
OPERATING_MODE_ADDRESS = 11    # 1 Byte (1 = velocity control mode)
TORQUE_ON_ADDRESS = 64         # 1 Byte
GOAL_VELOCITY_ADDRESS = 104    # 4 Bytes
PRESENT_VELOCITY_ADDRESS = 128 # 4 Bytes [1.2]
PRESENT_POSITION_ADDRESS = 132 # 4 Bytes [1.2]

VELOCITY_MODE = 1
MAX_VELOCITY = 1023            # Velocity limit in Dynamixel units


class MotorDriverVel(Node):
    def __init__(self):
        super().__init__('motor_driver_vel')

        # Parameters (use "/dev/ttyUSB0" on Linux or "COM3" on Windows)
        self.declare_parameter('device_name', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 1000000)
        self.declare_parameter('dxl_id_1', 41)
        self.declare_parameter('dxl_id_2', 40)

        # Added parameters for the odometry node to match joint configurations
        self.declare_parameter('left_wheel_joint', 'base_left_wheel_joint')
        self.declare_parameter('right_wheel_joint', 'base_right_wheel_joint')
        self.declare_parameter('pub_frequency', 20.0) # Frequency to read status & publish (Hz)

        device_name = self.get_parameter('device_name').value
        baudrate = self.get_parameter('baudrate').value
        self.dxl_ids = [self.get_parameter('dxl_id_1').value,
                        self.get_parameter('dxl_id_2').value]
                        
        self.left_joint = self.get_parameter('left_wheel_joint').value
        self.right_joint = self.get_parameter('right_wheel_joint').value
        pub_frequency = self.get_parameter('pub_frequency').value

        # Initializing Handler objects (one port handles the entire daisy chain)
        self.portHandler = PortHandler(device_name)
        self.packetHandler = PacketHandler(2.0)

        if not self.portHandler.openPort():
            raise RuntimeError(f"Failed to open port {device_name}")
        if not self.portHandler.setBaudRate(baudrate):
            self.portHandler.closePort()
            raise RuntimeError(f"Failed to set baudrate {baudrate}")

        # Disable torque, switch to velocity mode, enable torque
        for dxl_id in self.dxl_ids:
            self.write1(dxl_id, TORQUE_ON_ADDRESS, 0)
            self.write1(dxl_id, OPERATING_MODE_ADDRESS, VELOCITY_MODE)
            self.write1(dxl_id, TORQUE_ON_ADDRESS, 1)

        self.get_logger().info(f"[+] Daisy-chained communication initialized on {device_name}.")
        self.get_logger().info(f"[+] Torque enabled for Motors {self.dxl_ids}.")

        # JointState Publisher (Published to the standard /joint_states topic)
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Subscriber to the wheel speeds published by DiffRobotKinematics
        self.subscription = self.create_subscription(
            WheelSpeed,
            '/wheel_speed_topic',
            self.wheel_speed_callback,
            10
        )

        # Create a timer to read feedback values and publish JointState [1.6]
        self.timer = self.create_timer(1.0 / pub_frequency, self.publish_joint_states)

        self.get_logger().info("Listening to /wheel_speed_topic and publishing to /joint_states.")

    def check_result(self, dxl_id, dxl_comm_result, dxl_error):
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f"Motor {dxl_id} Error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            return False
        if dxl_error != 0:
            self.get_logger().error(f"Motor {dxl_id} Status Error: {self.packetHandler.getRxPacketError(dxl_error)}")
            return False
        return True

    def write1(self, dxl_id, address, value):
        result, error = self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, address, value)
        return self.check_result(dxl_id, result, error)

    def to_signed_32bit(self, val):
        """Helper to convert unsigned 32-bit output from SDK read functions into signed numbers."""
        if val >= 0x80000000:
            val -= 0x100000000
        return val

    def wheel_speed_callback(self, msg: WheelSpeed):
        motor_id = msg.id
        if motor_id not in self.dxl_ids:
            self.get_logger().warn(f"Received speed for ID {motor_id}, not one of {self.dxl_ids}")
            return

        # Clamp velocity to the allowed range
        velocity = int(max(-MAX_VELOCITY, min(MAX_VELOCITY, msg.speed_value)))

        self.get_logger().info(f"Motor Velocities {msg.speed_value}")

        result, error = self.packetHandler.write4ByteTxRx(
            self.portHandler, motor_id, GOAL_VELOCITY_ADDRESS, velocity
        )
        if self.check_result(motor_id, result, error):
            self.get_logger().debug(f"Motor {motor_id} velocity set to {velocity}")

    def publish_joint_states(self):
        """Reads motor positions/velocities over the SDK, converts to ROS units, and publishes."""
        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = [self.left_joint, self.right_joint]

        positions = []
        velocities = []

        for dxl_id in self.dxl_ids:
            # 1. Read Present Position (Address 132, 4 Bytes) [1.2, 1.5]
            pos_raw, result, error = self.packetHandler.read4ByteTxRx(
                self.portHandler, dxl_id, PRESENT_POSITION_ADDRESS
            )
            if self.check_result(dxl_id, result, error):
                pos_val = self.to_signed_32bit(pos_raw)
                # XM430-W350 encoder resolution is 4096 pulses per single revolution [1.3]
                pos_rad = pos_val * (2.0 * math.pi / 4096.0)
                positions.append(pos_rad)
            else:
                positions.append(0.0)

            # 2. Read Present Velocity (Address 128, 4 Bytes) [1.2, 1.5]
            vel_raw, result, error = self.packetHandler.read4ByteTxRx(
                self.portHandler, dxl_id, PRESENT_VELOCITY_ADDRESS
            )
            if self.check_result(dxl_id, result, error):
                vel_val = self.to_signed_32bit(vel_raw)
                # XM430 Velocity unit: 1 unit = 0.229 rpm. Convert to rad/s [1.3, 1.5]:
                # rad/s = raw_val * 0.229 * (2 * pi / 60)
                vel_rad_s = vel_val * 0.229 * (2.0 * math.pi / 60.0)
                velocities.append(vel_rad_s)
            else:
                velocities.append(0.0)

        joint_state.position = positions
        joint_state.velocity = velocities

        # Publish the joint state message
        self.joint_state_pub.publish(joint_state)

    def cleanup(self):
        # Stop motors, disable torque and close the port
        for dxl_id in self.dxl_ids:
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, GOAL_VELOCITY_ADDRESS, 0)
            self.write1(dxl_id, TORQUE_ON_ADDRESS, 0)
        self.portHandler.closePort()
        self.get_logger().info("[+] Torque disabled and port closed.")


def main(args=None):
    rclpy.init(args=args)
    node = MotorDriverVel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()