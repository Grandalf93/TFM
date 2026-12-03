import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
import math

class DiffDriveOdometry(Node):
    def __init__(self):
        super().__init__('diff_drive_odometry')

        # Robot Kinematics Parameters
        self.declare_parameter('wheel_radius', 0.033)      # Meters
        self.declare_parameter('wheel_separation', 0.16)   # Meters
        self.declare_parameter('left_wheel_joint', 'base_left_wheel_joint')
        self.declare_parameter('right_wheel_joint', 'base_right_wheel_joint')
        
        self.R = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        self.left_joint = self.get_parameter('left_wheel_joint').value
        self.right_joint = self.get_parameter('right_wheel_joint').value
        
        # Internal State Variables
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        
        self.left_wheel_vel = 0.0
        self.right_wheel_vel = 0.0
        self.gyro_z = 0.0 # Yaw rate
        
        self.last_time = self.get_clock().now()
        
        # Subscriptions
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu_state_topic',
            self.imu_callback,
            10
        )
        
        # Publisher
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.get_logger().info("Differential Drive Position Tracker Node Initialized.")

    def joint_callback(self, msg: JointState):
        """Extracts wheel joint velocities from the JointState message."""
        try:
            left_idx = msg.name.index(self.left_joint)
            right_idx = msg.name.index(self.right_joint)
            self.left_wheel_vel = msg.velocity[left_idx]
            self.right_wheel_vel = msg.velocity[right_idx]
        except ValueError:
            pass
            
    def imu_callback(self, msg: Imu):
        """Extracts the yaw rate."""
        self.gyro_z = msg.angular_velocity.z
        self.update_odometry()
        
    def update_odometry(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return
        
        # 1. Compute linear velocity (using wheel encoders)
        v_left = self.left_wheel_vel * self.R
        v_right = self.right_wheel_vel * self.R
        v = (v_right + v_left) / 2.0  # Linear speed
        
        # 2. Extract Angular Velocity
        omega = self.gyro_z
        
        # 3. Integrate Pose to calculate self.x and self.y
        delta_th = omega * dt
        self.th += delta_th
        
        delta_x = v * math.cos(self.th) * dt
        delta_y = v * math.sin(self.th) * dt
        
        self.x += delta_x
        self.y += delta_y
        
        self.last_time = current_time
        
        # 4. Publish Odometry msg (with updated self.x and self.y)
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        
        # Standard default identity orientation (since only position x/y is needed)
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = 0.0
        odom.pose.pose.orientation.w = 1.0
        
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = omega
        
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()