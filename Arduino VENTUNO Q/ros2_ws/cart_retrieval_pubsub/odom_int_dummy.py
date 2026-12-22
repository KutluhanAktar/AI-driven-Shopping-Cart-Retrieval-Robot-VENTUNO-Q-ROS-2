import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Twist
from tf2_ros import TransformBroadcaster
import math

class ManualOdometryPublisher(Node):
    def __init__(self):
        super().__init__('manual_odometry_publisher')
        
        # Publisher for the odometry topic
        self.publisher_ = self.create_publisher(Odometry, 'odom', 10)
        
        # Subscriber for movement commands from the web UI / cmd_vel
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        # TF broadcaster to link 'odom' and 'base_link' frames
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Timer to update and publish data at 20 Hz
        self.timer_period = 0.05 
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        
        # --- Manual Odometry State Variables ---
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        # World-frame velocity tracking from keyboard teleop
        self.vx = 0.0     # East/West (ROS X) velocity
        self.vy = 0.0     # North/South (ROS Y) velocity
        self.vtheta = 0.0 # Angular velocity

    def cmd_vel_callback(self, msg):
        # In index.js, twist is published as:
        # linear.x = linearY (W/S -> ROS +X/-X)
        # linear.y = linearX (A/D -> ROS +Y/-Y, note sign inversion if A is left/+Y in ROS)
        self.vx = msg.linear.x
        self.vy = msg.linear.y  # Negate if JS passes left as negative and right as positive
        self.vtheta = msg.angular.z

        # Automatically align robot heading to the direction of travel when moving
        if abs(self.vx) > 1e-4 or abs(self.vy) > 1e-4:
            self.theta = math.atan2(self.vy, self.vx)

    def timer_callback(self):
        current_time = self.get_clock().now().to_msg()
        dt = self.timer_period
        
        # Integrate world-frame velocities directly so pressing Right moves +Y/East 
        # and pressing Up moves +X/North without double-rotating by self.theta
        self.x += self.vx * dt
        self.y += self.vy * dt
        
        if abs(self.vtheta) > 1e-4:
            self.theta += self.vtheta * dt

        # Convert theta (yaw) to a quaternion for TF and Odometry
        qx, qy, qz, qw = self.euler_to_quaternion(0.0, 0.0, self.theta)

        # 1. Publish the TF transform (Odom -> Base Link)
        t = TransformStamped()
        t.header.stamp = current_time
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        
        self.tf_broadcaster.sendTransform(t)

        # 2. Populate and publish the nav_msgs/Odometry message
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        # Set Position & Orientation
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        # Set Body-Frame Linear Speed (forward speed along current heading)
        forward_speed = math.hypot(self.vx, self.vy)
        odom_msg.twist.twist.linear.x = forward_speed
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.angular.z = self.vtheta

        self.publisher_.publish(odom_msg)

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return qx, qy, qz, qw

def main(args=None):
    rclpy.init(args=args)
    node = ManualOdometryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
