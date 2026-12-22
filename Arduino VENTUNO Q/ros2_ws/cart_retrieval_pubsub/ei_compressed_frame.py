import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class ReliableImageRelay(Node):
    def __init__(self):
        super().__init__('reliable_image_relay')

        # Best Effort QoS to match Edge Impulse / Camera source
        be_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Reliable QoS so web_video_server can accept it
        rel_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.subscription = self.create_subscription(
            Image,
            '/edgeimpulse_detector/debug_image',
            self.listener_callback,
            be_qos)

        self.publisher = self.create_publisher(
            Image,
            '/edgeimpulse_detector/debug_image_reliable',
            rel_qos)
        self.get_logger().info("Reliable Image Relay Active...")

    def listener_callback(self, msg):
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ReliableImageRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
