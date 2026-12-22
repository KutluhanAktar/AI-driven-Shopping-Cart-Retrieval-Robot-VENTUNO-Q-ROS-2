#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
from vision_msgs.msg import Detection2DArray
from arduino.router_bridge import Bridge
import math

class RobotBridgeRouterNode(Node):
    def __init__(self):
        super().__init__('robot_bridge_router_node')
        
        # Initialize and connect to the Arduino Router Bridge
        self.bridge = Bridge()
        self.get_logger().info('Connecting to Arduino Router Bridge...')
        
        if not self.bridge.connect(timeout=5):
            self.get_logger().error('Failed to connect to Arduino Router Bridge!')
        else:
            self.get_logger().info('Connected to Arduino Router Bridge successfully.')

        # 1. Subscribe to the /cmd_vel topic (Motors/Drive)
        self.cmd_vel_subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # 2. Subscribe to the /lift/cmd topic (Lifting Mechanism Height)
        self.lift_subscription = self.create_subscription(
            Float32,
            '/lift/cmd',
            self.lift_callback,
            10
        )

        # 3. Subscribe to the /actuator/cmd topic (Telescopic Actuator Stroke)
        self.actuator_subscription = self.create_subscription(
            Float32,
            '/actuator/cmd',
            self.actuator_callback,
            10
        )

        # 4. Subscribe to Edge Impulse Detections (/edgeimpulse_detector/detections)
        self.edge_impulse_subscription = self.create_subscription(
            Detection2DArray,
            '/edgeimpulse_detector/detections',
            self.edge_impulse_callback,
            10
        )

        self.get_logger().info('Subscribed to /cmd_vel, /lift/cmd, /actuator/cmd, and /edgeimpulse_detector/detections. Ready to forward commands to MCU...')

    def cmd_vel_callback(self, msg: Twist):
        # Extract velocity variables for your sketch's kinematics:
        x = float(msg.linear.x)
        y = float(msg.linear.y)
        theta = float(msg.linear.z)
        degree = math.degrees(theta) % 360

        # Send motor command data to the Arduino sketch using notify (fire-and-forget)
        try:
            self.bridge.notify("update_motors", x, y, degree)
        except Exception as e:
            self.get_logger().error(f'Failed to send motor command to MCU via bridge: {e}')

    def lift_callback(self, msg: Float32):
        # Extract target height value (in cm)
        height = float(msg.data)

        # Send lift mechanism data to the Arduino sketch via bridge
        try:
            self.bridge.notify("update_lift", height)
        except Exception as e:
            self.get_logger().error(f'Failed to send lift command to MCU via bridge: {e}')

    def actuator_callback(self, msg: Float32):
        # Extract telescopic actuator stroke percentage (0 to 100)
        stroke = float(msg.data)

        # Send actuator stroke data to the Arduino sketch via bridge
        try:
            self.bridge.notify("update_actuator", stroke)
        except Exception as e:
            self.get_logger().error(f'Failed to send actuator command to MCU via bridge: {e}')

    def edge_impulse_callback(self, msg: Detection2DArray):
        # Parse vision_msgs/msg/Detection2DArray
        detected_object = "None"
        threshold = 0.65
        
        for detection in msg.detections:
            # Each detection contains results (hypothesis array), parse the results to obtain the class with highest score above the given threshold.
            for result in detection.results:
                class_id = result.hypothesis.class_id
                score = result.hypothesis.score
                if(score > threshold):
                    threshold = score
                    detected_object = class_id

        # If there is an object detected with a score higher than the threshold, notify the MCU accordingly.    
        if(detected_object != "None"):
            self.get_logger().info(f'Edge Impulse Detections Found: {detected_object}')
            try:
                # Forward detection results to the MCU/Arduino bridge
                self.bridge.notify("update_cart_detection", detected_object)
            except Exception as e:
                self.get_logger().error(f'Failed to send vision detection to MCU via bridge: {e}')

    def destroy_node(self):
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RobotBridgeRouterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
    
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
