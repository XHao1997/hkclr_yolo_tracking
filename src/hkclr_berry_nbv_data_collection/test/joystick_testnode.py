import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # 指向包根目录
from hkclr_berry_nbv_data_collection.joystick_transport import JoySignalProcessCenter, JoyTaskEnum

class JoystickTestNode(Node):
    def __init__(self):
        super().__init__('joystick_test_node')
        self.joy_processor = JoySignalProcessCenter()
        self.subscription = self.create_subscription(
            Joy,
            'joy',
            self.joy_callback,
            10)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

    def joy_callback(self, joy_msg: Joy):
        twist_msg = self.joy_processor.joy_to_twist(joy_msg)
        self.publisher.publish(twist_msg)
        self.get_logger().info(
            f'Published Twist: linear.x={twist_msg.linear.x}, '
            f'linear.y={twist_msg.linear.y}, '
            f'angular.z={twist_msg.angular.z}')
        

def main(args=None):
    rclpy.init(args=args)
    joystick_test_node = JoystickTestNode()
    rclpy.spin(joystick_test_node)
    joystick_test_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()