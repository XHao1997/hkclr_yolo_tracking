#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

class CloudFrameRelay(Node):
    def __init__(self):
        super().__init__('fix_pc_tf')
        self.declare_parameter('input', '/rgbd_camera/points')
        self.declare_parameter('output', '/rgbd_camera/points_fixed')
        self.declare_parameter('new_frame', 'rgbd_camera/rgbd_camera_link')

        inp = self.get_parameter('input').get_parameter_value().string_value
        out = self.get_parameter('output').get_parameter_value().string_value
        self.new_frame = self.get_parameter('new_frame').get_parameter_value().string_value

        self.pub = self.create_publisher(PointCloud2, out, 10)
        self.sub = self.create_subscription(PointCloud2, inp, self.cb, 10)

    def cb(self, msg: PointCloud2):
        msg.header.frame_id = self.new_frame
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = CloudFrameRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
