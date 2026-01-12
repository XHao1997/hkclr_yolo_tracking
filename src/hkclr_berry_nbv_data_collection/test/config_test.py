#/usr/bin/env python3
from hkclr_berry_nbv_data_collection.teleop_parameters import (teleop_config)

import rclpy
import rclpy.node

class MinimalParam(rclpy.node.Node):
    def __init__(self):
        super().__init__('teleop_param_node')
        self.timer = self.create_timer(1, self.timer_callback)

        self.param_listener = teleop_config.ParamListener(self)
        self.params = self.param_listener.get_params()
        self.param_listener.set_user_callback(self.reconfigure_callback)
        self.get_logger().info("teleop_param_node has been started.")
        self.get_logger().info(f"Pose names count: {len(self.params.pose_names)}")
        self.get_logger().info(f"pose1 x: {self.params.predefined_poses.get_entry('pose_1').position.x}")
        self.get_logger().info(f"pose1 y: {self.params.predefined_poses.get_entry('pose_1').position.y}")
        self.get_logger().info(f"pose1 z: {self.params.predefined_poses.get_entry('pose_1').position.z}")
        self.get_logger().info(f"pose1 roll: {self.params.predefined_poses.get_entry('pose_1').orientation.roll}")
        self.get_logger().info(f"pose1 pitch: {self.params.predefined_poses.get_entry('pose_1').orientation.pitch}")
        self.get_logger().info(f"pose1 yaw: {self.params.predefined_poses.get_entry('pose_1').orientation.yaw}")
        self.get_logger().info(f"All pose names: {self.params.pose_names}")
   

   
   

   
   
   
    def timer_callback(self):
        if self.param_listener.is_old(self.params):
            self.param_listener.refresh_dynamic_parameters()
            self.params = self.param_listener.get_params()



    def reconfigure_callback(self, parameters):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = MinimalParam()
    rclpy.spin(node)


if __name__ == '__main__':
    main()