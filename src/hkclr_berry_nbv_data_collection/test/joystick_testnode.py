#!/usr/bin/env python3
import os
from pathlib import Path
from threading import Lock
from typing import Optional

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.client import Client
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy

from sensor_msgs.msg import Joy, Image
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from ros_gz_interfaces.srv import SetEntityPose

from hkclr_berry_nbv_data_collection.teleop_parameters import teleop_config
from modules.joystick_transport import JoySignalProcessCenter


class JoystickTeleopSaveNode(Node):
    def __init__(self):
        super().__init__("joystick_teleop_save_node")

        # -------------------------
        # Parameters
        # -------------------------
        self.declare_parameter("joy_topic", "joy")
        self.declare_parameter("cmd_vel_topic", "rgbd_camera/cmd_vel")

        self.declare_parameter("entity_name", "rgbd_camera")
        self.declare_parameter("use_set_entity_pose", True)
        self.declare_parameter("set_entity_pose_service", "/world/default/set_entity_pose")

        self.declare_parameter("trigger_on_rising_edge", True)
        self.declare_parameter("deadband", 0.05)

        self.declare_parameter("enable_image_saving", True)
        self.declare_parameter("rgb_image_topic", "/rgbd_camera/image")
        self.declare_parameter("depth_image_topic", "/rgbd_camera/depth_image")
        self.declare_parameter("save_dir", str(Path(__file__).resolve().parent / "teleop_images"))
        self.declare_parameter("save_depth_as_npy_if_float", True)

        self.declare_parameter("joy_timeout_sec", 0.3)

        # -------------------------
        # Locks
        # -------------------------
        self._cfg_lock = Lock()
        self._img_lock = Lock()

        # -------------------------
        # Teleop config (dynamic params)
        # -------------------------
        self.param_listener = teleop_config.ParamListener(self)
        self.params = self.param_listener.get_params()

        self.entity_name = str(self.get_parameter("entity_name").value)
        self.deadband = float(self.get_parameter("deadband").value)
        self.trigger_on_rising_edge = bool(self.get_parameter("trigger_on_rising_edge").value)

        self.joy_processor = JoySignalProcessCenter(
            params=self.params,
            entity_name=self.entity_name,
            deadband=self.deadband,
            trigger_on_rising_edge=self.trigger_on_rising_edge,
        )
        self._param_timer = self.create_timer(1.0, self._refresh_params)

        # -------------------------
        # QoS
        # -------------------------
        joy_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        joy_qos.lifespan = Duration(nanoseconds=200_000_000)

        cmd_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        cmd_qos.lifespan = Duration(nanoseconds=200_000_000)

        img_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        # -------------------------
        # Pub/Sub
        # -------------------------
        joy_topic = str(self.get_parameter("joy_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)

        self.create_subscription(Joy, joy_topic, self.joy_callback, joy_qos)
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, cmd_qos)
        self.save_event_pub = self.create_publisher(String, "save_image_event", 10)

        # -------------------------
        # SetEntityPose client (optional)
        # -------------------------
        self.use_set_entity_pose = bool(self.get_parameter("use_set_entity_pose").value)
        self.set_pose_cli: Optional[Client] = None
        self._last_srv_warn_ns = 0

        if self.use_set_entity_pose:
            srv_name = str(self.get_parameter("set_entity_pose_service").value)
            self.set_pose_cli = self.create_client(SetEntityPose, srv_name)

        # -------------------------
        # Image saving (optional)
        # -------------------------
        self.enable_image_saving = bool(self.get_parameter("enable_image_saving").value)
        self.rgb_topic = str(self.get_parameter("rgb_image_topic").value)
        self.depth_topic = str(self.get_parameter("depth_image_topic").value)
        self.save_dir = Path(os.path.expanduser(str(self.get_parameter("save_dir").value)))
        self.save_dir.mkdir(parents=True, exist_ok=True)

        self._last_rgb: Optional[Image] = None
        self._last_depth: Optional[Image] = None

        self._bridge = None
        if self.enable_image_saving:
            try:
                from cv_bridge import CvBridge  # type: ignore
                self._bridge = CvBridge()
                self.create_subscription(Image, self.rgb_topic, self._rgb_cb, img_qos)
                if self.depth_topic:
                    self.create_subscription(Image, self.depth_topic, self._depth_cb, img_qos)
            except Exception as e:
                self.get_logger().warn(f"cv_bridge not available, disable image saving: {e}")
                self.enable_image_saving = False

        # -------------------------
        # Watchdog
        # -------------------------
        self.joy_timeout_sec = float(self.get_parameter("joy_timeout_sec").value)
        self._last_joy_stamp = self.get_clock().now()
        self.create_timer(0.05, self._watchdog)

        self.get_logger().info("JoystickTeleopSaveNode started.")

    # -------------------------
    # Timers
    # -------------------------
    def _refresh_params(self):
        try:
            if not self.param_listener.is_old(self.params):
                return
            self.param_listener.refresh_dynamic_parameters()
            self.params = self.param_listener.get_params()
            with self._cfg_lock:
                self.joy_processor = JoySignalProcessCenter(
                    params=self.params,
                    entity_name=self.entity_name,
                    deadband=self.deadband,
                    trigger_on_rising_edge=self.trigger_on_rising_edge,
                )
        except Exception as e:
            self.get_logger().error(f"refresh params failed: {e}")

    def _watchdog(self):
        dt = (self.get_clock().now() - self._last_joy_stamp).nanoseconds * 1e-9
        if dt > self.joy_timeout_sec:
            self.cmd_pub.publish(Twist())

    # -------------------------
    # Callbacks
    # -------------------------
    def _rgb_cb(self, msg: Image):
        with self._img_lock:
            self._last_rgb = msg

    def _depth_cb(self, msg: Image):
        with self._img_lock:
            self._last_depth = msg

    def joy_callback(self, joy_msg: Joy):
        self._last_joy_stamp = self.get_clock().now()

        with self._cfg_lock:
            out = self.joy_processor.process(joy_msg)

        # 1) publish twist
        self.cmd_pub.publish(out.twist)

        # 2) optional gazebo pose command
        if (
            self.use_set_entity_pose
            and self.set_pose_cli is not None
            and out.set_entity_pose is not None
        ):
            if self.set_pose_cli.service_is_ready():
                self.set_pose_cli.call_async(out.set_entity_pose)
            else:
                # warn at most every ~2s
                now_ns = self.get_clock().now().nanoseconds
                if now_ns - self._last_srv_warn_ns > 2_000_000_000:
                    self.get_logger().warn("SetEntityPose service not ready; skip pose command.")
                    self._last_srv_warn_ns = now_ns

        # 3) optional save images
        if out.save_images and self.enable_image_saving and self._bridge is not None:
            self._save_latest_images(tag=out.pose_name or "manual")

    # -------------------------
    # Save logic
    # -------------------------
    def _save_latest_images(self, tag: str):
        with self._img_lock:
            rgb = self._last_rgb
            depth = self._last_depth

        if rgb is None:
            self.get_logger().warn("Save triggered but no RGB image received yet.")
            return

        sec = int(rgb.header.stamp.sec)
        nsec = int(rgb.header.stamp.nanosec)
        stamp_str = f"{sec}.{nsec:09d}"

        try:
            rgb_cv = self._bridge.imgmsg_to_cv2(rgb, desired_encoding="bgr8")
            rgb_path = self.save_dir / f"{stamp_str}_{tag}_rgb.png"
            cv2.imwrite(str(rgb_path), rgb_cv)
        except Exception as e:
            self.get_logger().error(f"save RGB failed: {e}")
            return

        if depth is not None and self.depth_topic:
            try:
                depth_cv = self._bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
                save_float_as_npy = bool(self.get_parameter("save_depth_as_npy_if_float").value)
                if save_float_as_npy and np.issubdtype(depth_cv.dtype, np.floating):
                    depth_path = self.save_dir / f"{stamp_str}_{tag}_depth.npy"
                    np.save(str(depth_path), depth_cv)
                else:
                    depth_path = self.save_dir / f"{stamp_str}_{tag}_depth.png"
                    cv2.imwrite(str(depth_path), depth_cv)
            except Exception as e:
                self.get_logger().warn(f"save depth failed (ignored): {e}")

        evt = String()
        evt.data = f"saved: {stamp_str} tag={tag} dir={self.save_dir}"
        self.save_event_pub.publish(evt)
        self.get_logger().info(evt.data)


def main(args=None):
    rclpy.init(args=args)
    node = JoystickTeleopSaveNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
