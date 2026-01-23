#!/usr/bin/env python3
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from math import sin, cos
from typing import Optional, Dict, Tuple, List

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import ControlWorld, SetEntityPose

from hkclr_berry_nbv_data_collection.teleop_parameters import teleop_config


class JoyButton(IntEnum):
    KEY_A = 0
    KEY_B = 1
    KEY_X = 2
    KEY_Y = 3
    KEY_SELECT = 6
    KEY_START = 7


class JoyAxis(IntEnum):
    L_LR = 0
    L_UD = 1
    R_LR = 3
    R_UD = 4


@dataclass(frozen=True)
class TeleopOutput:
    twist: Twist
    set_entity_pose: Optional[SetEntityPose.Request] = None
    control_world: Optional[ControlWorld.Request] = None
    save_images: bool = False
    pose_name: Optional[str] = None  # which predefined pose was triggered (if any)


class TeleopConfig:
    def __init__(self, params: Optional[teleop_config.Params] = None) -> None:
        self._params = params if params is not None else teleop_config.Params()

    def update(self, params: teleop_config.Params) -> None:
        self._params = params

    @staticmethod
    def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
        cy = cos(yaw * 0.5)
        sy = sin(yaw * 0.5)
        cp = cos(pitch * 0.5)
        sp = sin(pitch * 0.5)
        cr = cos(roll * 0.5)
        sr = sin(roll * 0.5)

        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        return x, y, z, w

    def _pose_entry(self, pose_name: str):
        return self._params.predefined_poses.get_entry(pose_name)

    @staticmethod
    def _get_xyz(entry) -> Tuple[float, float, float]:
        if hasattr(entry, "position"):
            return entry.position.x, entry.position.y, entry.position.z
        return entry.x, entry.y, entry.z

    @staticmethod
    def _get_rpy(entry) -> Tuple[float, float, float]:
        if hasattr(entry, "rpy"):
            return entry.rpy.roll, entry.rpy.pitch, entry.rpy.yaw
        return entry.roll, entry.pitch, entry.yaw

    def fill_set_entity_pose(self, req: SetEntityPose.Request, pose_name: str) -> None:
        entry = self._pose_entry(pose_name)
        x, y, z = self._get_xyz(entry)
        roll, pitch, yaw = self._get_rpy(entry)
        qx, qy, qz, qw = self.rpy_to_quaternion(roll, pitch, yaw)

        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        req.pose.orientation.x = float(qx)
        req.pose.orientation.y = float(qy)
        req.pose.orientation.z = float(qz)
        req.pose.orientation.w = float(qw)


class JoySignalProcessCenter:
    """
    Only public method: process(joy_msg) -> TeleopOutput
    Configure at construction time via params and entity_name.
    """

    def __init__(
        self,
        params: Optional[teleop_config.Params] = None,
        *,
        entity_name: str = "rgbd_camera",
        deadband: float = 0.05,
        trigger_on_rising_edge: bool = True,
    ) -> None:
        self._cfg = TeleopConfig(params)
        self._entity_name = entity_name
        self._deadband = float(deadband)
        self._trigger_on_rising_edge = bool(trigger_on_rising_edge)

        self._pose_button_map: Dict[JoyButton, str] = {
            JoyButton.KEY_A: "pose_init",
            JoyButton.KEY_B: "pose_1",
            JoyButton.KEY_X: "pose_2",
            JoyButton.KEY_Y: "pose_3",
        }

        self._save_image_button: JoyButton = JoyButton.KEY_SELECT

        self._prev_buttons: List[int] = []

    def process(self, joy_msg: Joy) -> TeleopOutput:
        twist = self._build_twist(joy_msg)
        save_images = self._edge_or_level(joy_msg, self._save_image_button)

        pose_req, pose_name = self._maybe_build_set_entity_pose(joy_msg)
        control_req = self._maybe_build_control_world(joy_msg)

        self._update_prev_buttons(joy_msg)

        return TeleopOutput(
            twist=twist,
            set_entity_pose=pose_req,
            control_world=control_req,
            save_images=save_images,
            pose_name=pose_name,
        )

    def _axis(self, joy_msg: Joy, axis: JoyAxis) -> float:
        idx = int(axis)
        if idx < 0 or idx >= len(joy_msg.axes):
            return 0.0
        v = float(joy_msg.axes[idx])
        return 0.0 if abs(v) < self._deadband else v

    def _button_level(self, joy_msg: Joy, button: JoyButton) -> int:
        idx = int(button)
        if idx < 0 or idx >= len(joy_msg.buttons):
            return 0
        return 1 if int(joy_msg.buttons[idx]) == 1 else 0

    def _button_rising(self, joy_msg: Joy, button: JoyButton) -> bool:
        idx = int(button)
        cur = 1 if (0 <= idx < len(joy_msg.buttons) and int(joy_msg.buttons[idx]) == 1) else 0
        prev = self._prev_buttons[idx] if (0 <= idx < len(self._prev_buttons)) else 0
        return (prev == 0) and (cur == 1)

    def _edge_or_level(self, joy_msg: Joy, button: JoyButton) -> bool:
        return self._button_rising(joy_msg, button) if self._trigger_on_rising_edge else (self._button_level(joy_msg, button) == 1)

    def _build_twist(self, joy_msg: Joy) -> Twist:
        t = Twist()
        t.linear.x = self._axis(joy_msg, JoyAxis.L_LR)
        t.linear.y = self._axis(joy_msg, JoyAxis.L_UD)
        t.angular.z = self._axis(joy_msg, JoyAxis.R_UD)
        return t

    def _maybe_build_set_entity_pose(self, joy_msg: Joy) -> Tuple[Optional[SetEntityPose.Request], Optional[str]]:
        for btn, pose_name in self._pose_button_map.items():
            if self._edge_or_level(joy_msg, btn):
                req = SetEntityPose.Request()
                req.entity.name = self._entity_name
                req.entity.type = Entity.MODEL
                self._cfg.fill_set_entity_pose(req, pose_name)
                return req, pose_name
        return None, None

    def _maybe_build_control_world(self, joy_msg: Joy) -> Optional[ControlWorld.Request]:
        _ = joy_msg
        return None

    def _update_prev_buttons(self, joy_msg: Joy) -> None:
        if len(self._prev_buttons) != len(joy_msg.buttons):
            self._prev_buttons = [0] * len(joy_msg.buttons)
        for i, b in enumerate(joy_msg.buttons):
            self._prev_buttons[i] = 1 if int(b) == 1 else 0
