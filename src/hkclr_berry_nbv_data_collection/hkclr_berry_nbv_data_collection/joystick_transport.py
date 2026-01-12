#/usr/bin/env python3
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Union

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import ControlWorld, SetEntityPose
from hkclr_berry_nbv_data_collection.teleop_parameters import (teleop_config)
import logging

class JoyButton(IntEnum):
    KEY_A = 0
    KEY_B = 1
    KEY_X = 2
    KEY_Y = 3
    # ... 按你的手柄映射继续补


class JoyAxis(IntEnum):
    L_LR = 0
    L_UD = 1
    R_LR = 3
    R_UD = 4
    # ... 按你的手柄映射继续补


class JoyTaskEnum(IntEnum):
    TASK_NONE = 0
    TASK_TWIST = 1
    TASK_SET_ENTITY_POSE = 2
    TASK_CONTROL_WORLD = 3 



class JoySignalProcessCenter:
    def __init__(self):
        self._load_config()

    def _load_config(self):
        self.pose_names = teleop_config.Params.pose_names
        self.predefined_poses = teleop_config.Params.predefined_poses   
        self.joystick_config = teleop_config.Params.joystick
        logging.info("Joystick configuration loaded.")
        logging.info(f"Pose names: {self.pose_names}")
        logging.info(f"Joystick config: {self.joystick_config}")
        



    def process(self, joy_msg: Joy, task_type: JoyTaskEnum) -> Twist | SetEntityPose.Request | ControlWorld.Request | None:
        if task_type == JoyTaskEnum.TASK_TWIST:
            return self.joy_to_twist(joy_msg)
        if task_type == JoyTaskEnum.TASK_SET_ENTITY_POSE:
            return self.joy_to_set_entity_pose(joy_msg)
        if task_type == JoyTaskEnum.TASK_CONTROL_WORLD:
            return self.joy_to_control_world(joy_msg)
        return None

    def joy_to_set_entity_pose(self, joy_msg: Joy) -> SetEntityPose.Request:
        _ = joy_msg
        req = SetEntityPose.Request()
        req.entity.name = "rgbd_camera"
        req.entity.type = Entity.MODEL  # 需要确保你导入的是 ros_gz_interfaces.msg.Entity
        req.pose.position.x = 0.0
        req.pose.position.y = 0.0
        req.pose.position.z = 1.0
        req.pose.orientation.w = 1.0
        return req

    def joy_to_control_world(self, joy_msg: Joy) -> ControlWorld.Request:
        _ = joy_msg
        req = ControlWorld.Request()
        # ControlWorld.Request.world_control: pause/step/multi_step/reset/... :contentReference[oaicite:2]{index=2}
        # 例如：req.world_control.pause = True
        return req

    def joy_to_twist(self, joy_msg: Joy) -> Twist:
        t = Twist()
        # 示例映射：左摇杆控制平移，右摇杆控制偏航（按你手柄实际轴定义调整）
        t.linear.x = joy_msg.axes[JoyAxis.L_LR]
        t.linear.y = joy_msg.axes[JoyAxis.L_UD]
        t.angular.z = joy_msg.axes[JoyAxis.R_UD]
        return t
