#!/usr/bin/env python3
from __future__ import annotations

from typing import List, Dict, Any, Optional

import cv2
import numpy as np
import torch

import rclpy
from rclpy.lifecycle import LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.lifecycle import LifecycleState
from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSReliabilityPolicy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from vision_msgs.msg import BoundingBox2D, BoundingBox2DArray

from ultralytics import YOLO  # type: ignore
from ultralytics.engine.results import Results


class YoloNode(LifecycleNode):

    def __init__(self) -> None:
        super().__init__("yolo_detection_node")

        # node configuration for YOLO detection
        self.declare_parameter("image_raw_topic", "/rgbd_camera/image")
        self.declare_parameter("image_reliability", int(QoSReliabilityPolicy.BEST_EFFORT))
        self.declare_parameter("yolo_encoding", "bgr8")
        self.declare_parameter("visualize_result", True)

        # yolo model parameters
        self.declare_parameter("device", "cuda:0")
        self.declare_parameter("model", "/home/hao/hkclr_yolo_tracking/src/hkclr_berry_nbv_yolo/weights/best.pt")
        self.declare_parameter("conf_threshold", 0.5)
        self.declare_parameter("iou_threshold", 0.5)
        self.declare_parameter("fuse_model", False)
        self.declare_parameter("half", False)

        self.declare_parameter("image_height", 480)
        self.declare_parameter("image_width", 640)
        self.declare_parameter("retina_masks", False)

        self.declare_parameter("result_topic_name", "/berry_detection_result")
        self.declare_parameter("detection_visualize_topic_name", "/yolo_detection_image")

        # NEW: mask topic
        self.declare_parameter("segment_visualize_topic_name", "/yolo_detection_mask")

        # runtime fields
        self.cv_bridge: Optional[CvBridge] = None
        self.image_qos_profile: Optional[QoSProfile] = None
        self._sub = None
        self._pub = None
        self._vis_pub = None
        self._mask_pub = None  # NEW
        self.yolo: Optional[YOLO] = None

    # ---------------------- lifecycle callbacks ----------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info(f"[{self.get_name()}] Configuring...")

        # parameters
        self.image_raw_topic: str = self.get_parameter("image_raw_topic").get_parameter_value().string_value
        self.image_reliability: int = int(self.get_parameter("image_reliability").get_parameter_value().integer_value)
        self.yolo_encoding: str = self.get_parameter("yolo_encoding").get_parameter_value().string_value
        self.visualize_result: bool = bool(self.get_parameter("visualize_result").get_parameter_value().bool_value)

        self.device: str = self.get_parameter("device").get_parameter_value().string_value
        self.model_path: str = self.get_parameter("model").get_parameter_value().string_value
        self.conf_threshold: float = float(self.get_parameter("conf_threshold").get_parameter_value().double_value)
        self.iou_threshold: float = float(self.get_parameter("iou_threshold").get_parameter_value().double_value)
        self.fuse_model: bool = bool(self.get_parameter("fuse_model").get_parameter_value().bool_value)
        self.half: bool = bool(self.get_parameter("half").get_parameter_value().bool_value)

        self.image_height: int = int(self.get_parameter("image_height").get_parameter_value().integer_value)
        self.image_width: int = int(self.get_parameter("image_width").get_parameter_value().integer_value)
        self.retina_masks: bool = bool(self.get_parameter("retina_masks").get_parameter_value().bool_value)

        self.result_topic_name: str = self.get_parameter("result_topic_name").get_parameter_value().string_value
        self.detection_visualize_topic_name: str = self.get_parameter("detection_visualize_topic_name").get_parameter_value().string_value

        # NEW
        self.segment_visualize_topic_name: str = self.get_parameter("segment_visualize_topic_name").get_parameter_value().string_value

        # QoS
        try:
            reliability = QoSReliabilityPolicy(self.image_reliability)
        except Exception:
            reliability = QoSReliabilityPolicy.BEST_EFFORT

        self.image_qos_profile = QoSProfile(
            reliability=reliability,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1,
        )

        # publishers
        self._pub = self.create_lifecycle_publisher(
            BoundingBox2DArray, self.result_topic_name, 10
        )

        if self.visualize_result:
            self._vis_pub = self.create_lifecycle_publisher(
                Image, self.detection_visualize_topic_name, 10
            )

        # NEW: mask publisher
        self._mask_pub = self.create_lifecycle_publisher(
            Image, self.segment_visualize_topic_name, 10
        )

        self.cv_bridge = CvBridge()

        self.get_logger().info(f"[{self.get_name()}] Configured")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info(f"[{self.get_name()}] Activating...")

        # activate lifecycle publishers
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret

        try:
            self.yolo = YOLO(self.model_path)
        except Exception as e:
            self.get_logger().error(f"Failed to load model '{self.model_path}': {e}")
            return TransitionCallbackReturn.ERROR

        if self.fuse_model and self.yolo is not None:
            try:
                self.get_logger().info("Fusing model (Conv+BN)...")
                self.yolo.fuse()
            except Exception as e:
                self.get_logger().warning(f"Fuse failed (ignored): {e}")

        if self.image_qos_profile is not None:
            self._sub = self.create_subscription(
                Image, self.image_raw_topic, self.image_cb, self.image_qos_profile
            )

        self.get_logger().info(f"[{self.get_name()}] Activated")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info(f"[{self.get_name()}] Deactivating...")

        if self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None

        self.yolo = None
        if "cuda" in self.device:
            try:
                torch.cuda.empty_cache()
            except Exception:
                pass

        ret = super().on_deactivate(state)
        self.get_logger().info(f"[{self.get_name()}] Deactivated")
        return ret

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info(f"[{self.get_name()}] Cleaning up...")

        if self._pub is not None:
            self.destroy_publisher(self._pub)
            self._pub = None

        if self._vis_pub is not None:
            self.destroy_publisher(self._vis_pub)
            self._vis_pub = None

        if self._mask_pub is not None:  # NEW
            self.destroy_publisher(self._mask_pub)
            self._mask_pub = None

        self.cv_bridge = None
        self.image_qos_profile = None

        ret = super().on_cleanup(state)
        self.get_logger().info(f"[{self.get_name()}] Cleaned up")
        return ret

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info(f"[{self.get_name()}] Shutting down...")
        ret = super().on_shutdown(state)
        self.get_logger().info(f"[{self.get_name()}] Shut down")
        return ret

    # ---------------------- helpers ----------------------

    def _extract_boxes(self, r: Results) -> List[Dict[str, Any]]:
        dets: List[Dict[str, Any]] = []
        if self.yolo is None:
            return dets

        # Normal axis-aligned boxes
        if getattr(r, "boxes", None) is not None and r.boxes is not None and len(r.boxes) > 0:
            xywh = r.boxes.xywh.detach().cpu().numpy()  # pyright: ignore[reportAttributeAccessIssue] # (N,4)
            cls = r.boxes.cls.detach().cpu().numpy().astype(int)  # pyright: ignore[reportAttributeAccessIssue] # (N,)
            conf = r.boxes.conf.detach().cpu().numpy().astype(float)  # pyright: ignore[reportAttributeAccessIssue] # (N,)

            for i in range(xywh.shape[0]):
                bb = BoundingBox2D()
                # FIX: BoundingBox2D.center is Pose2D: x,y,theta (no .position)
                bb.center.position.x = float(xywh[i, 0])
                bb.center.position.y = float(xywh[i, 1])
                bb.center.theta = 0.0
                bb.size_x = float(xywh[i, 2])
                bb.size_y = float(xywh[i, 3])

                cid = int(cls[i])
                dets.append(
                    {
                        "bbox": bb,
                        "class_id": cid,
                        "class_name": str(self.yolo.names.get(cid, str(cid))),
                        "score": float(conf[i]),
                    }
                )

        # Oriented bounding boxes (optional)
        elif getattr(r, "obb", None) is not None and r.obb is not None and r.obb.cls is not None and r.obb.cls.shape[0] > 0:
            xywhr = r.obb.xywhr.detach().cpu().numpy()  # pyright: ignore[reportAttributeAccessIssue] # (N,5)
            cls = r.obb.cls.detach().cpu().numpy().astype(int) # pyright: ignore[reportAttributeAccessIssue]
            conf = r.obb.conf.detach().cpu().numpy().astype(float) # pyright: ignore[reportAttributeAccessIssue]

            for i in range(xywhr.shape[0]):
                bb = BoundingBox2D()
                bb.center.position.x = float(xywhr[i, 0])
                bb.center.position.y = float(xywhr[i, 1])
                bb.center.theta = float(xywhr[i, 4])
                bb.size_x = float(xywhr[i, 2])
                bb.size_y = float(xywhr[i, 3])

                cid = int(cls[i])
                dets.append(
                    {
                        "bbox": bb,
                        "class_id": cid,
                        "class_name": str(self.yolo.names.get(cid, str(cid))),
                        "score": float(conf[i]),
                    }
                )

        return dets

    def _publish_union_mask(self, r: Results, header) -> None:
        """
        Publish a single union mask (mono8) to /yolo_detection_mask.
        - 0 background
        - 255 foreground (any instance)
        """
        if self._mask_pub is None or self.cv_bridge is None:
            return
        if getattr(r, "masks", None) is None or r.masks is None:
            return
        if getattr(r.masks, "data", None) is None or r.masks.data is None:
            return
        if r.masks.data.numel() == 0: # pyright: ignore[reportAttributeAccessIssue]
            return

        try:
            # r.masks.data: (N, Hm, Wm), float/bool
            m = r.masks.data
            if isinstance(m, torch.Tensor):
                m = m.detach()
            else:
                m = torch.as_tensor(m)

            # union
            union = torch.any(m > 0.5, dim=0).to(torch.uint8) * 255  # (Hm, Wm) uint8

            mask_np = union.cpu().numpy()  # uint8

            # ensure same size as incoming image
            # (If retina_masks=True, usually already equals orig image size)
            # You can always force resize to (image_width, image_height) to be safe.
            if mask_np.shape[0] != self.image_height or mask_np.shape[1] != self.image_width:
                mask_np = cv2.resize(
                    mask_np,
                    (self.image_width, self.image_height),
                    interpolation=cv2.INTER_NEAREST,
                )

            mask_msg = self.cv_bridge.cv2_to_imgmsg(mask_np, encoding="mono8")
            mask_msg.header = header
            self._mask_pub.publish(mask_msg)

        except Exception as e:
            self.get_logger().warning(f"Mask publish failed: {e}")

    # ---------------------- callback ----------------------

    def image_cb(self, msg: Image) -> None:
        if self.yolo is None or self.cv_bridge is None or self._pub is None:
            return

        try:
            cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding=self.yolo_encoding)
        except Exception as e:
            self.get_logger().warning(f"cv_bridge conversion failed: {e}")
            return

        half = bool(self.half and ("cuda" in self.device))

        try:
            preds = self.yolo.predict(
                source=cv_image,
                verbose=False,
                stream=False,
                conf=self.conf_threshold,
                iou=self.iou_threshold,
                imgsz=(self.image_height, self.image_width),
                half=half,
                retina_masks=self.retina_masks,
                device=self.device,
            )
        except Exception as e:
            self.get_logger().warning(f"YOLO predict failed: {e}")
            return

        if not preds:
            self.get_logger().warning("YOLO predict returned no results")
            return

        # move to cpu for safety (boxes/masks extraction)
        r: Results = preds[0].cpu()

        # publish boxes
        dets = self._extract_boxes(r)
        boxes_msg = BoundingBox2DArray()
        boxes_msg.header = msg.header
        boxes_msg.boxes = [d["bbox"] for d in dets]
        self._pub.publish(boxes_msg)

        # NEW: publish segmentation union mask
        self._publish_union_mask(r, msg.header)

        # visualization (optional)
        if self.visualize_result and self._vis_pub is not None:
            try:
                vis = r.plot(labels=False, masks=False)  # you can set masks=True if you want overlay
                vis_msg = self.cv_bridge.cv2_to_imgmsg(vis, encoding="bgr8")
                vis_msg.header = msg.header
                self._vis_pub.publish(vis_msg)
            except Exception as e:
                self.get_logger().warning(f"Visualization failed: {e}")


def main() -> None:
    rclpy.init()
    node = YoloNode()

    node.trigger_configure()
    node.trigger_activate()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.trigger_deactivate()
            node.trigger_cleanup()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
