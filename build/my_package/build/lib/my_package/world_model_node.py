#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
from dataclasses import dataclass
from typing import Dict, Optional, List

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from my_package_interfaces.msg import DetectedObject, DetectedObjectArray


@dataclass
class TrackedObject:
    """WorldModel 内部で持つ1個の物体情報"""
    stable_id: str       # O0, O1, ...
    class_name: str
    x: float
    y: float
    z: float
    confidence: float
    first_seen: Time
    last_seen: Time
    visible: bool = True


class WorldModelNode(Node):
    def __init__(self):
        super().__init__("world_model")

        # 安定オブジェクトを管理するテーブル
        self.objects: Dict[str, TrackedObject] = {}
        self.next_id = 0

        # パラメータ的な閾値
        # x,y は「cm想定」なので 10cm 以内なら同じ物体とみなす
        self.position_threshold = 50.0      # [cm]
        self.min_confidence = 0.3           # これ未満はノイズ扱い
        self.forget_after_sec = 10.0        # 10秒見えなければ忘れる

        # /detected_objects を購読
        self.sub = self.create_subscription(
            DetectedObjectArray,
            "detected_objects",
            self.detected_callback,
            10,
        )

        # /world_objects を発行
        self.pub = self.create_publisher(
            DetectedObjectArray,
            "world_objects",
            10,
        )

        # 古いオブジェクトを消すタイマー
        self.cleanup_timer = self.create_timer(1.0, self.cleanup)

        self.get_logger().info(
            "WorldModelNode started (sub: /detected_objects, pub: /world_objects)"
        )

    # ============================== メイン処理 ==============================

    def detected_callback(self, msg: DetectedObjectArray):
        now = self.get_clock().now()

        # いったん全部「見えていない」状態にしておく
        for obj in self.objects.values():
            obj.visible = False

        # 新しい検出を処理
        for det in msg.objects:
            # confidence が低いものは捨てる
            if det.confidence < self.min_confidence:
                continue

            tracked = self._match_existing(det)
            if tracked is None:
                tracked = self._create_new(det, now)
            else:
                self._update_existing(tracked, det, now)

        # 更新結果を /world_objects に Publish
        self._publish_world_objects(now, msg.header.frame_id or "camera_link")

    # ========================== マッチング・更新 ===========================

    def _match_existing(self, det: DetectedObject) -> Optional[TrackedObject]:
        """同じ class_name かつ 位置が近い既存オブジェクトを探す"""
        best_obj = None
        best_dist = float("inf")

        for obj in self.objects.values():
            # クラスが違うものは別物として扱う
            if obj.class_name != det.class_name:
                continue

            dx = obj.x - det.x
            dy = obj.y - det.y
            dist = math.hypot(dx, dy)

            if dist < self.position_threshold and dist < best_dist:
                best_dist = dist
                best_obj = obj

        return best_obj

    def _create_new(self, det: DetectedObject, now: Time) -> TrackedObject:
        """新しい物体として登録"""
        stable_id = f"O{self.next_id}"
        self.next_id += 1

        obj = TrackedObject(
            stable_id=stable_id,
            class_name=det.class_name,
            x=det.x,
            y=det.y,
            z=det.z,
            confidence=det.confidence,
            first_seen=now,
            last_seen=now,
            visible=True,
        )
        self.objects[stable_id] = obj

        self.get_logger().info(
            f"New object {stable_id}: class={det.class_name}, pos=({det.x:.1f}, {det.y:.1f})"
        )

        return obj

    def _update_existing(self, obj: TrackedObject, det: DetectedObject, now: Time):
        """既存物体の位置と信頼度を更新"""
        obj.x = det.x
        obj.y = det.y
        obj.z = det.z
        obj.confidence = det.confidence
        obj.last_seen = now
        obj.visible = True

    # ========================== Publish 部分 ===============================

    def _publish_world_objects(self, now: Time, frame_id: str):
        msg = DetectedObjectArray()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = frame_id

        for obj in self.objects.values():
            # 「見えていない物体」も出すかどうかは用途次第
            # とりあえず「見えているものだけ」出す
            if not obj.visible:
                continue

            o = DetectedObject()
            # 安定IDをここに入れる
            o.object_id = obj.stable_id
            o.class_name = obj.class_name
            o.x = obj.x
            o.y = obj.y
            o.z = obj.z
            o.confidence = obj.confidence

            # それ以外のフィールドは今は未使用なのでデフォルトのまま
            o.radius = 0.0
            o.width = 0.0
            o.height = 0.0
            o.depth = 0.0
            o.tracking_id = -1
            o.stack_level = 0
            o.support_object_id = ""
            o.occlusion_prob = 0.0
            o.grasp_score = 0.0
            o.is_target = False

            msg.objects.append(o)

        self.pub.publish(msg)

    # ========================== 古い物体の掃除 ============================

    def cleanup(self):
        """一定時間見えていない物体を削除"""
        now = self.get_clock().now()
        remove_ids: List[str] = []

        for oid, obj in self.objects.items():
            dt = (now - obj.last_seen).nanoseconds * 1e-9
            if dt > self.forget_after_sec:
                remove_ids.append(oid)

        for oid in remove_ids:
            self.get_logger().info(
                f"Remove object {oid} (not seen for {self.forget_after_sec} sec)"
            )
            del self.objects[oid]


def main(args=None):
    rclpy.init(args=args)
    node = WorldModelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
