#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
OAK-D の深度から PointCloud2 を Publish して RViz で点群を表示するノード

- DepthAI StereoDepth で深度を取得 (mm)
- カメラ内部パラメータから 3D 点群に再投影 (m)
- /oakd/points (sensor_msgs/PointCloud2) として publish
- frame_id は camera_link （必要なら後で変更）
"""

import math
import time
import numpy as np
import depthai as dai

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2


def create_pipeline():
    """
    左右モノカメラ + StereoDepth パイプライン
    """
    pipeline = dai.Pipeline()

    mono_left  = pipeline.create(dai.node.MonoCamera)
    mono_right = pipeline.create(dai.node.MonoCamera)
    stereo     = pipeline.create(dai.node.StereoDepth)
    xout_depth = pipeline.create(dai.node.XLinkOut)

    xout_depth.setStreamName("depth")

    # 解像度とソケット設定
    mono_left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
    mono_right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)

    # DeprecationWarning は出るけど動作はする
    mono_left.setBoardSocket(dai.CameraBoardSocket.LEFT)
    mono_right.setBoardSocket(dai.CameraBoardSocket.RIGHT)

    mono_left.setFps(30)
    mono_right.setFps(30)

    # StereoDepth 設定
    stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
    stereo.initialConfig.setMedianFilter(dai.MedianFilter.KERNEL_7x7)
    stereo.setLeftRightCheck(True)
    stereo.setExtendedDisparity(False)
    stereo.setSubpixel(True)  # 深度単位は mm

    mono_left.out.link(stereo.left)
    mono_right.out.link(stereo.right)
    stereo.depth.link(xout_depth.input)

    return pipeline


def depth_to_points(depth_frame, fx, fy, cx, cy,
                    stride=4, max_depth_m=5.0):
    """
    深度画像 (mm) -> 3D 点群 (m) : shape (N, 3)

    stride      : 何ピクセルごとにサンプリングするか（間引き）
    max_depth_m : これより遠い点を捨てる
    """
    h, w = depth_frame.shape

    # 間引きインデックス
    us = np.arange(0, w, stride, dtype=np.int32)
    vs = np.arange(0, h, stride, dtype=np.int32)
    uu, vv = np.meshgrid(us, vs)

    z = depth_frame[vv, uu].astype(np.float32) / 1000.0  # mm -> m

    # 無効 or 遠すぎる点を除外
    valid = (z > 0.0) & (z < max_depth_m)
    if not np.any(valid):
        return np.empty((0, 3), dtype=np.float32)

    u_valid = uu[valid].astype(np.float32)
    v_valid = vv[valid].astype(np.float32)
    z_valid = z[valid]

    # pinhole カメラモデル
    x = (u_valid - cx) / fx * z_valid
    y = (v_valid - cy) / fy * z_valid

    pts = np.stack([x, y, z_valid], axis=-1).astype(np.float32)
    return pts


class OakDPointCloudNode(Node):
    def __init__(self):
        super().__init__("oakd_pointcloud_node")

        self.declare_parameter("stride", 4)
        self.declare_parameter("max_depth_m", 5.0)
        self.declare_parameter("frame_id", "camera_link")

        self.stride = int(self.get_parameter("stride").get_parameter_value().integer_value)
        self.max_depth_m = float(self.get_parameter("max_depth_m").get_parameter_value().double_value)
        self.frame_id = self.get_parameter("frame_id").get_parameter_value().string_value

        # DepthAI パイプライン／デバイス準備
        self.get_logger().info("Creating DepthAI pipeline...")
        pipeline = create_pipeline()
        self.device = dai.Device(pipeline)

        # カメラ内部パラメータ取得（解像度 640x400 前提）
        calib = self.device.readCalibration()
        intrinsics = calib.getCameraIntrinsics(
            dai.CameraBoardSocket.LEFT, 640, 400
        )
        self.fx = intrinsics[0][0]
        self.fy = intrinsics[1][1]
        self.cx = intrinsics[0][2]
        self.cy = intrinsics[1][2]

        self.get_logger().info(f"Intrinsics fx={self.fx:.2f}, fy={self.fy:.2f}, "
                               f"cx={self.cx:.2f}, cy={self.cy:.2f}")

        self.depth_q = self.device.getOutputQueue(
            name="depth", maxSize=4, blocking=False
        )

        # Publisher
        self.pub = self.create_publisher(PointCloud2, "oakd/points", 10)

        # 30Hz 相当
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)
        self.get_logger().info("OakDPointCloudNode started.")

    def timer_callback(self):
        in_depth = self.depth_q.tryGet()
        if in_depth is None:
            return

        depth_frame = in_depth.getFrame()  # uint16, mm
        if depth_frame is None or depth_frame.size == 0:
            return

        points = depth_to_points(
            depth_frame, self.fx, self.fy, self.cx, self.cy,
            stride=self.stride,
            max_depth_m=self.max_depth_m,
        )
        n = points.shape[0]
        if n == 0:
            return

        # PointCloud2 メッセージ作成
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.frame_id

        # create_cloud_xyz32 は (x, y, z) のリストを想定
        cloud_msg = pc2.create_cloud_xyz32(header, points.tolist())

        self.pub.publish(cloud_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OakDPointCloudNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
