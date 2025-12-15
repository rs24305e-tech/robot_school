#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
import depthai as dai
import numpy as np


class OakDCameraNode(Node):
    def __init__(self):
        super().__init__('oakd_pub')

        pipeline = dai.Pipeline()

        # ===============================
        # RGB（640x480, 10fps）
        # ===============================
        self.rgb_w = 640
        self.rgb_h = 480
        fps = 10

        cam_rgb = pipeline.createColorCamera()
        cam_rgb.setBoardSocket(dai.CameraBoardSocket.RGB)
        cam_rgb.setPreviewSize(self.rgb_w, self.rgb_h)
        cam_rgb.setInterleaved(False)
        cam_rgb.setFps(fps)

        xout_rgb = pipeline.createXLinkOut()
        xout_rgb.setStreamName("rgb")
        cam_rgb.preview.link(xout_rgb.input)

        # ===============================
        # StereoDepth（RGB aligned + 640x480）
        # ===============================
        mono_left = pipeline.createMonoCamera()
        mono_right = pipeline.createMonoCamera()
        mono_left.setBoardSocket(dai.CameraBoardSocket.LEFT)
        mono_right.setBoardSocket(dai.CameraBoardSocket.RIGHT)
        mono_left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        mono_right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        mono_left.setFps(fps)
        mono_right.setFps(fps)

        stereo = pipeline.createStereoDepth()
        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
        stereo.setSubpixel(True)

        # ★重要：RGBにアライン
        stereo.setDepthAlign(dai.CameraBoardSocket.RGB)
        # ★重要：出力サイズをRGBに合わせる
        stereo.setOutputSize(self.rgb_w, self.rgb_h)

        mono_left.out.link(stereo.left)
        mono_right.out.link(stereo.right)

        xout_depth = pipeline.createXLinkOut()
        xout_depth.setStreamName("depth")
        stereo.depth.link(xout_depth.input)

        # ===============================
        # Device start
        # ===============================
        self.device = dai.Device(pipeline)

        # ===============================
        # ROS publishers
        # ===============================
        self.rgb_pub = self.create_publisher(Image, 'camera/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, 'camera/depth/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, 'camera/camera_info', 10)

        self.q_rgb = self.device.getOutputQueue("rgb", maxSize=4, blocking=False)
        self.q_depth = self.device.getOutputQueue("depth", maxSize=4, blocking=False)

        # ===============================
        # CameraInfo を 1回だけ作る（intrinsics/distortion を読む）
        # ===============================
        self.camera_info_msg = self._make_camera_info_msg()

        # 10Hz
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info("oakd_pub started (RGB + aligned depth + camera_info)")

    def _make_camera_info_msg(self) -> CameraInfo:
        calib = self.device.readCalibration()

        # RGBプレビューサイズに合わせた内部パラメータ
        K = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.RGB, self.rgb_w, self.rgb_h), dtype=np.float64)

        fx = float(K[0, 0])
        fy = float(K[1, 1])
        cx = float(K[0, 2])
        cy = float(K[1, 2])

        # 歪み係数（取れない環境もあるので例外対策）
        D = []
        try:
            # returns list (k1,k2,p1,p2,k3, ...)
            D = [float(x) for x in calib.getDistortionCoefficients(dai.CameraBoardSocket.RGB)]
        except Exception:
            D = []

        msg = CameraInfo()
        msg.header.frame_id = "camera_link"
        msg.width = self.rgb_w
        msg.height = self.rgb_h

        # distortion
        msg.distortion_model = "plumb_bob"
        msg.d = D

        # K (3x3)
        msg.k = [
            fx, 0.0, cx,
            0.0, fy, cy,
            0.0, 0.0, 1.0
        ]

        # R (3x3) = identity
        msg.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        ]

        # P (3x4) （とりあえず単眼の投影）
        msg.p = [
            fx, 0.0, cx, 0.0,
            0.0, fy, cy, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]

        self.get_logger().info(f"CameraInfo: fx={fx:.2f}, fy={fy:.2f}, cx={cx:.2f}, cy={cy:.2f}, D_len={len(D)}")
        return msg

    def timer_callback(self):
        now = self.get_clock().now().to_msg()

        # camera_info は毎回同じ内容なので stamp だけ更新して publish
        info = self.camera_info_msg
        info.header.stamp = now
        self.info_pub.publish(info)

        in_rgb = self.q_rgb.tryGet()
        if in_rgb is not None:
            frame = in_rgb.getCvFrame()  # 640x480 BGR

            msg = Image()
            msg.header.stamp = now
            msg.header.frame_id = "camera_link"
            msg.height = frame.shape[0]
            msg.width = frame.shape[1]
            msg.encoding = 'bgr8'
            msg.is_bigendian = False
            msg.step = frame.shape[1] * 3
            msg.data = frame.tobytes()
            self.rgb_pub.publish(msg)

        in_depth = self.q_depth.tryGet()
        if in_depth is not None:
            depth_frame = in_depth.getFrame()  # 640x480 uint16 [mm]

            msg = Image()
            msg.header.stamp = now
            msg.header.frame_id = "camera_link"
            msg.height = depth_frame.shape[0]
            msg.width = depth_frame.shape[1]
            msg.encoding = '16UC1'
            msg.is_bigendian = False
            msg.step = depth_frame.shape[1] * 2
            msg.data = depth_frame.tobytes()
            self.depth_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OakDCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
