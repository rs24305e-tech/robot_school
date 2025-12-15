#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import depthai as dai
import numpy as np
import math

click_point = None
last_depth_frame = None

# ---- カメラ俯角 [deg]（ロボット前方向に向けて下向き）----
PITCH_DEG = 20.0
THETA = math.radians(PITCH_DEG)

# カメラ内部パラメータ（最初はダミー。実際の depth 解像度で上書きする）
FX = 600.0
FY = 600.0
CX = 320.0
CY = 240.0
intrinsics_ready = False


def compute_y_front(v, depth_m):
    """
    画素の縦座標 v（下が +）、depth [m] から
    ロボット前方向の距離 Y_front [m] を計算する。
    DepthAI の depth = z_cam（光軸方向）を前提。
    """
    global FY, CY

    d = depth_m
    if d <= 0.0:
        return None

    # 無次元の画像座標（カメラ座標系の y_cam / z_cam に相当）
    rel_v = (v - CY) / FY

    cos_t = math.cos(THETA)
    sin_t = math.sin(THETA)

    # ★ 正しい式：Y_front = d * (cosθ - sinθ * (v - CY)/FY)
    Y_front = d * (cos_t - sin_t * rel_v)
    return Y_front


def mouse_callback(event, x, y, flags, param):
    global click_point, last_depth_frame, intrinsics_ready
    if event == cv2.EVENT_LBUTTONDOWN and last_depth_frame is not None and intrinsics_ready:
        h, w = last_depth_frame.shape
        if 0 <= x < w and 0 <= y < h:
            depth_mm = int(last_depth_frame[y, x])
            if depth_mm == 0:
                print(f"({x}, {y}) : 深度測定不可（0mm）")
            else:
                d_m = depth_mm / 1000.0  # [m]
                print(f"({x}, {y}) : depth = {d_m:.3f} m")

                Y_front = compute_y_front(y, d_m)
                if Y_front is not None:
                    print(f"  -> Robot Y_front = {Y_front:.3f} [m]  (ロボット前方向の距離)")
                else:
                    print("  -> 有効な深度値ではありません")

            click_point = (x, y)


def main():
    global FX, FY, CX, CY, intrinsics_ready, last_depth_frame

    pipeline = dai.Pipeline()

    # ==== ColorCamera ====
    cam_rgb = pipeline.createColorCamera()
    cam_rgb.setBoardSocket(dai.CameraBoardSocket.RGB)
    cam_rgb.setPreviewSize(640, 480)   # ここは適当でもOK（GUI表示用）
    cam_rgb.setInterleaved(False)
    cam_rgb.setFps(10)

    # ==== StereoDepth（RGBにアラインした深度）====
    mono_left  = pipeline.createMonoCamera()
    mono_right = pipeline.createMonoCamera()
    mono_left.setBoardSocket(dai.CameraBoardSocket.LEFT)
    mono_right.setBoardSocket(dai.CameraBoardSocket.RIGHT)
    mono_left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
    mono_right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
    mono_left.setFps(10)
    mono_right.setFps(10)

    stereo = pipeline.createStereoDepth()
    stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
    stereo.setSubpixel(True)
    stereo.setDepthAlign(dai.CameraBoardSocket.RGB)

    mono_left.out.link(stereo.left)
    mono_right.out.link(stereo.right)

    # ==== 出力ノード ====
    xout_rgb = pipeline.createXLinkOut()
    xout_rgb.setStreamName("rgb")
    cam_rgb.preview.link(xout_rgb.input)

    xout_depth = pipeline.createXLinkOut()
    xout_depth.setStreamName("depth")
    stereo.depth.link(xout_depth.input)

    with dai.Device(pipeline) as device:

        q_rgb   = device.getOutputQueue("rgb",   maxSize=4, blocking=False)
        q_depth = device.getOutputQueue("depth", maxSize=4, blocking=False)

        cv2.namedWindow("rgb")
        cv2.namedWindow("depth")
        cv2.setMouseCallback("depth", mouse_callback)

        print("q で終了 / depth 画像を左クリックで、その点の距離と前方向Yを表示")

        while True:
            in_rgb   = q_rgb.tryGet()
            in_depth = q_depth.tryGet()

            if in_depth is not None:
                depth_frame = in_depth.getFrame()    # uint16 (mm)
                last_depth_frame = depth_frame

                # ★ 最初の1回だけ、depth 解像度に合わせた intrinsics を取得
                if not intrinsics_ready:
                    h, w = depth_frame.shape
                    calib = device.readCalibration()
                    K = np.array(
                        calib.getCameraIntrinsics(
                            dai.CameraBoardSocket.RGB, w, h
                        )
                    )
                    FX, FY, CX, CY = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
                    intrinsics_ready = True
                    print("Intrinsics from device (for depth size):")
                    print(f"  width={w}, height={h}")
                    print(f"  FX={FX:.1f}, FY={FY:.1f}, CX={CX:.1f}, CY={CY:.1f}")

                # 画面中央の深度表示（デバッグ用）
                h, w = depth_frame.shape
                cy, cx = h // 2, w // 2
                center_mm = int(depth_frame[cy, cx])
                if center_mm == 0:
                    center_text = "Center: 深度測定不可"
                else:
                    center_text = f"Center: {center_mm / 1000.0:.3f} m"

                max_depth_mm = 4000
                depth_vis = depth_frame.copy()
                depth_vis[depth_vis > max_depth_mm] = max_depth_mm
                depth_vis = (depth_vis / max_depth_mm * 255).astype(np.uint8)
                depth_vis = cv2.applyColorMap(depth_vis, cv2.COLORMAP_JET)

                cv2.circle(depth_vis, (cx, cy), 4, (0, 0, 0), -1)
                cv2.putText(depth_vis, center_text, (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

                if click_point is not None:
                    cv2.circle(depth_vis, click_point, 4, (255, 255, 255), -1)

                cv2.imshow("depth", depth_vis)

            if in_rgb is not None:
                frame_rgb = in_rgb.getCvFrame()
                cv2.imshow("rgb", frame_rgb)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
