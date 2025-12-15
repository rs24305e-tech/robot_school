#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import depthai as dai
import numpy as np

click_point = None
last_depth_frame = None

def mouse_callback(event, x, y, flags, param):
    global click_point, last_depth_frame
    if event == cv2.EVENT_LBUTTONDOWN and last_depth_frame is not None:
        h, w = last_depth_frame.shape
        if 0 <= x < w and 0 <= y < h:
            depth_mm = int(last_depth_frame[y, x])
            if depth_mm == 0:
                print(f"({x}, {y}) : 深度測定不可（0mm）")
            else:
                print(f"({x}, {y}) : {depth_mm / 1000.0:.3f} m")
            click_point = (x, y)

def main():
    pipeline = dai.Pipeline()

    # ==== ColorCamera（oakd_pub と合わせる）====
    cam_rgb = pipeline.createColorCamera()
    cam_rgb.setBoardSocket(dai.CameraBoardSocket.RGB)
    cam_rgb.setPreviewSize(640, 480)      # ★ oakd_pub と同じ
    cam_rgb.setInterleaved(False)
    cam_rgb.setFps(10)                    # ★ oakd_pub と同じ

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
    stereo.setDepthAlign(dai.CameraBoardSocket.RGB)  # ★ RGBにアライン

    mono_left.out.link(stereo.left)
    mono_right.out.link(stereo.right)

    # ==== 出力ノード ====
    xout_rgb = pipeline.createXLinkOut()
    xout_rgb.setStreamName("rgb")
    cam_rgb.preview.link(xout_rgb.input)

    xout_depth = pipeline.createXLinkOut()
    xout_depth.setStreamName("depth")
    stereo.depth.link(xout_depth.input)

    # ==== デバイス起動 ====
    with dai.Device(pipeline) as device:
        q_rgb   = device.getOutputQueue("rgb",   maxSize=4, blocking=False)
        q_depth = device.getOutputQueue("depth", maxSize=4, blocking=False)

        cv2.namedWindow("rgb")
        cv2.namedWindow("depth")
        cv2.setMouseCallback("depth", mouse_callback)

        print("q で終了 / depth 画像を左クリックでその点の距離を表示")

        global last_depth_frame

        while True:
            in_rgb   = q_rgb.tryGet()
            in_depth = q_depth.tryGet()

            if in_rgb is None or in_depth is None:
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
                continue

            frame_rgb   = in_rgb.getCvFrame()    # 640x480 BGR
            depth_frame = in_depth.getFrame()    # uint16 (mm)

            last_depth_frame = depth_frame

            # 画面中央の深度
            h, w = depth_frame.shape
            cy, cx = h // 2, w // 2
            center_mm = int(depth_frame[cy, cx])
            if center_mm == 0:
                center_text = "Center: 深度測定不可"
            else:
                center_text = f"Center: {center_mm / 1000.0:.3f} m"

            # depth を 0〜4m で正規化してカラーマップ
            max_depth_mm = 4000
            depth_vis = depth_frame.copy()
            depth_vis[depth_vis > max_depth_mm] = max_depth_mm
            depth_vis = (depth_vis / max_depth_mm * 255).astype(np.uint8)
            depth_vis = cv2.applyColorMap(depth_vis, cv2.COLORMAP_JET)

            # 中心点マーカー
            cv2.circle(depth_vis, (cx, cy), 4, (0, 0, 0), -1)
            cv2.putText(depth_vis, center_text, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            # クリックした場所にもマーカー
            if click_point is not None:
                cv2.circle(depth_vis, click_point, 4, (255, 255, 255), -1)

            # 表示（RGBとDepthは同じ画素座標系のはず）
            cv2.imshow("rgb", frame_rgb)
            cv2.imshow("depth", depth_vis)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
