#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import depthai as dai
import numpy as np

# クリックした位置の深度を表示するためのグローバル変数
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
                print(f"({x}, {y}) : {depth_mm/1000.0:.3f} m")
            click_point = (x, y)

def main():
    # パイプライン作成
    pipeline = dai.Pipeline()

    # 左右モノクロカメラ
    mono_left = pipeline.create(dai.node.MonoCamera)
    mono_right = pipeline.create(dai.node.MonoCamera)
    mono_left.setBoardSocket(dai.CameraBoardSocket.LEFT)
    mono_right.setBoardSocket(dai.CameraBoardSocket.RIGHT)
    mono_left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
    mono_right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)

    # ステレオ深度ノード
    stereo = pipeline.create(dai.node.StereoDepth)
    stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
    stereo.setSubpixel(True)  # 精度向上 (0.1ピクセル単位)
    stereo.setDepthAlign(dai.CameraBoardSocket.RGB)  # 必要に応じて変更

    mono_left.out.link(stereo.left)
    mono_right.out.link(stereo.right)

    # 出力ノード（XLinkOut）
    xout_depth = pipeline.create(dai.node.XLinkOut)
    xout_depth.setStreamName("depth")
    stereo.depth.link(xout_depth.input)

    # デバイスに接続してパイプライン開始
    with dai.Device(pipeline) as device:
        depth_queue = device.getOutputQueue(name="depth", maxSize=4, blocking=False)

        cv2.namedWindow("depth")
        cv2.setMouseCallback("depth", mouse_callback)

        print("q キーで終了、左クリックでその点の深度を表示します。")

        while True:
            in_depth = depth_queue.get()
            depth_frame = in_depth.getFrame()  # uint16, 単位は mm

            # グローバルに保存（クリック時に参照）
            global last_depth_frame
            last_depth_frame = depth_frame

            # 画面中央の深度を取得
            h, w = depth_frame.shape
            center_y, center_x = h // 2, w // 2
            center_depth_mm = int(depth_frame[center_y, center_x])

            if center_depth_mm == 0:
                center_text = "Center: 深度測定不可"
            else:
                center_text = f"Center: {center_depth_mm/1000.0:.3f} m"

            # 可視化用に正規化してカラーマップ
            depth_vis = depth_frame.copy()
            # 表示しやすいように一定距離までをクリップ（例: 4m）
            max_depth_mm = 4000
            depth_vis[depth_vis > max_depth_mm] = max_depth_mm
            depth_vis = (depth_vis / max_depth_mm * 255).astype(np.uint8)
            depth_vis = cv2.applyColorMap(depth_vis, cv2.COLORMAP_JET)

            # 中心点にマークを描画
            cv2.circle(depth_vis, (center_x, center_y), 4, (0, 0, 0), -1)
            # テキスト描画
            cv2.putText(depth_vis, center_text, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            # 最後にクリックした点にもマークを表示
            if click_point is not None:
                cv2.circle(depth_vis, click_point, 4, (255, 255, 255), -1)

            cv2.imshow("depth", depth_vis)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break

        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
