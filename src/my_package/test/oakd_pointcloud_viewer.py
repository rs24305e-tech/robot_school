#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
OAK-D から深度画像を取得し、その場で点群として表示するスクリプト。
- DepthAI の StereoDepth で深度を取得
- キャリブレーション情報から内部パラメータを取得して 3D に再投影
- Open3D でリアルタイムに点群を表示
"""

import time
import numpy as np
import depthai as dai
import open3d as o3d


def create_pipeline(width=640, height=400):
    """
    左右モノカメラ + StereoDepth のパイプラインを構築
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
    mono_left.setBoardSocket(dai.CameraBoardSocket.LEFT)
    mono_right.setBoardSocket(dai.CameraBoardSocket.RIGHT)

    mono_left.setFps(30)
    mono_right.setFps(30)

    # StereoDepth 設定
    stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
    stereo.initialConfig.setMedianFilter(dai.MedianFilter.KERNEL_7x7)
    stereo.setLeftRightCheck(True)
    stereo.setExtendedDisparity(False)
    stereo.setSubpixel(True)  # 単位は mm

    mono_left.out.link(stereo.left)
    mono_right.out.link(stereo.right)

    stereo.depth.link(xout_depth.input)

    return pipeline


def depth_to_points(depth_frame, fx, fy, cx, cy, stride=4, max_depth_m=3.0):
    """
    深度画像 (mm) -> 3D 点群 (m)

    stride : 間引きピクセル間隔 (4 なら 4x4 ごとに1点)
    max_depth_m : これより遠い点は除外
    """
    if depth_frame.ndim != 2:
        raise ValueError("depth_frame must be 2D")

    h, w = depth_frame.shape

    # 間引き用のインデックス
    us = np.arange(0, w, stride)
    vs = np.arange(0, h, stride)
    uu, vv = np.meshgrid(us, vs)

    z = depth_frame[vv, uu].astype(np.float32) / 1000.0  # mm -> m

    # 無効値 or 遠すぎる点を除外
    valid = (z > 0) & (z < max_depth_m)

    u_valid = uu[valid].astype(np.float32)
    v_valid = vv[valid].astype(np.float32)
    z_valid = z[valid]

    # pinhole model
    x = (u_valid - cx) / fx * z_valid
    y = (v_valid - cy) / fy * z_valid

    pts = np.stack([x, y, z_valid], axis=-1)
    return pts


def main():
    # ---- パイプライン構築 ----
    pipeline = create_pipeline()

    with dai.Device(pipeline) as device:
        # 実際の出力サイズを取得（左カメラ 640x400）
        calib = device.readCalibration()
        intrinsics = calib.getCameraIntrinsics(
            dai.CameraBoardSocket.LEFT, 640, 400
        )
        fx = intrinsics[0][0]
        fy = intrinsics[1][1]
        cx = intrinsics[0][2]
        cy = intrinsics[1][2]
        print("Camera intrinsics:")
        print(np.array(intrinsics))

        depth_q = device.getOutputQueue(name="depth", maxSize=4, blocking=False)

        # ---- Open3D ビューア初期化 ----
        vis = o3d.visualization.Visualizer()
        vis.create_window("OAK-D PointCloud")
        pcd = o3d.geometry.PointCloud()
        vis.add_geometry(pcd)

        render_opt = vis.get_render_option()
        render_opt.background_color = np.asarray([0, 0, 0])
        render_opt.point_size = 2.0

        first_frame = True  # 最初のフレームかどうか
        saved_first_ply = False  # 最初の PLY を保存したか

        try:
            while True:
                in_depth = depth_q.tryGet()
                if in_depth is None:
                    time.sleep(0.01)
                    continue

                depth_frame = in_depth.getFrame()  # uint16, mm

                # ---- デバッグ表示：深度がちゃんと来ているか ----
                nonzero = np.count_nonzero(depth_frame)
                if nonzero == 0:
                    print("depth frame is all zeros")
                    time.sleep(0.05)
                    continue

                if np.random.rand() < 0.05:  # たまにだけ表示
                    nz = depth_frame[depth_frame > 0]
                    print(
                        f"depth stats: min={nz.min()} mm, "
                        f"max={depth_frame.max()} mm, "
                        f"nonzero={nonzero}"
                    )

                points = depth_to_points(
                    depth_frame, fx, fy, cx, cy,
                    stride=4,      # 間引き
                    max_depth_m=5.0  # 5m まで可視化
                )

                if points.shape[0] == 0:
                    print("no valid points after filtering")
                    continue

                # デバッグ：点の数と範囲を表示（たまに）
                if np.random.rand() < 0.05:
                    print(
                        f"points: n={points.shape[0]}, "
                        f"x=[{points[:,0].min():.2f},{points[:,0].max():.2f}], "
                        f"y=[{points[:,1].min():.2f},{points[:,1].max():.2f}], "
                        f"z=[{points[:,2].min():.2f},{points[:,2].max():.2f}]"
                    )

                # Open3D 点群更新
                pcd.points = o3d.utility.Vector3dVector(points)

                # Z に応じて簡単な色付け
                z = points[:, 2]
                z_norm = (z - z.min()) / max(z.max() - z.min(), 1e-6)
                colors = np.stack(
                    [z_norm, 1.0 - z_norm, np.zeros_like(z_norm)], axis=-1
                )
                pcd.colors = o3d.utility.Vector3dVector(colors)

                # ★最初のフレームを PLY として保存
                if not saved_first_ply:
                    o3d.io.write_point_cloud("oakd_frame.ply", pcd)
                    print("Saved first frame to oakd_frame.ply")
                    saved_first_ply = True

                vis.update_geometry(pcd)

                # ★ビューは自動調整せず、ユーザ操作に任せる
                vis.poll_events()
                vis.update_renderer()

        except KeyboardInterrupt:
            print("Exiting...")
        finally:
            vis.destroy_window()




if __name__ == "__main__":
    main()
