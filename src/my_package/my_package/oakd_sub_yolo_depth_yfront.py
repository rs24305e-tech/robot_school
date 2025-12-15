#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

import torch
from yolox.data.data_augment import preproc
from yolox.data.datasets import COCO_CLASSES
from yolox.exp import get_exp
from yolox.utils import postprocess, vis

from my_package_interfaces.msg import DetectedObject, DetectedObjectArray


class YoloDepthYFront(Node):
    def __init__(self):
        super().__init__("oakd_sub_yolo_depth_yfront")

        # ===== 基本設定 =====
        self.frame_count = 0
        self.processing = False
        self.bridge = CvBridge()

        # 推論周期
        self.infer_every_n = 5

        # bottle のみ（COCO id 39）
        self.wanted_ids = {39}

        # 深度スケール（16UC1: mm -> m）
        self.depth_scale = 0.001

        # 俯角（ロボット前方向に対して下向き）
        self.pitch_deg = 20.0
        self.theta = np.deg2rad(self.pitch_deg)
        self.cos_t = float(np.cos(self.theta))
        self.sin_t = float(np.sin(self.theta))

        # ===== 物体サイズ推定用パラメータ =====
        self.trim_percentile = 10.0   # 深度外れ値除去（上下10%捨てる、0で無効）
        self.bbox_shrink = 0.1        # bbox を上下左右10%縮めて使う（0で無効）

        # ロボット座標でのカメラ原点→base_link原点の平行移動（X右が+）
        # 「変換すると +1.5cm 出る」= それを打ち消すので -0.015
        self.robot_x_offset = -0.015  # [m]

        # ===== camera_info（元の値を保存）=====
        self.caminfo_fx = None
        self.caminfo_fy = None
        self.caminfo_cx = None
        self.caminfo_cy = None
        self.caminfo_w = None
        self.caminfo_h = None
        self._logged_caminfo = False

        # ===== 補正後 intrinsics（画像サイズに合わせた値）=====
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        # ===== 最新 depth を保持 =====
        self.latest_depth = None

        # ===== ROS I/O =====
        self.sub_rgb = self.create_subscription(Image, "camera/image_raw", self.rgb_cb, 10)
        self.sub_depth = self.create_subscription(Image, "camera/depth/image_raw", self.depth_cb, 10)
        self.sub_info = self.create_subscription(CameraInfo, "camera/camera_info", self.info_cb, 10)

        # 出力
        self.pub = self.create_publisher(DetectedObjectArray, "detected_objects_yfront", 10)

        # ===== YOLOX =====
        exp = get_exp(None, "yolox-s")
        self.model = exp.get_model()
        self.model.eval()

        ckpt = torch.load(
            "/home/yasutaka/YOLOX/yolox_ckpts/yolox_s.pth",
            map_location="cpu",
            weights_only=False
        )
        self.model.load_state_dict(ckpt["model"], strict=False)

        self.preproc_size = exp.test_size
        self.model.float().eval()
        self.num_classes = exp.num_classes

        self.conf_thre = 0.25
        self.nms_thre = 0.45

        # GUI
        self.have_gui = os.environ.get("QT_QPA_PLATFORM") not in ("offscreen", "minimal")
        if self.have_gui:
            cv2.startWindowThread()
            cv2.namedWindow("yolo_depth_yfront", cv2.WINDOW_NORMAL)

        self.get_logger().info("Started oakd_sub_yolo_depth_yfront.")
        self.get_logger().info("Publish: /detected_objects_yfront (DetectedObjectArray)")

    # ---------- callbacks ----------
    def info_cb(self, msg: CameraInfo):
        # K = [fx 0 cx; 0 fy cy; 0 0 1]
        k = msg.k
        self.caminfo_fx = float(k[0])
        self.caminfo_fy = float(k[4])
        self.caminfo_cx = float(k[2])
        self.caminfo_cy = float(k[5])
        self.caminfo_w = int(msg.width)
        self.caminfo_h = int(msg.height)

        if not self._logged_caminfo:
            self.get_logger().info(
                f"CameraInfo received: {self.caminfo_w}x{self.caminfo_h} "
                f"fx={self.caminfo_fx:.2f}, fy={self.caminfo_fy:.2f}, "
                f"cx={self.caminfo_cx:.2f}, cy={self.caminfo_cy:.2f}"
            )
            self._logged_caminfo = True

    def depth_cb(self, msg: Image):
        try:
            if msg.encoding == "16UC1":
                depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1").astype(np.float32)
                depth *= self.depth_scale  # m
            elif msg.encoding == "32FC1":
                depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1").astype(np.float32)
                # 既にmの場合が多いが、必要ならdepth_scaleを変える
                
            else:
                self.get_logger().warn(f"Unsupported depth encoding: {msg.encoding}")
                return

            self.latest_depth = depth
        except Exception as e:
            self.get_logger().error(f"depth_cb convert error: {e}")

    def _update_intrinsics_scaled(self, img_w: int, img_h: int):
        """
        camera_info が来ている場合：camera_info のサイズ → 現在の画像サイズへスケール補正
        来ていない場合：最低限の近似（中心=画像中心、fx=fy=img_w）
        """
        if (self.caminfo_fx is None) or (self.caminfo_w is None) or (self.caminfo_w <= 0) or (self.caminfo_h <= 0):
            # fallback
            self.fx = float(img_w)
            self.fy = float(img_w)
            self.cx = float(img_w) / 2.0
            self.cy = float(img_h) / 2.0
            return

        sx = float(img_w) / float(self.caminfo_w)
        sy = float(img_h) / float(self.caminfo_h)

        self.fx = self.caminfo_fx * sx
        self.fy = self.caminfo_fy * sy
        self.cx = self.caminfo_cx * sx
        self.cy = self.caminfo_cy * sy

    def rgb_cb(self, msg: Image):
        self.frame_count += 1

        if self.processing:
            return
        if self.frame_count % self.infer_every_n != 0:
            return
        if self.latest_depth is None:
            return

        self.processing = True
        try:
            img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            depth = self.latest_depth

            # aligned前提のサイズ一致チェック
            if depth.shape[0] != img.shape[0] or depth.shape[1] != img.shape[1]:
                self.get_logger().warn(
                    f"Size mismatch: rgb={img.shape[1]}x{img.shape[0]} depth={depth.shape[1]}x{depth.shape[0]}. "
                    f"Need RGB-aligned depth."
                )
                return

            h, w = depth.shape[:2]

            # ★ camera_info サイズ補正込み intrinsics 更新
            self._update_intrinsics_scaled(w, h)

            # -------- YOLO 推論 --------
            ipt, r = preproc(img, self.preproc_size)
            ipt = torch.from_numpy(ipt).unsqueeze(0).float()

            with torch.no_grad():
                out = postprocess(
                    self.model(ipt),
                    self.num_classes,
                    self.conf_thre,
                    self.nms_thre,
                    class_agnostic=True,
                )

            bboxes = []
            class_ids = []
            scores = []

            if out[0] is not None:
                _b = out[0][:, :4] / r
                _cls = out[0][:, 6]
                _scr = out[0][:, 4] * out[0][:, 5]

                keep = [i for i, c in enumerate(_cls) if int(c) in self.wanted_ids]
                _b = _b[keep]
                _cls = _cls[keep]
                _scr = _scr[keep]

                bboxes = _b.cpu().numpy() if hasattr(_b, "cpu") else np.array(_b)
                class_ids = [int(c) for c in _cls]
                scores = _scr.tolist()

            # 可視化（任意）
            vis_img = img.copy()
            if len(bboxes) > 0:
                vis_img = vis(vis_img, bboxes, np.array(scores), np.array(class_ids), 0.1, COCO_CLASSES)

            # -------- bbox内深度 → Y_front & サイズ --------
            msg_array = DetectedObjectArray()
            msg_array.header.stamp = self.get_clock().now().to_msg()
            msg_array.header.frame_id = "base_link"  # obj.y をロボット前方向距離として扱う

            for i, (x0, y0, x1, y1) in enumerate(bboxes):
                # bbox int化
                ix0 = int(max(0, min(w - 1, np.floor(x0))))
                iy0 = int(max(0, min(h - 1, np.floor(y0))))
                ix1 = int(max(0, min(w - 1, np.ceil(x1))))
                iy1 = int(max(0, min(h - 1, np.ceil(y1))))
                if ix1 <= ix0 or iy1 <= iy0:
                    continue

                # bbox縮小（余白除去）
                bw = ix1 - ix0
                bh = iy1 - iy0
                sx = int(bw * self.bbox_shrink)
                sy = int(bh * self.bbox_shrink)
                sx = min(sx, bw // 4)
                sy = min(sy, bh // 4)

                rx0 = ix0 + sx
                ry0 = iy0 + sy
                rx1 = ix1 - sx
                ry1 = iy1 - sy
                if rx1 <= rx0 or ry1 <= ry0:
                    continue

                # bbox中心画素（アンカー用：表示＆Y/Z計算）
                u_center = (rx0 + rx1) * 0.5
                v_center = (ry0 + ry1) * 0.5


                # ============================================================
                # ROI（2D）→ 有効点から d と Xを共通で作る（点群風で安定）
                # ============================================================
                roi2d = depth[ry0:ry1, rx0:rx1].astype(np.float32)  # [m]
                mask = np.isfinite(roi2d) & (roi2d > 0.0)

                if np.count_nonzero(mask) < 30:
                    continue

                ys = np.arange(ry0, ry1, dtype=np.float32)
                xs = np.arange(rx0, rx1, dtype=np.float32)
                uu, vv = np.meshgrid(xs, ys)

                uu = uu[mask]
                vv = vv[mask]
                dd = roi2d[mask]

                # 深度の外れ値除去（uu,vv,dd を同期して削る）
                if self.trim_percentile > 0.0 and dd.size >= 30:
                    lo = np.percentile(dd, self.trim_percentile)
                    hi = np.percentile(dd, 100.0 - self.trim_percentile)
                    keep = (dd >= lo) & (dd <= hi)
                    uu = uu[keep]
                    vv = vv[keep]
                    dd = dd[keep]

                if dd.size < 10:
                    continue

                # 代表深度（中央値）
                d = float(np.median(dd))  # [m]

                # ROI内のXcを全部計算して中央値（点群風）
                Xc_all = ((uu - self.cx) / self.fx) * dd
                X_right = float(np.median(Xc_all)) + self.robot_x_offset


                # ============================================================
                # Y/Zは引き続き bbox中心点（u_center, v_center）でOK
                # （必要なら後でY/Zも同様に中央値化できます）
                # ============================================================
                Yc = ((v_center - self.cy) / self.fy) * d
                Zc = d

                Y_front = (self.cos_t * Zc) + (self.sin_t * (-Yc))
                Z_up    = (-self.sin_t * Zc) + (self.cos_t * (-Yc)) + 0.32

                # サイズ推定（m）
                px_w = float(rx1 - rx0)
                px_h = float(ry1 - ry0)
                obj_width_m = (px_w / self.fx) * d
                obj_height_m = (px_h / self.fy) * d

                # publish obj
                obj = DetectedObject()
                obj.object_id = f"obj_{i}"
                obj.class_name = COCO_CLASSES[class_ids[i]]

                # 位置（ロボット座標：X右, Y前, Z上）
                obj.x = float(X_right)
                obj.y = float(Y_front)
                obj.z = float(Z_up)


                obj.depth = float(d)
                obj.width = float(obj_width_m)
                obj.height = float(obj_height_m)

                obj.radius = 0.0
                obj.confidence = float(scores[i]) if i < len(scores) else 0.0
                obj.tracking_id = -1
                obj.stack_level = 0
                obj.support_object_id = ""
                obj.occlusion_prob = 0.0
                obj.grasp_score = 0.0
                obj.is_target = False

                msg_array.objects.append(obj)

                if self.have_gui:
                    # 緑 bbox
                    cv2.rectangle(vis_img, (rx0, ry0), (rx1, ry1), (0, 255, 0), 2)

                    # 表示アンカー：bbox中心（画素）
                    ax = int(np.clip(u_center, 0, w - 1))
                    ay = int(np.clip(v_center, 0, h - 1))

                    # 中心の小さい丸点
                    cv2.circle(vis_img, (ax, ay), 3, (0, 255, 0), -1)

                    # 表示テキスト
                    line1 = f"X={X_right:+.3f}  Y={Y_front:+.3f}  Z={Z_up:+.3f}"
                    line2 = f"W={obj_width_m:.3f}  H={obj_height_m:.3f}"

                    font = cv2.FONT_HERSHEY_SIMPLEX
                    scale = 0.45
                    thickness = 1
                    outline = 3
                    line_gap = 16
                    margin = 8

                    # --- テキストサイズ取得 ---
                    (tw1, th1), _ = cv2.getTextSize(line1, font, scale, thickness)
                    (tw2, th2), _ = cv2.getTextSize(line2, font, scale, thickness)
                    text_width = max(tw1, tw2)

                    # --- 右に置けるか判定 ---
                    if ax + margin + text_width < w:
                        # 右側に表示
                        tx = ax + margin
                    else:
                        # 右が無理なら左側に表示
                        tx = max(0, ax - margin - text_width)

                    # 縦位置（画面外に出ないように軽く補正）
                    ty = int(np.clip(ay, th1 + 2, h - 2))

                    # --- 1行目（X,Y,Z）---
                    cv2.putText(vis_img, line1, (tx, ty),
                                font, scale, (0, 0, 0), outline, cv2.LINE_AA)
                    cv2.putText(vis_img, line1, (tx, ty),
                                font, scale, (0, 255, 0), thickness, cv2.LINE_AA)

                    # --- 2行目（W,H）---
                    cv2.putText(vis_img, line2, (tx, ty + line_gap),
                                font, scale, (0, 0, 0), outline, cv2.LINE_AA)
                    cv2.putText(vis_img, line2, (tx, ty + line_gap),
                                font, scale, (0, 255, 0), thickness, cv2.LINE_AA)


            # publish array
            self.pub.publish(msg_array)

            if self.have_gui:
                cv2.imshow("yolo_depth_yfront", vis_img)
                cv2.waitKey(1)

        finally:
            self.processing = False

    def destroy_node(self):
        if self.have_gui:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = YoloDepthYFront()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
