import os
# os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")  # ★ Qt を headless に
import matplotlib
matplotlib.use("Agg")                                  # ★ matplotlib も headless

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import torch
from yolox.data.data_augment import preproc
from yolox.data.datasets import COCO_CLASSES
from yolox.exp import get_exp
from yolox.utils import postprocess, vis
import matplotlib.pyplot as plt
from pathlib import Path
import numpy as np

from my_package.projective_transformation import (
    get_projective_matrix, projective_transformation, show_image, pixel_to_real_coordinate
)
from my_package_interfaces.msg import DetectedObject, DetectedObjectArray




TMP_PNG = Path("/tmp/analysis.png")
WINDOW_NAME = "Analysis"

def analyze_with_matplotlib(row_img_bgr, transformed_img_rgb, out_path: Path = TMP_PNG,
                            detected_objs_real_coodinates: list = []):
    """左: raw画像 / 右: 白地グラフにロボット座標点＋(X,Y)[cm]＋5cmグリッド。x=0中央, y=0下端を必ず表示"""
    row_rgb = cv2.cvtColor(row_img_bgr, cv2.COLOR_BGR2RGB)

    fig, axs = plt.subplots(1, 2, figsize=(10, 5))

    # 左：raw
    axs[0].imshow(row_rgb)
    axs[0].axis("off")
    axs[0].set_title("row image")

    # 右：白地グラフ
    ax = axs[1]
    ax.set_title("robot XY (projected bottle bottoms)")
    ax.set_facecolor("white")
    ax.set_xlabel("X [cm]")
    ax.set_ylabel("Y [cm]")
    ax.grid(True, linewidth=0.6)
    ax.set_aspect("equal", adjustable="box")

    step_cm = 10  # ★ 5cm刻み

    xs_cm, ys_cm = [], []
    for (rx, ry) in detected_objs_real_coodinates:
        # corrected_real_coordinate と同じ（cm）
        x_cm = rx - 30 - 30
        y_cm = -(ry - 100 - 100 - 50)

        xs_cm.append(float(x_cm))
        ys_cm.append(float(y_cm))

    import math
    margin_cm = 10  # 余白（cm）

    if len(xs_cm) > 0:
        # x=0を中央にしたいので左右対称レンジにする
        max_abs_x = max(max(abs(x) for x in xs_cm), 0.0)
        x_half = math.ceil((max_abs_x + margin_cm) / step_cm) * step_cm
        ax.set_xlim(-x_half, x_half)
        ax.set_xticks(list(range(int(-x_half), int(x_half) + step_cm, step_cm)))

        # y=0を必ず下端に表示（0スタート）
        max_y = max(max(ys_cm), 0.0)
        y_top = math.ceil((max_y + margin_cm) / step_cm) * step_cm
        ax.set_ylim(0, y_top)
        ax.set_yticks(list(range(0, int(y_top) + step_cm, step_cm)))

        # 0軸を強調（任意だけど見やすい）
        ax.axvline(0, linewidth=1.0)
        ax.axhline(0, linewidth=1.0)

        # 点＋ラベル（cm）
        for x_cm, y_cm in zip(xs_cm, ys_cm):
            ax.scatter(x_cm, y_cm, marker="+", s=120, color="red", linewidths=2)
            ax.text(x_cm + 1, y_cm + 1, f"({int(round(x_cm))},{int(round(y_cm))})",
                    color="red", fontsize=12, weight="bold")
    else:
        # 点がない時のデフォルト範囲（x=0中央, y=0下端）
        ax.set_xlim(-50, 50)
        ax.set_ylim(0, 100)
        ax.set_xticks(list(range(-50, 51, step_cm)))
        ax.set_yticks(list(range(0, 101, step_cm)))
        ax.axvline(0, linewidth=1.0)
        ax.axhline(0, linewidth=1.0)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path



def corrected_real_coordinate(real_pt):
    rx, ry = real_pt
    real_value_x = rx - 30 - 30
    real_value_y = -(ry - 100 - 100 - 50)
    return real_value_x, real_value_y


class ImageSubscriber(Node):
    def __init__(self):

        self.frame_count = 0
        self.processing = False  # ★追加

        self.detected_objs_row_img = []
        self.detected_objs_real_coodinates = []

        # ---射影変換前処理開始---

        # 基準とする写真上の座標（単位px）
        coordinate_array_45 = np.array([(195,266), (361,276), (374,402), (165,390)], dtype=np.float32)
        #"195,266,361,276,374,402,165,390" (640×480のとき)
        #(119,92), (219,93), (227,148), (112,149) (320×240のとき)
        # 基準とする実際の座標（単位cm）
        standard_array_45 = np.array([(0,0), (30,0), (30,30), (0,30)], dtype=np.float32)
        # offset = np.array([15, 100], dtype=np.float32) 
        offset = np.array([45, 150], dtype=np.float32) 
        # offset = np.array([60, 90], dtype=np.float32) 
        self.standard_array_45 = standard_array_45 + offset
        degree_of_camera_45 = 45

        self.projective_transfomation_matrix_45 = get_projective_matrix(coordinate_array_45, self.standard_array_45, degree_of_camera_45)
        
        # ---射影変換前処理終了---

        super().__init__("image_subscriber")
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, "camera/image_raw", self.cb, 10)

        # /detected_objects パブリッシャ
        self.detected_objects_pub = self.create_publisher(
            DetectedObjectArray,
            "detected_objects",
            10
        )

        # YOLOX
        exp = get_exp(None, "yolox-s")
        self.model = exp.get_model();  self.model.eval()
        ckpt = torch.load("/home/yasutaka/YOLOX/yolox_ckpts/yolox_s.pth", map_location="cpu", weights_only=False)
        self.model.load_state_dict(ckpt["model"], strict=False)
        self.preproc_size = exp.test_size
        self.model.float().eval()
        self.num_classes = exp.num_classes
        self.nmsthre = exp.nmsthre

        print("exp.num_classes =", exp.num_classes)   # ここが 1 なら要修正
        print(self.model.head.cls_preds[0].weight.shape)  # torch.Size([?, 64, 1, 1])

        # OpenCV ウィンドウ (GUI があれば作る / 無ければスキップ)
        self.have_gui = os.environ.get("QT_QPA_PLATFORM") not in ("offscreen", "minimal")
        if self.have_gui:
            cv2.startWindowThread()
            cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

    def cb(self, msg):
        # フレームカウンタを増やす
        self.frame_count += 1

        if self.processing:
            return

        # 2フレームに1回だけ YOLO を実行（≒ 5Hz）
        if self.frame_count % 5 != 0:
            return
        

        self.processing = True  # ★ここから重い処理開始

        try:

            img = self.bridge.imgmsg_to_cv2(msg, "bgr8")

            # ---------- 射影変換 ----------
            projec_transformed_img = projective_transformation(
                img, self.projective_transfomation_matrix_45, self.standard_array_45
            )

            # ---------- YOLO 推論 ----------
            ipt, r = preproc(img, self.preproc_size)
            ipt = torch.from_numpy(ipt).unsqueeze(0).float()

            with torch.no_grad():
                conf_thre = 0.25
                nms_thre  = 0.45
                out = postprocess(
                    self.model(ipt),
                    self.num_classes,
                    conf_thre,
                    nms_thre,
                    class_agnostic=True
                )

            # ---------- 検出結果準備 ----------
            self.detected_objs_row_img = []
            wanted_ids = {39}  # bottle のみ（必要なら変更）

            # YOLO から取れたクラスIDとスコアを Python の list で保持しておく
            class_ids = []
            scores    = []

            if out[0] is not None:
                bboxes = out[0][:, :4] / r
                cls    = out[0][:, 6]
                scr    = out[0][:, 4] * out[0][:, 5]

                # 必要なクラスだけ残す
                keep = [i for i, c in enumerate(cls) if int(c) in wanted_ids]
                bboxes = bboxes[keep]
                cls    = cls[keep]
                scr    = scr[keep]

                # list 化
                class_ids = [int(c) for c in cls]
                scores    = scr.tolist()

                # 可視化
                img = vis(img, bboxes, scr, cls, 0.1, COCO_CLASSES)

                # 中心点を push
                for i, (x0, y0, x1, y1) in enumerate(bboxes):
                    cx = int((x0 + x1) / 2)
                    cy = int((y0 + y1) / 2 + (y1 - y0) * 0.4)
                    self.detected_objs_row_img.append((cx, cy))

            # ---------- 射影変換によりロボット座標系へ ----------
            self.detected_objs_real_coodinates = []
            for src_pt in self.detected_objs_row_img:
                dst_pt = pixel_to_real_coordinate(
                    src_pt, self.projective_transfomation_matrix_45
                )
                self.detected_objs_real_coodinates.append(dst_pt)

            # ---------- /detected_objects Publish ----------
            msg_array = DetectedObjectArray()
            msg_array.header.stamp = self.get_clock().now().to_msg()
            msg_array.header.frame_id = "camera_link"  # 必要に応じて変更

            for i, (rx, ry) in enumerate(self.detected_objs_real_coodinates):
                obj = DetectedObject()

                # --- Identity ---
                obj.object_id = f"obj_{i}"
                if i < len(class_ids):
                    obj.class_name = COCO_CLASSES[class_ids[i]]
                else:
                    obj.class_name = "unknown"

                # --- Geometry ---
                real_x, real_y = corrected_real_coordinate((rx, ry))
                obj.x = float(real_x)
                obj.y = float(real_y)

                obj.z = 0.0   # 上からなので 0。後で高さ推定を追加する。

                # --- Size placeholder（後で精密化） ---
                obj.radius = 3.0      # 仮の値（cm想定）。あとでちゃんと計算して入れる。
                obj.width  = 0.0
                obj.height = 0.0
                obj.depth  = 0.0

                # --- Confidence / Tracking ---
                if i < len(scores):
                    obj.confidence = float(scores[i])
                else:
                    obj.confidence = 0.0
                obj.tracking_id = -1  # トラッカー未実装なので暫定で -1

                # --- Stack / Occlusion / Grasp（今はデフォルト） ---
                obj.stack_level       = 0
                obj.support_object_id = ""
                obj.occlusion_prob    = 0.0
                obj.grasp_score       = 0.0

                # --- タスク計画用 ---
                obj.is_target = False

                msg_array.objects.append(obj)

            # publish!
            self.detected_objects_pub.publish(msg_array)

        finally:
            # 例外が出ても必ずフラグを戻す
            self.processing = False
        # ---------- 解析画像の作成 ----------
        png_path = analyze_with_matplotlib(
            img,
            projec_transformed_img,
            detected_objs_real_coodinates=self.detected_objs_real_coodinates,
        )

        # ---------- OpenCV で表示 or 保存 ----------
        out_img = cv2.imread(str(png_path))
        if self.have_gui:
            cv2.imshow(WINDOW_NAME, out_img)
            cv2.waitKey(1)
        else:
            cv2.imwrite("/tmp/analysis_preview.png", out_img)


    def destroy_node(self):
        if self.have_gui:
            cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ImageSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node();  rclpy.shutdown()

if __name__ == "__main__":
    main()
