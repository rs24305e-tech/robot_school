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

def classify_rgb_major_color(img_bgr, bbox, pad_ratio=0.15):
    """
    bbox内の主要色を red/green/blue に分類して返す
    戻り: (name, cv2_bgr_tuple, mpl_color_char)
    """
    x0, y0, x1, y1 = [int(v) for v in bbox]
    h, w = img_bgr.shape[:2]
    x0 = max(0, min(w - 1, x0)); x1 = max(0, min(w, x1))
    y0 = max(0, min(h - 1, y0)); y1 = max(0, min(h, y1))
    if x1 <= x0 or y1 <= y0:
        return ("blue", (255, 0, 0), "b")  # fallback

    # 枠線や背景混入を減らすため bboxを少し内側に
    dx = int((x1 - x0) * pad_ratio)
    dy = int((y1 - y0) * pad_ratio)
    xi0 = max(0, x0 + dx); xi1 = min(w, x1 - dx)
    yi0 = max(0, y0 + dy); yi1 = min(h, y1 - dy)
    if xi1 <= xi0 or yi1 <= yi0:
        xi0, yi0, xi1, yi1 = x0, y0, x1, y1

    roi = img_bgr[yi0:yi1, xi0:xi1]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

    # 彩度が低い(灰色床など)は除外
    S = hsv[:, :, 1]
    V = hsv[:, :, 2]
    mask = (S > 60) & (V > 50)

    if mask.sum() < 50:
        # fallback: 平均BGRの最大成分
        b, g, r = roi.reshape(-1, 3).mean(axis=0)
        if r >= g and r >= b:
            return ("red", (0, 0, 255), "r")
        elif g >= r and g >= b:
            return ("green", (0, 255, 0), "g")
        else:
            return ("blue", (255, 0, 0), "b")

    H = hsv[:, :, 0][mask]  # OpenCV Hue: 0..179
    h_med = float(np.median(H))

    # Hueで分類（ざっくりで十分安定）
    # red: 0付近 or 179付近
    if (h_med <= 10) or (h_med >= 170):
        return ("red", (0, 0, 255), "r")
    # green
    if 35 <= h_med <= 85:
        return ("green", (0, 255, 0), "g")
    # blue
    if 90 <= h_med <= 140:
        return ("blue", (255, 0, 0), "b")

    # どれでもない場合は近いものへ（fallback）
    if h_med < 35:
        return ("red", (0, 0, 255), "r")
    if h_med < 90:
        return ("green", (0, 255, 0), "g")
    return ("blue", (255, 0, 0), "b")


def analyze_with_matplotlib(row_img_bgr, transformed_img_rgb, out_path: Path = TMP_PNG,
                            detected_objs_real_coodinates: list = []):
    """左: raw画像 / 右: 白地グラフにロボット座標点＋(X,Y)[cm]＋10cmグリッド。x=0中央, y=0下端を必ず表示"""
    row_rgb = cv2.cvtColor(row_img_bgr, cv2.COLOR_BGR2RGB)

    fig, axs = plt.subplots(1, 2, figsize=(10, 5))

    # 左
    axs[0].imshow(row_rgb)
    axs[0].axis("off")
    axs[0].set_title("row image")

    # 右（白地）
    ax = axs[1]
    ax.set_title("robot XY (projected bottle bottoms)")
    ax.set_facecolor("white")
    ax.set_xlabel("X [cm]")
    ax.set_ylabel("Y [cm]")
    ax.grid(True, linewidth=0.6)
    ax.set_aspect("equal", adjustable="box")

    step_cm = 10  # ★ 10cm刻み
    margin_cm = 10

    xs_cm, ys_cm, cs = [], [], []

    # detected_objs_real_coodinates: [(rx, ry, 'r'/'g'/'b'), ...] を想定
    for item in detected_objs_real_coodinates:
        if len(item) == 3:
            rx, ry, c = item
        else:
            rx, ry = item
            c = "r"

        # corrected_real_coordinate と同じ（cm）
        x_cm = rx - 30 - 30
        y_cm = -(ry - 100 - 100 - 50)

        xs_cm.append(float(x_cm))
        ys_cm.append(float(y_cm))
        color_to_mpl = {"red":"r", "green":"g", "blue":"b"}
        cs.append(color_to_mpl.get(c, "k"))


    import math
    if len(xs_cm) > 0:
        # x=0 を中央
        max_abs_x = max(max(abs(x) for x in xs_cm), 0.0)
        x_half = math.ceil((max_abs_x + margin_cm) / step_cm) * step_cm
        ax.set_xlim(-x_half, x_half)
        ax.set_xticks(list(range(int(-x_half), int(x_half) + step_cm, step_cm)))

        # y=0 を下端に必ず表示
        max_y = max(max(ys_cm), 0.0)
        y_top = math.ceil((max_y + margin_cm) / step_cm) * step_cm
        ax.set_ylim(0, y_top)
        ax.set_yticks(list(range(0, int(y_top) + step_cm, step_cm)))

        ax.axvline(0, linewidth=1.0)
        ax.axhline(0, linewidth=1.0)

        for x_cm, y_cm, c in zip(xs_cm, ys_cm, cs):
            ax.scatter(x_cm, y_cm, marker="+", s=120, color=c, linewidths=2)
            ax.text(x_cm + 1, y_cm + 1, f"({int(round(x_cm))},{int(round(y_cm))})",
                    color=c, fontsize=12, weight="bold")
    else:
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

            # ---------- 射影変換（右グラフは白地なので img は使わないが、他用途で残してOK） ----------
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
            wanted_ids = {39}  # bottle
            class_ids = []
            scores = []

            self.detected_objs_row_img = []         # (cx, cy, mpl_c)
            self.detected_objs_real_coodinates = [] # (rx, ry, mpl_c)

            bboxes = np.zeros((0, 4), dtype=np.float32)
            cls = np.zeros((0,), dtype=np.float32)
            scr = np.zeros((0,), dtype=np.float32)

            if out[0] is not None:
                bboxes = (out[0][:, :4] / r).cpu().numpy()
                cls    = out[0][:, 6].cpu().numpy()
                scr    = (out[0][:, 4] * out[0][:, 5]).cpu().numpy()

                keep = [i for i, c in enumerate(cls) if int(c) in wanted_ids]
                bboxes = bboxes[keep]
                cls    = cls[keep]
                scr    = scr[keep]

                class_ids = [int(c) for c in cls]
                scores    = scr.tolist()

                # ---- 自前描画（主要色でbbox色を決定）----
                for i, (x0, y0, x1, y1) in enumerate(bboxes):
                    color_name, box_bgr, mpl_c = classify_rgb_major_color(img, (x0, y0, x1, y1))

                    cv2.rectangle(img, (int(x0), int(y0)), (int(x1), int(y1)), box_bgr, 2)

                    score = float(scr[i]) if i < len(scr) else 0.0
                    label = f"bottle:{score*100:.1f}% {color_name}"
                    cv2.putText(img, label, (int(x0), max(0, int(y0) - 5)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_bgr, 2, cv2.LINE_AA)

                    # ★ 推定底（bbox下辺中央）
                    cx = int((x0 + x1) / 2)
                    cy = int(y1)
                    self.detected_objs_row_img.append((cx, cy, color_name))

            # ---------- 射影変換：底点のみをロボット座標へ（色も持ち回す） ----------
            for (cx, cy, color_name) in self.detected_objs_row_img:
                rx, ry = pixel_to_real_coordinate((cx, cy), self.projective_transfomation_matrix_45)
                self.detected_objs_real_coodinates.append((rx, ry, color_name))

            # ---------- /detected_objects Publish ----------
            msg_array = DetectedObjectArray()
            msg_array.header.stamp = self.get_clock().now().to_msg()
            msg_array.header.frame_id = "camera_link"

            for i, (rx, ry, color_name) in enumerate(self.detected_objs_real_coodinates):
                obj = DetectedObject()
                obj.object_id = f"obj_{i}"
                obj.class_name = COCO_CLASSES[class_ids[i]] if i < len(class_ids) else "unknown"

                # corrected_real_coordinate は (rx, ry) だけ渡す
                real_x, real_y = corrected_real_coordinate((rx, ry))  # cm
                obj.x = float(real_x)
                obj.y = float(real_y)
                obj.z = 0.0

                obj.radius = 3.0
                obj.width = 0.0
                obj.height = 0.0
                obj.depth = 0.0

                obj.confidence = float(scores[i]) if i < len(scores) else 0.0
                obj.tracking_id = -1

                obj.stack_level = 0

                # ★ここに色文字列を入れる（運搬計画側が参照する）
                obj.support_object_id = color_name   # "red"/"green"/"blue"

                obj.occlusion_prob = 0.0
                obj.grasp_score = 0.0
                obj.is_target = False

                msg_array.objects.append(obj)

            self.detected_objects_pub.publish(msg_array)


            # ---------- 解析画像の作成＆表示（★ try の中に置く） ----------
            png_path = analyze_with_matplotlib(
                img,
                projec_transformed_img,
                detected_objs_real_coodinates=self.detected_objs_real_coodinates,
            )

            out_img = cv2.imread(str(png_path))
            if self.have_gui:
                cv2.imshow(WINDOW_NAME, out_img)
                cv2.waitKey(1)
            else:
                cv2.imwrite("/tmp/analysis_preview.png", out_img)

        finally:
            self.processing = False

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
