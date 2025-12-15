"""
ROS2 画像購読 → YOLOX で検出 → **射影変換で俯瞰ビュー化** →
変換後画像と 3 × 3 Homography 行列を 1 枚の Figure にまとめて PNG 保存 →
OpenCV で表示（GUI が無い環境では PNG だけ残す）

* ヒストグラム表示は完全に削除
* 参考: https://qiita.com/ydclab_0003/items/1fc3d1468a39623bae60
----------------------------------------------------------------
必要パッケージ: rclpy, sensor_msgs, opencv-python, cv_bridge,
torch, matplotlib, yolox
"""

# ---------- 環境変数で headless GUI を強制（要 GUI の際は削除） ----------
import os
# os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")  # Qt を headless
import matplotlib
matplotlib.use("Agg")                                  # mpl も headless
# --------------------------------------------------------------------------

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
import torch
from pathlib import Path
from yolox.data.data_augment import preproc
from yolox.data.datasets import COCO_CLASSES
from yolox.exp import get_exp
from yolox.utils import postprocess, vis
import matplotlib.pyplot as plt


# -------- 射影変換の基準点 -------------------------------------
# 写真上の 4 点 (px)
pts1 = np.array([(831, 536),
                 (1333, 518),
                 (1384, 803),
                 (800, 818)], dtype=np.float32)

# 実世界座標 4 点 (cm)
pts2_cm = np.array([(17, 11),
                    (47, 11),
                    (47, 32),
                    (17, 32)], dtype=np.float32)
# 1 cm あたり何 px に写すか（拡大倍率）
CM_TO_PX = 10  # 必要に応じて変更
# 実座標 → 出力画像上の px 座標
pts2 = (pts2_cm - pts2_cm.min(axis=0)) * CM_TO_PX
# 出力画像サイズ
out_w = int((pts2_cm[:, 0].max() - pts2_cm[:, 0].min()) * CM_TO_PX)
out_h = int((pts2_cm[:, 1].max() - pts2_cm[:, 1].min()) * CM_TO_PX)
OUTPUT_SIZE = (out_w, out_h)
# --------------------------------------------------------------


def perspective_analyze(img_bgr,
                        tmp_png: Path = Path("/tmp/analysis.png")) -> Path:
    """
    射影変換して俯瞰ビュー画像を生成し、変換行列 M と並べて Figure に保存。
    """
    # ---- ホモグラフィ行列を計算 ----
    M = cv2.getPerspectiveTransform(pts1, pts2)  # 3×3 行列

    # ---- 射影変換 ----
    top_view = cv2.warpPerspective(img_bgr, M, OUTPUT_SIZE)

    # ---- Figure 作成 ----
    fig, (ax_img, ax_tbl) = plt.subplots(1, 2, figsize=(12, 6))

    # 俯瞰画像を左側に
    ax_img.imshow(cv2.cvtColor(top_view, cv2.COLOR_BGR2RGB))
    ax_img.set_title("Top-view (Perspective-warped)")
    ax_img.axis("off")

    # 変換行列を右側にテーブル表示
    tbl_vals = np.round(M, 4).astype(str)
    table = ax_tbl.table(
        cellText=tbl_vals,
        colLabels=["m00", "m01", "m02"],
        rowLabels=["m10", "m11", "m12",],
        loc="center",
        cellLoc="center",
    )
    table.scale(1.2, 2.0)
    ax_tbl.axis("off")
    ax_tbl.set_title("Homography Matrix M")

    fig.tight_layout()
    fig.savefig(tmp_png)
    plt.close(fig)
    return tmp_png


class ImageSubscriber(Node):
    WINDOW = "Perspective Analysis"

    def __init__(self):
        super().__init__("image_subscriber")
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, "camera/image_raw",
                                            self.cb, 10)

        # ---- YOLOX ----
        exp = get_exp(None, "yolox-nano")
        self.model = exp.get_model()
        self.model.eval()
        ckpt = torch.load("/home/yasutaka/YOLOX/best_ckpt.pth",
                          map_location="cpu",
                          weights_only=False)          # ←★ 2.6 対応
        self.model.load_state_dict(ckpt["model"])
        self.pre_size = (640, 640)
        self.num_cls = exp.num_classes
        self.nms_th = exp.nmsthre

        # ---- OpenCV ウィンドウ（GUI があれば表示）----
        self.have_gui = os.environ.get("QT_QPA_PLATFORM") not in ("offscreen",
                                                                  "minimal")
        if self.have_gui:
            cv2.startWindowThread()
            cv2.namedWindow(self.WINDOW, cv2.WINDOW_NORMAL)

    # ------------------------------------------------------------------
    def cb(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        # ---- YOLOX 推論・描画（前回コードと同じ）----
        ipt, r = preproc(img, self.pre_size)
        ipt = torch.from_numpy(ipt).unsqueeze(0).float()
        with torch.no_grad():
            out = postprocess(self.model(ipt),
                              self.num_cls, 0.8, self.nms_th, True)

        if out[0] is not None:
            bboxes = out[0][:, :4] / r
            cls    = out[0][:, 6]
            scr    = out[0][:, 4] * out[0][:, 5]
            img    = vis(img, bboxes, scr, cls, 0.1, COCO_CLASSES)
            for i, (x0, y0, x1, y1) in enumerate(bboxes):
                cv2.putText(img, f"ID:{i}", (int(x0), int(y0)-5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)
                cx, cy = int((x0+x1)/2), int((y0+y1)/2 + (y1-y0)*0.4)
                cv2.circle(img, (cx, cy), 4, (0,0,255), -1)

        # ---- 射影変換＆Figure 保存 ----
        png_path = perspective_analyze(img)

        # ---- OpenCV 出力 ----
        out_img = cv2.imread(str(png_path))
        if self.have_gui:
            cv2.imshow(self.WINDOW, out_img)
            cv2.waitKey(1)
        else:
            cv2.imwrite("/tmp/analysis_preview.png", out_img)

    # ------------------------------------------------------------------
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
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
