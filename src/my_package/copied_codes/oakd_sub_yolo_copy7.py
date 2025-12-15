"""
  • スペースキーを押した瞬間だけ射影変換
  • 俯瞰画像は 640×480 以内にフィット（PNG も同サイズ）
  • 元画像は 2016×1512、pts1 はその解像度で取得済み
"""

import cv2, rclpy, torch, numpy as np, matplotlib
matplotlib.use("Agg")
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from pathlib import Path
from datetime import datetime
from yolox.data.data_augment import preproc
from yolox.data.datasets import COCO_CLASSES
from yolox.exp import get_exp
from yolox.utils import postprocess, vis
import matplotlib.pyplot as plt

# ---------- 保存先 ----------
OUT_DIR = Path.home() / "topview_imgs"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# ---------- 4 点 (2016×1512 基準) ----------
BASE_W, BASE_H = 320, 240            # ← 正しい元解像度
PTS1_BASE = np.array([                 # 左上→右上→右下→左下
    (119,92), (219,93), (227,148), (112,149)
], dtype=np.float32)

PTS2_CM = np.array([                   # 実 cm
    (17, 11), (47, 11), (47, 32), (17, 32)
], dtype=np.float32)
CM_W, CM_H = PTS2_CM[:, 0].ptp(), PTS2_CM[:, 1].ptp()   # 30×21 cm

# ---------- 俯瞰画像の最大サイズ ----------
MAX_W, MAX_H = 640, 480
 
# 横・縦のどちらでもはみ出さないようにスケールを決定
scale_w = MAX_W / CM_W
scale_h = MAX_H / CM_H
SCALE   = min(scale_w, scale_h)        # ← ここがポイント

PTS2_PX = (PTS2_CM - PTS2_CM.min(0)) * SCALE
OUT_SZ  = (int(round(CM_W * SCALE)),
           int(round(CM_H * SCALE)))   # (W, H) = 640×448 など
print("OUT_SZ =", OUT_SZ)

# ---------- Figure 作成 ----------
def make_top_view(src_bgr: np.ndarray, M: np.ndarray) -> Path:
    top = cv2.warpPerspective(src_bgr, M, OUT_SZ,
                              borderValue=(255, 255, 255))

    fig, (ax_img, ax_tbl) = plt.subplots(1, 2, figsize=(10, 5))
    ax_img.imshow(cv2.cvtColor(top, cv2.COLOR_BGR2RGB))
    ax_img.axis("off"); ax_img.set_title("Top-view")

    tbl = np.round(M, 4).astype(str)
    ax_tbl.table(cellText=tbl, loc="center", cellLoc="center")
    ax_tbl.axis("off"); ax_tbl.set_title("Homography M")

    fig.tight_layout()
    fname = OUT_DIR / f"top_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
    fig.savefig(fname); plt.close(fig)
    return fname

# ---------- ROS2 Subscriber ----------
class ImageSubscriber(Node):
    WIN_STREAM = "YOLOX Stream"
    WIN_TOP    = "Top-view (Space)"

    def __init__(self):
        super().__init__("image_subscriber")
        self.bridge = CvBridge()
        self.create_subscription(Image, "camera/image_raw", self.cb, 10)

        # YOLOX ---------------------------------------------------
        exp        = get_exp(None, "yolox-nano")
        self.model = exp.get_model(); self.model.eval()
        ckpt = torch.load("/home/yasutaka/YOLOX/best_ckpt.pth",
                          map_location="cpu", weights_only=False)
        self.model.load_state_dict(ckpt["model"])
        self.pre_sz  = (640, 640)
        self.num_cls = exp.num_classes
        self.nms_th  = exp.nmsthre
        # ---------------------------------------------------------

        self.M = None            # 射影変換行列

        cv2.namedWindow(self.WIN_STREAM, cv2.WINDOW_NORMAL)
        cv2.namedWindow(self.WIN_TOP,    cv2.WINDOW_NORMAL)

    @torch.no_grad()
    def cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        h,  w = frame.shape[:2]

        # --- 射影行列を 1 回だけ計算 ---
        if self.M is None:
            sx, sy = w / BASE_W, h / BASE_H
            pts1 = (PTS1_BASE * (sx, sy)).astype(np.float32)
            self.M = cv2.getPerspectiveTransform(
                pts1, PTS2_PX.astype(np.float32))
            print("Homography M\n", self.M)

        # --- YOLOX 可視化（任意で削除可）---
        inp, r = preproc(frame, self.pre_sz)
        out = postprocess(self.model(torch.from_numpy(inp)
                       .unsqueeze(0).float()),
                       self.num_cls, 0.8, self.nms_th, True)
        if out[0] is not None:
            b = out[0][:, :4] / r
            c = out[0][:, 6]; s = out[0][:, 4] * out[0][:, 5]
            frame = vis(frame, b, s, c, 0.1, COCO_CLASSES)
        # ---------------------------------

        cv2.imshow(self.WIN_STREAM, frame)
        if (cv2.waitKey(1) & 0xFF) == 32:          # Space
            png = make_top_view(frame, self.M)
            cv2.imshow(self.WIN_TOP, cv2.imread(str(png)))
            cv2.waitKey(1)

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()

# ---------- main ----------
def main(args=None):
    rclpy.init(args=args)
    node = ImageSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
