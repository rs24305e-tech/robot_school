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

from projective_transformation import get_projective_matrix, projective_transformation, show_image

TMP_PNG = Path("/tmp/analysis.png")
WINDOW_NAME = "Analysis"

def analyze_with_matplotlib(img_bgr, out_path: Path = TMP_PNG):
    """画像＋グレーヒストグラムを 1 枚の Figure に保存"""
    rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)

    fig, axs = plt.subplots(1, 2, figsize=(10, 5))
    axs[0].imshow(rgb);  axs[0].axis("off");  axs[0].set_title("Detection")
    axs[1].hist(gray.ravel(), bins=256, range=(0, 256))
    axs[1].set_title("Gray Histogram");  axs[1].set_xlabel("I");  axs[1].set_ylabel("#pix")
    fig.tight_layout();  fig.savefig(out_path);  plt.close(fig)
    return out_path

class ImageSubscriber(Node):
    def __init__(self):

        # ---射影変換前処理開始---

        # 基準とする写真上の座標（単位px）
        coordinate_array_45 = np.array([(119,92), (219,93), (227,148), (112,149)], dtype=np.float32)
        # 基準とする実際の座標（単位cm）
        standard_array_45 = np.array([(17,11), (47,11), (47,32), (17,32)], dtype=np.float32)
        offset = np.array([30, 45], dtype=np.float32) 
        standard_array_45 = standard_array_45 + offset
        degree_of_camera_45 = 45

        projective_transfomation_matrix_45 = get_projective_matrix(coordinate_array_45, standard_array_45, degree_of_camera_45)
        
        # ---射影変換前処理終了---

        super().__init__("image_subscriber")
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, "camera/image_raw", self.cb, 10)

        # YOLOX
        exp = get_exp(None, "yolox-nano")
        self.model = exp.get_model();  self.model.eval()
        ckpt = torch.load("/home/yasutaka/YOLOX/best_ckpt.pth", map_location="cpu", weights_only=False)
        self.model.load_state_dict(ckpt["model"])
        self.preproc_size = (640, 640)
        self.num_classes = exp.num_classes
        self.nmsthre = exp.nmsthre



        # OpenCV ウィンドウ (GUI があれば作る / 無ければスキップ)
        self.have_gui = os.environ.get("QT_QPA_PLATFORM") not in ("offscreen", "minimal")
        if self.have_gui:
            cv2.startWindowThread()
            cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

    def cb(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        # ---------- 推論 ----------
        ipt, r = preproc(img, self.preproc_size)
        ipt = torch.from_numpy(ipt).unsqueeze(0).float()
        with torch.no_grad():
            out = postprocess(self.model(ipt),
                              self.num_classes, 0.8, self.nmsthre, True)

        # ---------- 描画 ----------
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

        # ---------- matplotlib → PNG ----------
        png_path = analyze_with_matplotlib(img)

        # ---------- OpenCV で“出力” ----------
        out_img = cv2.imread(str(png_path))
        if self.have_gui:
            cv2.imshow(WINDOW_NAME, out_img)
            cv2.waitKey(1)
        else:
            # GUI 無しならファイルに書き出すだけ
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
