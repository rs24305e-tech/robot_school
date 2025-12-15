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



TMP_PNG = Path("/tmp/analysis.png")
WINDOW_NAME = "Analysis"

def analyze_with_matplotlib(row_img_bgr, transformed_img_rgb, out_path: Path = TMP_PNG, detected_objs_real_coodinates: list = []):
    """推論画像画像＋射影変換後画像を 1 枚の Figure に保存"""
    row_rgb = cv2.cvtColor(row_img_bgr, cv2.COLOR_BGR2RGB)
    # Matplotlib 風の xlim, ylim をクロップで再現
    # xlim=(0,80) → x=0～80 切り出し
    # ylim=(70,0) → y=0～70 切り出し（上原点なので順序はそのまま）
    # x1, x2 = 0, 210
    x1, x2 = 0, 1200
    # y1, y2 = 0, 105
    y1, y2 = 60, 200
    img_cropped = transformed_img_rgb[y1:y2, x1:x2]

    # 10倍（scale=10）の大きさにリサイズ
    scale=10
    height, width = img_cropped.shape[:2]
    new_size = (width * scale, height * scale)
    transformed_img_resized = cv2.resize(img_cropped, new_size, interpolation=cv2.INTER_CUBIC)

    fig, axs = plt.subplots(1, 2, figsize=(10, 5))
    axs[0].imshow(row_rgb);  
    axs[0].axis("off");  axs[0].set_title("row image")

    axs[1].imshow(transformed_img_resized)
    axs[1].set_title("projective transformated image");  axs[1].axis("off")

    # ④ Matplotlib でマーカー＋テキスト
    for real_pt in detected_objs_real_coodinates:
        # (real_pt はオリジナル座標)
        # → クロップオフセットと scale を反映
        px = (real_pt[0] - x1) * scale
        py = (real_pt[1] - y1) * scale

        real_value_x = real_pt[0] -30 -30
        # real_value_y = abs(real_pt[1])
        real_value_y = -(real_pt[1] -100 -100 -50)
        # 赤い十字マーカー
        axs[1].scatter(px, py, marker="+", s=100, color="red", linewidths=2)
        # その隣に座標ラベル
        axs[1].text(
            px + 5, py - 5,
            f"({real_value_x},{real_value_y})",
            color="red", fontsize=12, weight="bold"
        )

    fig.tight_layout();  fig.savefig(out_path);  plt.close(fig)
    return out_path

class ImageSubscriber(Node):
    def __init__(self):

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
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        # ---------- 射影変換 ----------
        projec_transformed_img = projective_transformation(img, self.projective_transfomation_matrix_45, self.standard_array_45)

        # ---------- 推論 ----------
        ipt, r = preproc(img, self.preproc_size)
        ipt = torch.from_numpy(ipt).unsqueeze(0).float()
        with torch.no_grad():
            conf_thre = 0.25          # まずは 0.25 程度で確認
            nms_thre  = 0.45          # デフォルト
            out = postprocess(self.model(ipt),
                            self.num_classes, conf_thre, nms_thre, class_agnostic=True)

        # ---------- 描画 ----------
        self.detected_objs_row_img = []

        wanted_ids = {39}   # sports ball 32 と bottle 39 だけ

        if out[0] is not None:
            bboxes = out[0][:, :4] / r
            cls    = out[0][:, 6]
            scr    = out[0][:, 4] * out[0][:, 5]
            # ---- ★ ここでフィルタリング ★ ----
            keep = [i for i, c in enumerate(cls) if int(c) in wanted_ids]
            # print("found classes:", [int(c) for c in cls.tolist()])   # 例: [0, 32, 39]
            # print("kept indices:", keep)
            bboxes = bboxes[keep]
            cls    = cls[keep]
            scr    = scr[keep]

            img    = vis(img, bboxes, scr, cls, 0.1, COCO_CLASSES)
            for i, (x0, y0, x1, y1) in enumerate(bboxes):
                cv2.putText(img, f"ID:{i}", (int(x0), int(y0)-5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)
                cx, cy = int((x0+x1)/2), int((y0+y1)/2 + (y1-y0)*0.4)
                cv2.circle(img, (cx, cy), 4, (0,0,255), -1)
                # (cx, cy)のリストを作成
                self.detected_objs_row_img.append((cx, cy))


        self.detected_objs_real_coodinates = []
        # 鳥瞰画像におけるペットボトル座標に変換
        for src_pt in self.detected_objs_row_img:
            dst_pt = pixel_to_real_coordinate(src_pt, self.projective_transfomation_matrix_45)
            # (rx, ry)のリストを作成
            self.detected_objs_real_coodinates.append(dst_pt)

            # print(f'{src_pt} ===> {dst_pt}')

        # ---------- matplotlib → PNG ----------
        png_path = analyze_with_matplotlib(img, projec_transformed_img, detected_objs_real_coodinates = self.detected_objs_real_coodinates)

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
