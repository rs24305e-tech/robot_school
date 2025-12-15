import rclpy  # ROS2ライブラリ
from rclpy.node import Node  # ノードクラス
from sensor_msgs.msg import Image  # ROSの画像メッセージ型
import cv2  # OpenCVライブラリ
from cv_bridge import CvBridge  # CvBridgeライブラリを用いてROS画像メッセージをOpenCV画像に変換
import numpy as np
import torch
from yolox.data.data_augment import preproc
from yolox.data.datasets import COCO_CLASSES
from yolox.exp import get_exp
from yolox.utils import postprocess, vis

class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')  # サブスクライバーノードの名前を設定

        # 画像メッセージを購読
        self.subscription = self.create_subscription(
            Image,
            'camera/image_raw',  # 購読するトピック名
            self.listener_callback,
            10)  # キューのサイズを設定
        self.subscription  # 未使用の警告を防ぐ

        # CvBridgeインスタンスの作成
        self.bridge = CvBridge()

        # YOLOXモデルの準備
        self.exp = get_exp(None, "yolox-nano")

        print({self.exp.data_dir}) # expはどこからとってきてるの？

        self.model = self.exp.get_model()
        self.model.eval()
        ckpt = torch.load("/home/yasutaka/YOLOX/best_ckpt.pth", map_location="cpu", weights_only=False)
        self.model.load_state_dict(ckpt["model"])
        
    def listener_callback(self, msg):
        # ROS ImageメッセージをOpenCVの画像に変換
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 画像前処理
        # img, r = preproc(cv_image, (416, 416))
        img, r = preproc(cv_image, (640, 640))
        img = torch.from_numpy(img).unsqueeze(0)
        img = img.float()

        # モデル推論
        with torch.no_grad():
            outputs = self.model(img)
            outputs = postprocess(outputs,
                                  self.exp.num_classes,
                                  0.8,
                                  self.exp.nmsthre,
                                  class_agnostic=True)


        # 検出結果の描画
        if outputs[0] is not None:
            bboxes = outputs[0][:, 0:4] / r
            cls = outputs[0][:, 6]
            scores = outputs[0][:, 4] * outputs[0][:, 5]
            cv_image = vis(cv_image, bboxes, scores, cls, 0.1, COCO_CLASSES)

            for i, bbox in enumerate(bboxes):
                x0, y0, x1, y1 = bbox
                bbox_id_text = f"ID: {i}"
                # IDをバウンディングボックスの左上に表示する
                cv2.putText(cv_image, bbox_id_text, (int(x0), int(y0) - 5), cv2.FONT_HERSHEY_SIMPLEX,0.5, (0, 255, 0), 2)

                # 中央に赤い点を描画
                center_x = int((x0 + x1) / 2)
                center_y = int((y0 + y1) / 2)
                bbox_height = y1 - y0
                offset = int(bbox_height * 0.4)  # バウンディングボックスの高さの40%をオフセットに
                cv2.circle(cv_image, (center_x, center_y + offset), 5, (0, 0, 255), -1)

        # 結果をウィンドウで表示
        cv2.imshow("YOLOX Detected Image", cv_image)
        cv2.waitKey(1)  # キー入力を1msだけ待ち、ウィンドウを更新

def main(args=None):
    rclpy.init(args=args)  # ROS2初期化
    image_subscriber = ImageSubscriber()  # サブスクライバーのインスタンス化

    try:
        rclpy.spin(image_subscriber)  # ノードをスピン（実行）
    except KeyboardInterrupt:
        pass

    # ウィンドウを破棄
    cv2.destroyAllWindows()
    # ノードの解放
    image_subscriber.destroy_node()
    # ROS2シャットダウン
    rclpy.shutdown()

if __name__ == '__main__':
    main()  # メイン関数の実行