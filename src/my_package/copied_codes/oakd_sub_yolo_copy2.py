import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import torch
from yolox.data.data_augment import ValTransform
from yolox.utils import postprocess
from yolox.exp import get_exp
from yolox.utils.visualize import vis

class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.subscription = self.create_subscription(
            Image,
            'camera/image_raw',
            self.listener_callback,
            10)
        self.bridge = CvBridge()

        # YOLOXの設定
        self.exp = get_exp(exp_name="yolox-nano")  # YOLOX-Nanoの設定を取得
        self.model = self.exp.get_model()
        self.model.cuda()
        self.model.eval()

        # 重みのロード（事前にダウンロードした.pthファイルパスを指定）
        ckpt_path = "src/my_package/my_package/best_ckpt.pth"  # ダウンロードしたモデルのパス
        ckpt = torch.load(ckpt_path, map_location="cuda:0", weights_only=False)
        # ckpt = torch.load(ckpt_path, map_location="cuda:0")
        self.model.load_state_dict(ckpt["model"])

        self.preproc = ValTransform()

    def listener_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 画像の前処理
        img, ratio = self.preproc(cv_image, None, self.exp.test_size)

        # YOLOXで予測
        with torch.no_grad():
            img = torch.from_numpy(img).unsqueeze(0).cuda()
            outputs = self.model(img)
            outputs = postprocess(
                outputs, self.exp.num_classes, conf_thre=0.3, nms_thre=0.45
            )

        # 出力を可視化
        if outputs[0] is not None:
            output = outputs[0].cpu().numpy()
            bboxes = output[:, 0:4]
            scores = output[:, 4] * output[:, 5]
            cls_ids = output[:, 6]
            vis_res = vis(cv_image, bboxes, scores, cls_ids, conf=0.3)
            cv2.imshow("YOLOX-Nano Detection", vis_res)
        else:
            cv2.imshow("YOLOX-Nano Detection", cv_image)

        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()

    try:
        rclpy.spin(image_subscriber)
    except KeyboardInterrupt:
        pass

    cv2.destroyAllWindows()
    image_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()