import rclpy  # ROS2ライブラリ
from rclpy.node import Node  # ノードクラス
from sensor_msgs.msg import Image  # ROSの画像メッセージ型
import cv2  # OpenCVライブラリ
from cv_bridge import CvBridge  # CvBridgeライブラリを用いてROS画像メッセージをOpenCV画像に変換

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

    def listener_callback(self, msg):
        # ROS ImageメッセージをOpenCVの画像に変換
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 受信した画像データをウィンドウで表示
        cv2.imshow("Received Image", cv_image)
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