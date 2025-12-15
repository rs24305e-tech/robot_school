import rclpy  # ROS2ライブラリ
from rclpy.node import Node  # ノードクラス
from sensor_msgs.msg import Image  # ROSの画像メッセージ型
import depthai as dai  # DepthAIライブラリ
import numpy as np  # Numpyライブラリ

# SIGINT を送るため
import threading, os, signal

class OakDCameraNode(Node):
    def __init__(self):
        super().__init__('image_topic_test')

        # DepthAIパイプラインの作成
        pipeline = dai.Pipeline()
        cam_rgb = pipeline.createColorCamera()
        cam_rgb.setPreviewSize(320, 240)
        cam_rgb.setInterleaved(False)
        cam_rgb.setBoardSocket(dai.CameraBoardSocket.RGB)
        cam_rgb.setFps(30)

        xout_rgb = pipeline.createXLinkOut()
        xout_rgb.setStreamName("rgb")
        cam_rgb.preview.link(xout_rgb.input)

        self.device = dai.Device(pipeline)
        self.image_pub = self.create_publisher(Image, 'camera/image_raw', 3)
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

    def timer_callback(self):
        q = self.device.getOutputQueue(name="rgb", maxSize=4, blocking=False)
        in_rgb = q.get() if q is not None else None
        if in_rgb is None:
            return
        frame = in_rgb.getCvFrame()
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = frame.shape[0]
        msg.width = frame.shape[1]
        msg.encoding = 'bgr8'
        msg.is_bigendian = False
        msg.step = frame.shape[1] * 3
        msg.data = frame.tobytes()
        self.image_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)

    # 15秒後に自分のプロセスへ SIGINT を送信
    def send_sigint():
        os.kill(os.getpid(), signal.SIGINT)

    t = threading.Timer(15.0, send_sigint)
    t.daemon = True
    t.start()

    oakd_camera_node = OakDCameraNode()
    try:
        rclpy.spin(oakd_camera_node)
    except KeyboardInterrupt:
        print('自動で KeyboardInterrupt が発生しました。')
    finally:
        # ノードの破棄とシャットダウン
        oakd_camera_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
