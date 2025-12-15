#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

from my_package_interfaces.srv import DxlSetAngle


class CameraPoseManual(Node):
    """
    端末からカメラの高さ[mm]と角度[deg]を入力して、
    - 高さ: /camera_height (Float32)
    - 角度: /dxl/set_angle (DxlSetAngle)
    を叩くだけの、シンプルなノード。
    """

    def __init__(self):
        super().__init__('camera_pose_manual')

        # 高さ用 publisher
        self.pub_height = self.create_publisher(
            Float32, 'camera_height', 10
        )

        # 角度用サービスクライアント
        self.cli_angle = self.create_client(DxlSetAngle, '/dxl/set_angle')
        self.get_logger().info('待機: /dxl/set_angle サービス...')
        while not self.cli_angle.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('/dxl/set_angle がまだ利用不可です...')

        self.get_logger().info('ready: camera_pose_manual')

    def set_height(self, height_mm: float):
        msg = Float32()
        msg.data = float(height_mm)
        self.pub_height.publish(msg)
        self.get_logger().info(f'高さコマンド送信: {height_mm:.1f} mm')

    def set_angle(self, angle_deg: float):
        req = DxlSetAngle.Request()
        req.angle_deg = float(angle_deg)

        future = self.cli_angle.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is None:
            self.get_logger().error('角度サービス呼び出し失敗')
            return

        res = future.result()
        if res.success:
            self.get_logger().info(f'角度コマンド成功: {angle_deg:.1f} deg | {res.message}')
        else:
            self.get_logger().warn(f'角度コマンド失敗: {angle_deg:.1f} deg | {res.message}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraPoseManual()

    try:
        while rclpy.ok():
            try:
                txt_h = input('\n高さ[mm] を入力してください (例: 330, 終了は q): ')
            except (EOFError, KeyboardInterrupt):
                break
            if txt_h.strip().lower() == 'q':
                break

            try:
                height_mm = float(txt_h)
            except ValueError:
                print('高さが数値として解釈できませんでした。')
                continue

            txt_a = input('角度[deg] を入力してください (例: 0, 終了は q): ')
            if txt_a.strip().lower() == 'q':
                break
            try:
                angle_deg = float(txt_a)
            except ValueError:
                print('角度が数値として解釈できませんでした。')
                continue

            node.set_height(height_mm)
            time.sleep(0.5)  # 少し待ってから角度
            node.set_angle(angle_deg)

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
