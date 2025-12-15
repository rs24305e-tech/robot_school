#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray


class ArmMoveTestPublisher(Node):
    """
    /arm_move_request にテスト用のメッセージを投げるだけのノード。

    メッセージ形式:
        Int32MultiArray
        data = [x_mm, y_mm, z_mm, action]

        x_mm, y_mm, z_mm : 目標位置 [mm]
        action           : 0 = catch（把持）, 1 = release（開放）
    """

    def __init__(self):
        super().__init__("arm_move_test_pub")

        self.pub = self.create_publisher(
            Int32MultiArray,
            "arm_move_request",
            10
        )

        self.get_logger().info(
            "arm_move_test_pub 起動しました。"
            " 形式: x y z action (mm, 0=catch, 1=release)"
        )
        self.get_logger().info(
            '例: "100 0 120 0" → (100,0,120)[mm] で catch\n'
            '    "100 0 120 1" → (100,0,120)[mm] で release'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ArmMoveTestPublisher()

    try:
        while rclpy.ok():
            try:
                line = input(
                    "\n入力してください: x y z action "
                    "(mm, 0=catch,1=release, q=終了) > "
                ).strip()
            except EOFError:
                break

            if line.lower() in ("q", "quit", "exit"):
                print("終了します。")
                break

            if not line:
                continue

            parts = line.replace(",", " ").split()
            if len(parts) != 4:
                print("値は 4つ 必要です: x y z action")
                continue

            try:
                x = int(parts[0])
                y = int(parts[1])
                z = int(parts[2])
                action = int(parts[3])
            except ValueError:
                print("整数で入力してください（例: 100 0 120 0）")
                continue

            if action not in (0, 1):
                print("action は 0(catch) または 1(release) だけ有効です。")
                continue

            msg = Int32MultiArray()
            msg.data = [x, y, z, action]

            node.pub.publish(msg)
            node.get_logger().info(
                f"Publish: [x={x}, y={y}, z={z}, action={action}]"
            )

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
