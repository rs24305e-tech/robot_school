#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
from typing import List, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


TOPIC_MOVE_TO = 'mobile_move_to'     # data: [speed, x[m], y[m]]
TOPIC_ROTATE  = 'mobile_rotate'      # data: [speed, theta[deg]]

MENU_TOP = ['認識', '移動', '把持']   # 仕様：まずこの3つを提示。今回は「移動」を実装。


def parse_floats(user_input: str) -> Optional[List[float]]:
    """数値列を '0.1, 0.2 0.3' などから抽出。'exit' は None を返し上位で初期へ。"""
    s = user_input.strip()
    if s.lower() == 'exit':
        return None
    # カンマ/スペース両対応
    for sep in [',', ' ']:
        s = s.replace(sep, ' ')
    try:
        vals = [float(tok) for tok in s.split() if tok != '']
        return vals
    except ValueError:
        return []  # 解析失敗は空リスト（再入力を促す）


class CommandManual(Node):
    def __init__(self):
        super().__init__('command_manual')
        self.pub_move_to = self.create_publisher(Float32MultiArray, TOPIC_MOVE_TO, 10)
        self.pub_rotate  = self.create_publisher(Float32MultiArray, TOPIC_ROTATE, 10)
        self.get_logger().info('command_manual 起動。対話を開始します。')
        self.get_logger().info('いつでも "exit" と入力すると最初の状態に戻ります。Ctrl+C で終了。')



    # -------- 対話 -----------
    def run_cli(self):
        while rclpy.ok():
            choice = self.ask_top_menu()
            if choice is None:   # Ctrl+D 等
                break

            if choice == '移動':
                self.handle_move_menu()
            elif choice == '認識':
                print('（認識：今回はダミー。今後の拡張用です。exit で戻る）')
                input('Enter を押してメニューに戻る > ')
            elif choice == '把持':
                print('（把持：今回はダミー。今後の拡張用です。exit で戻る）')
                input('Enter を押してメニューに戻る > ')

    def ask_top_menu(self) -> Optional[str]:
        print('\n=== モード選択 ===')
        for i, item in enumerate(MENU_TOP, start=1):
            print(f'{i}) {item}')
        print('exit) 最初に戻る/そのまま')

        while True:
            ans = input('選択してください（1-3 / exit）> ').strip()
            if ans.lower() == 'exit':
                return 'exit'  # すぐに再提示
            if ans in {'1', '2', '3'}:
                chosen = MENU_TOP[int(ans) - 1]
                if chosen == 'exit':
                    return None
                return chosen
            print('無効な入力です。')

    def handle_move_menu(self):
        # サブメニュー：move_to / rotate
        while True:
            print('\n=== 移動の処理選択 ===')
            print('1) move_to   （data: [速度, x[m], y[m]]）')
            print('2) rotate    （data: [速度, θ[deg]]）')
            print('exit) メインメニューに戻る')
            sel = input('選択してください（1/2/exit）> ').strip().lower()

            if sel == 'exit':
                return
            elif sel == '1':
                self.handle_move_to()
            elif sel == '2':
                self.handle_rotate()
            else:
                print('無効な入力です。')

    def handle_move_to(self):
        print('\nmove_to を選択しました。例: 0.06, 0.0, 0.3  （速度, x[m], y[m]）')
        while True:
            vals = parse_floats(input('data を入力してください > '))
            if vals is None:
                return  # exit
            if len(vals) != 3:
                print('3つの数値が必要です。（速度, x, y）')
                continue
            if not self.validate_speed(vals[0]):
                print('速度が無効です（0より大きい数値を推奨）。')
                continue

            # 送信前の確認
            print('\n以下の指令を送ります。問題ありませんか？')
            print(f'topic: {TOPIC_MOVE_TO}')
            print(f'data : {vals}')
            ok = input('送信する場合は y、やり直す場合は n（y/n）> ').strip().lower()
            if ok == 'y':
                self.publish_array(self.pub_move_to, vals)
                print('送信しました。')
                return
            elif ok == 'n':
                print('もう一度入力します。')
                continue
            else:
                print('無効な入力です。もう一度。')

    def handle_rotate(self):
        print('\nrotate を選択しました。例: 0.06, 90  （速度, θ[deg]）')
        while True:
            vals = parse_floats(input('data を入力してください > '))
            if vals is None:
                return  # exit
            if len(vals) != 2:
                print('2つの数値が必要です。（速度, θ[deg]）')
                continue
            if not self.validate_speed(vals[0]):
                print('速度が無効です（0より大きい数値を推奨）。')
                continue

            # 送信前の確認
            print('\n以下の指令を送ります。問題ありませんか？')
            print(f'topic: {TOPIC_ROTATE}')
            print(f'data : {vals}')
            ok = input('送信する場合は y、やり直す場合は n（y/n）> ').strip().lower()
            if ok == 'y':
                self.publish_array(self.pub_rotate, vals)
                print('送信しました。')
                return
            elif ok == 'n':
                print('もう一度入力します。')
                continue
            else:
                print('無効な入力です。もう一度。')

    # --------- 共通ユーティリティ ----------
    def publish_array(self, pub, values: List[float]):
        msg = Float32MultiArray()
        msg.data = values
        pub.publish(msg)

    @staticmethod
    def validate_speed(v: float) -> bool:
        try:
            return float(v) > 0.0
        except Exception:
            return False


def main():
    rclpy.init()
    node = CommandManual()
    try:
        node.run_cli()
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        node.get_logger().info('終了処理中...')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
