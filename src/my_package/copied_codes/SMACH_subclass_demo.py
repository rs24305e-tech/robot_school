#!/usr/bin/env python3
"""ros2_smach_demo.py (階層 FSM 版)

トップレベルに A / B / C の 3 状態。
A はさらにサブステートマシンを持ち、A-1 / A-2 / A-3 の 3 状態を遷移できる。
ユーザーはターミナル入力で遷移先を指定し、現在の状態が常に表示される。

実行方法:
    chmod +x ros2_smach_demo.py
    ros2 run <your_package> ros2_smach_demo.py

GUI で確認:
    rqt_smach → /SM_ROOT を展開すると階層 FSM が可視化できる。
"""

import rclpy
from rclpy.node import Node
import smach
import smach_ros
from typing import List

# --------------------------------------------------
# 共通のステート基底クラス
# --------------------------------------------------
class BaseState(smach.State):
    """ユーザー入力を待ち、次アウトカムを返す汎用ステート。"""

    def __init__(self, name: str, outcomes: List[str]):
        super().__init__(outcomes=outcomes)
        self._name = name
        self._outcomes = outcomes

    def execute(self, userdata):
        print(f"\n現在の状態: {self._name}")
        prompt = f"次の状態を入力 {self._outcomes}: "
        while True:
            choice = input(prompt).strip()
            if choice in self._outcomes:
                return choice
            print('無効な入力です。')


# --------------------------------------------------
# A のサブステート (A-1 / A-2 / A-3)
# --------------------------------------------------
A_SUB_OUTCOMES = ['A-1', 'A-2', 'A-3', 'B', 'C', 'exit']

class StateA1(BaseState):
    def __init__(self):
        super().__init__('A-1', A_SUB_OUTCOMES)

class StateA2(BaseState):
    def __init__(self):
        super().__init__('A-2', A_SUB_OUTCOMES)

class StateA3(BaseState):
    def __init__(self):
        super().__init__('A-3', A_SUB_OUTCOMES)


def create_sub_a_sm() -> smach.StateMachine:
    """A の内部を表すサブステートマシンを生成。"""
    sub_sm = smach.StateMachine(outcomes=['B', 'C', 'exit'])
    with sub_sm:
        # サブ FSM での遷移定義
        for state_name, state_cls in [
            ('A-1', StateA1),
            ('A-2', StateA2),
            ('A-3', StateA3),
        ]:
            smach.StateMachine.add(
                state_name,
                state_cls(),
                transitions={
                    'A-1': 'A-1',
                    'A-2': 'A-2',
                    'A-3': 'A-3',
                    'B':   'B',   # サブ FSM を抜けてトップレベルへ
                    'C':   'C',
                    'exit': 'exit',
                },
            )
    return sub_sm


# --------------------------------------------------
# トップレベル B / C ステート
# --------------------------------------------------
TOP_OUTCOMES = ['A', 'B', 'C', 'exit']

class StateB(BaseState):
    def __init__(self):
        super().__init__('B', TOP_OUTCOMES)

class StateC(BaseState):
    def __init__(self):
        super().__init__('C', TOP_OUTCOMES)


# --------------------------------------------------
# メインの StateMachine 定義
# --------------------------------------------------

def main() -> None:
    """トップレベル FSM を構築して実行。"""

    # ROS 2 初期化
    rclpy.init()
    node = Node('smach_demo_hierarchical')

    # トップレベル FSM
    sm_top = smach.StateMachine(outcomes=['exit'])
    with sm_top:
        # A はサブ FSM
        smach.StateMachine.add('A', create_sub_a_sm(),
                               transitions={'B': 'B', 'C': 'C', 'exit': 'exit'})

        # B・C は単純ステート
        smach.StateMachine.add('B', StateB(),
                               transitions={'A': 'A', 'B': 'B', 'C': 'C', 'exit': 'exit'})
        smach.StateMachine.add('C', StateC(),
                               transitions={'A': 'A', 'B': 'B', 'C': 'C', 'exit': 'exit'})

    # 可視化サーバ
    sis = smach_ros.IntrospectionServer('smach_server', sm_top, '/SM_ROOT')
    sis.start()

    # 実行
    outcome = sm_top.execute()
    print(f"FSM 終了: {outcome}")

    # クリーンアップ
    sis.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
