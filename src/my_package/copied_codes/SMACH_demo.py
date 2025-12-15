#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import smach
import smach_ros

# --- 各状態の定義 ---
class StateA(smach.State):
    def __init__(self):
        super(StateA, self).__init__(outcomes=['A','B','C','exit'])

    def execute(self, userdata):
        print('\n現在の状態: A')
        while True:
            choice = input('次の状態を入力 (A, B, C) または exit: ')
            choice = choice.strip()
            if choice in ['A','B','C','exit']:
                return choice
            print('無効な入力です。')

class StateB(smach.State):
    def __init__(self):
        super(StateB, self).__init__(outcomes=['A','B','C','exit'])

    def execute(self, userdata):
        print('\n現在の状態: B')
        while True:
            choice = input('次の状態を入力 (A, B, C) または exit: ')
            choice = choice.strip()
            if choice in ['A','B','C','exit']:
                return choice
            print('無効な入力です。')

class StateC(smach.State):
    def __init__(self):
        super(StateC, self).__init__(outcomes=['A','B','C','exit'])

    def execute(self, userdata):
        print('\n現在の状態: C')
        while True:
            choice = input('次の状態を入力 (A, B, C) または exit: ')
            choice = choice.strip()
            if choice in ['A','B','C','exit']:
                return choice
            print('無効な入力です。')

# --- メインの StateMachine 定義 ---
def main():
    # ROS 2 の初期化
    rclpy.init()
    node = Node('smach_demo')

    # 最上位 FSM
    sm = smach.StateMachine(outcomes=['exit'])
    with sm:
        smach.StateMachine.add('A', StateA(),
                               transitions={'A':'A','B':'B','C':'C','exit':'exit'})
        smach.StateMachine.add('B', StateB(),
                               transitions={'A':'A','B':'B','C':'C','exit':'exit'})
        smach.StateMachine.add('C', StateC(),
                               transitions={'A':'A','B':'B','C':'C','exit':'exit'})

    # 可視化サーバー（任意）
    sis = smach_ros.IntrospectionServer('smach_server', sm, '/SM_ROOT')
    sis.start()

    # FSM 実行
    outcome = sm.execute()
    print(f"FSM 終了: {outcome}")

    sis.stop()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()