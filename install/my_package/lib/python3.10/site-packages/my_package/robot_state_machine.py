#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
robot_state_machine.py

生活支援ロボットの状態遷移を SMACH で管理するサンプル。
- トップレベル: IDLE → PERCEPTION → ASK_USER → PLAN_ORDER → EXECUTE_TASKS → FINISH
- EXECUTE_TASKS 内にサブステートマシン（MOVE_TO_OBJECT など）を持つ。

※ 下位の「台車」「アーム」「認識」処理はダミー実装にしてあるので、
   自分のノード／トピック／サービス呼び出しに置き換えて使ってください。
"""

import time
from dataclasses import dataclass, field
from typing import List, Optional

import rclpy
from rclpy.node import Node

import smach
import smach_ros


# =======================
#  データ構造
# =======================

@dataclass
class ObjectInfo:
    obj_id: str
    name: str
    x: float
    y: float
    z: float
    radius: float
    place: str = "table"  # "table", "temp", "user" など


@dataclass
class MoveTask:
    """1つの「物体をある場所へ動かす」タスク"""
    object_id: str
    dest_label: str   # "temp" or "user" など
    dest_x: float
    dest_y: float


@dataclass
class WorldModel:
    """認識結果・タスクなど共有情報をまとめるコンテキスト"""
    objects: List[ObjectInfo] = field(default_factory=list)
    target_id: Optional[str] = None
    tasks: List[MoveTask] = field(default_factory=list)

    # 一時置き場・ユーザー位置（ここでは固定値）
    temp_x: float = 0.3
    temp_y: float = -0.2
    user_x: float = 0.0
    user_y: float = -0.5

    margin: float = 0.02  # 遮蔽物判定の余裕 [m]


# =======================
#  ROS ノード（ダミー）
# =======================

class RobotNode(Node):
    """台車・アーム・認識などと通信するノード（ここではダミー実装）"""

    def __init__(self):
        super().__init__('robot_state_machine')
        self.get_logger().info("RobotNode 初期化")

        # TODO: ここに publisher/subscriber を生やす
        # 例:
        # self.pub_move_to = self.create_publisher(Float32MultiArray, 'mobile_move_to', 10)
        # self.pub_arm = self.create_publisher(Int32MultiArray, 'arm_move_request', 10)
        pass

    # ---- 以下、実際には自分のロボット処理に置き換える ----

    def perception(self, world: WorldModel) -> bool:
        """物体認識（ここではダミーで3つの缶を並べる）"""
        self.get_logger().info("[PERCEPTION] 物体認識を実行（ダミー）")
        world.objects = [
            ObjectInfo("can1", "can", 0.00, 0.20, 0.0, 0.03),
            ObjectInfo("can2", "can", 0.01, 0.30, 0.0, 0.03),
            ObjectInfo("can3", "can", 0.02, 0.40, 0.0, 0.03),
        ]
        time.sleep(1.0)
        return len(world.objects) > 0

    def ask_user_target(self, world: WorldModel) -> bool:
        """ユーザーに運搬対象を聞く（ここではCLIで入力）"""
        print("\n=== ASK_USER ===")
        print("検出物体一覧：")
        for o in world.objects:
            print(f"  id={o.obj_id}, name={o.name}, pos=({o.x:.2f}, {o.y:.2f})")
        target_id = input("どの id の物体を運搬しますか？ (例: can2, または 'cancel'): ")
        if target_id == "cancel":
            return False
        # 存在チェック
        for o in world.objects:
            if o.obj_id == target_id:
                world.target_id = target_id
                return True
        print("そんな id はありません…")
        return False

    def base_move_to_object(self, obj: ObjectInfo) -> bool:
        """台車を物体の手前まで動かす（ダミー）"""
        self.get_logger().info(f"[MOVE_TO_OBJECT] {obj.obj_id} へ接近")
        time.sleep(1.0)
        return True

    def base_align_and_approach(self, obj: ObjectInfo) -> bool:
        """向き調整＋接近（ダミー）"""
        self.get_logger().info(f"[ALIGN_AND_APPROACH] {obj.obj_id} に接近")
        time.sleep(1.0)
        return True

    def arm_grasp(self, obj: ObjectInfo) -> bool:
        """アームで把持（ダミー）"""
        self.get_logger().info(f"[GRASP_OBJECT] {obj.obj_id} を把持")
        time.sleep(1.0)
        return True

    def base_move_to_dest(self, task: MoveTask) -> bool:
        """運搬先へ移動（ダミー）"""
        self.get_logger().info(
            f"[MOVE_TO_DEST] {task.object_id} を {task.dest_label} "
            f"({task.dest_x:.2f}, {task.dest_y:.2f}) へ運搬"
        )
        time.sleep(1.0)
        return True

    def arm_place(self, task: MoveTask) -> bool:
        """物体を下ろす（ダミー）"""
        self.get_logger().info(f"[PLACE_OBJECT] {task.object_id} を下ろす")
        time.sleep(1.0)
        return True


# =======================
#  SMACH: トップレベル状態
# =======================

class IdleState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel):
        super().__init__(outcomes=['start', 'exit'])
        self.node = node
        self.world = world

    def execute(self, userdata):
        print("\n=== IDLE ===")
        cmd = input("Enter キーで開始 / 'q' で終了: ")
        if cmd.strip().lower() == 'q':
            return 'exit'
        # 前回結果をクリア
        self.world.objects.clear()
        self.world.tasks.clear()
        self.world.target_id = None
        return 'start'


class PerceptionState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel):
        super().__init__(outcomes=['ok', 'failed'])
        self.node = node
        self.world = world

    def execute(self, userdata):
        print("\n=== PERCEPTION ===")
        success = self.node.perception(self.world)
        if success:
            print(f"検出数: {len(self.world.objects)}")
            return 'ok'
        else:
            print("物体が検出できませんでした")
            return 'failed'


class AskUserState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel):
        super().__init__(outcomes=['ok', 'cancel', 'failed'])
        self.node = node
        self.world = world

    def execute(self, userdata):
        success = self.node.ask_user_target(self.world)
        if not success:
            if self.world.target_id is None:
                return 'cancel'
            else:
                return 'failed'
        return 'ok'


class PlanOrderState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel):
        super().__init__(outcomes=['ok', 'failed'])
        self.node = node
        self.world = world

    def execute(self, userdata):
        print("\n=== PLAN_ORDER ===")
        if self.world.target_id is None:
            print("ターゲットが未選択です")
            return 'failed'

        # ターゲット取得
        target = None
        for o in self.world.objects:
            if o.obj_id == self.world.target_id:
                target = o
                break

        if target is None:
            print("ターゲットが objects に見つかりません")
            return 'failed'

        occluders: List[ObjectInfo] = []

        # 遮蔽物判定 (y が小さい & x が重なる)
        for o in self.world.objects:
            if o.obj_id == target.obj_id:
                continue
            if o.y < target.y:
                if abs(o.x - target.x) < (o.radius + target.radius + self.world.margin):
                    occluders.append(o)

        # 手前から順にソート
        occluders.sort(key=lambda obj: obj.y)

        print("遮蔽物として判定された物体:")
        for o in occluders:
            print(f"  {o.obj_id} at ({o.x:.2f}, {o.y:.2f})")

        # タスク列を生成
        self.world.tasks.clear()

        # 1) 遮蔽物を一時置き場へ
        for o in occluders:
            task = MoveTask(
                object_id=o.obj_id,
                dest_label='temp',
                dest_x=self.world.temp_x,
                dest_y=self.world.temp_y,
            )
            self.world.tasks.append(task)

        # 2) ターゲットをユーザーへ
        self.world.tasks.append(
            MoveTask(
                object_id=target.obj_id,
                dest_label='user',
                dest_x=self.world.user_x,
                dest_y=self.world.user_y,
            )
        )

        print("生成されたタスク列:")
        for t in self.world.tasks:
            print(f"  Move {t.object_id} → {t.dest_label} ({t.dest_x:.2f}, {t.dest_y:.2f})")

        if not self.world.tasks:
            print("タスクが生成されませんでした")
            return 'failed'

        return 'ok'


class FinishState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel):
        super().__init__(outcomes=['done'])
        self.node = node
        self.world = world

    def execute(self, userdata):
        print("\n=== FINISH ===")
        print("すべての運搬タスクが完了しました。")
        # 必要ならログ保存など
        return 'done'


class ErrorState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel):
        super().__init__(outcomes=['reset'])
        self.node = node
        self.world = world

    def execute(self, userdata):
        print("\n=== ERROR ===")
        print("エラーが発生しました。ログを確認してください。")
        # 必要なら安全姿勢に戻すなど
        return 'reset'


# =======================
#  SMACH: タスク実行サブSM
# =======================

class ExecuteTasksStateMachine(smach.StateMachine):
    """tasks[] を順番に実行するサブステートマシン"""

    def __init__(self, node: RobotNode, world: WorldModel):
        super().__init__(outcomes=['all_done', 'failed'])
        self.node = node
        self.world = world
        self.current_task_index = 0

        with self:
            smach.StateMachine.add(
                'SELECT_TASK',
                SelectTaskState(node, world, self),
                transitions={
                    'have_task': 'MOVE_TO_OBJECT',
                    'no_task': 'all_done',
                    'failed': 'failed',
                },
            )
            smach.StateMachine.add(
                'MOVE_TO_OBJECT',
                MoveToObjectState(node, world, self),
                transitions={'ok': 'ALIGN_AND_APPROACH', 'failed': 'failed'},
            )
            smach.StateMachine.add(
                'ALIGN_AND_APPROACH',
                AlignAndApproachState(node, world, self),
                transitions={'ok': 'GRASP_OBJECT', 'failed': 'failed'},
            )
            smach.StateMachine.add(
                'GRASP_OBJECT',
                GraspObjectState(node, world, self),
                transitions={'ok': 'MOVE_TO_DEST', 'failed': 'failed'},
            )
            smach.StateMachine.add(
                'MOVE_TO_DEST',
                MoveToDestState(node, world, self),
                transitions={'ok': 'PLACE_OBJECT', 'failed': 'failed'},
            )
            smach.StateMachine.add(
                'PLACE_OBJECT',
                PlaceObjectState(node, world, self),
                transitions={'ok': 'SELECT_TASK', 'failed': 'failed'},
            )

    def get_current_task(self) -> Optional[MoveTask]:
        if 0 <= self.current_task_index < len(self.world.tasks):
            return self.world.tasks[self.current_task_index]
        return None

    def goto_next_task(self):
        self.current_task_index += 1


class SelectTaskState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel,
                 parent_sm: ExecuteTasksStateMachine):
        super().__init__(outcomes=['have_task', 'no_task', 'failed'])
        self.node = node
        self.world = world
        self.parent_sm = parent_sm

    def execute(self, userdata):
        print("\n=== EXECUTE_TASKS::SELECT_TASK ===")
        task = self.parent_sm.get_current_task()
        if task is None:
            print("実行すべきタスクはありません")
            return 'no_task'
        print(f"次のタスク: Move {task.object_id} → {task.dest_label}")
        return 'have_task'


class MoveToObjectState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel,
                 parent_sm: ExecuteTasksStateMachine):
        super().__init__(outcomes=['ok', 'failed'])
        self.node = node
        self.world = world
        self.parent_sm = parent_sm

    def execute(self, userdata):
        task = self.parent_sm.get_current_task()
        if task is None:
            return 'failed'

        # object を objects から探す
        obj = next((o for o in self.world.objects if o.obj_id == task.object_id), None)
        if obj is None:
            print(f"オブジェクト {task.object_id} が見つかりません")
            return 'failed'

        success = self.node.base_move_to_object(obj)
        return 'ok' if success else 'failed'


class AlignAndApproachState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel,
                 parent_sm: ExecuteTasksStateMachine):
        super().__init__(outcomes=['ok', 'failed'])
        self.node = node
        self.world = world
        self.parent_sm = parent_sm

    def execute(self, userdata):
        task = self.parent_sm.get_current_task()
        if task is None:
            return 'failed'

        obj = next((o for o in self.world.objects if o.obj_id == task.object_id), None)
        if obj is None:
            print(f"オブジェクト {task.object_id} が見つかりません")
            return 'failed'

        success = self.node.base_align_and_approach(obj)
        return 'ok' if success else 'failed'


class GraspObjectState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel,
                 parent_sm: ExecuteTasksStateMachine):
        super().__init__(outcomes=['ok', 'failed'])
        self.node = node
        self.world = world
        self.parent_sm = parent_sm

    def execute(self, userdata):
        task = self.parent_sm.get_current_task()
        if task is None:
            return 'failed'

        obj = next((o for o in self.world.objects if o.obj_id == task.object_id), None)
        if obj is None:
            print(f"オブジェクト {task.object_id} が見つかりません")
            return 'failed'

        success = self.node.arm_grasp(obj)
        return 'ok' if success else 'failed'


class MoveToDestState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel,
                 parent_sm: ExecuteTasksStateMachine):
        super().__init__(outcomes=['ok', 'failed'])
        self.node = node
        self.world = world
        self.parent_sm = parent_sm

    def execute(self, userdata):
        task = self.parent_sm.get_current_task()
        if task is None:
            return 'failed'

        success = self.node.base_move_to_dest(task)
        return 'ok' if success else 'failed'


class PlaceObjectState(smach.State):
    def __init__(self, node: RobotNode, world: WorldModel,
                 parent_sm: ExecuteTasksStateMachine):
        super().__init__(outcomes=['ok', 'failed'])
        self.node = node
        self.world = world
        self.parent_sm = parent_sm

    def execute(self, userdata):
        task = self.parent_sm.get_current_task()
        if task is None:
            return 'failed'

        success = self.node.arm_place(task)
        if success:
            # タスク完了 → 次へ
            self.parent_sm.goto_next_task()
            return 'ok'
        else:
            return 'failed'


# =======================
#  main
# =======================

def main():
    rclpy.init()
    node = RobotNode()
    world = WorldModel()

    # トップレベル SM
    sm_top = smach.StateMachine(outcomes=['EXIT'])

    with sm_top:
        smach.StateMachine.add(
            'IDLE',
            IdleState(node, world),
            transitions={'start': 'PERCEPTION', 'exit': 'EXIT'},
        )
        smach.StateMachine.add(
            'PERCEPTION',
            PerceptionState(node, world),
            transitions={'ok': 'ASK_USER', 'failed': 'ERROR'},
        )
        smach.StateMachine.add(
            'ASK_USER',
            AskUserState(node, world),
            transitions={
                'ok': 'PLAN_ORDER',
                'cancel': 'IDLE',
                'failed': 'ERROR',
            },
        )
        smach.StateMachine.add(
            'PLAN_ORDER',
            PlanOrderState(node, world),
            transitions={'ok': 'EXECUTE_TASKS', 'failed': 'ERROR'},
        )

        # サブステートマシンとして EXECUTE_TASKS を追加
        sm_exec = ExecuteTasksStateMachine(node, world)
        smach.StateMachine.add(
            'EXECUTE_TASKS',
            sm_exec,
            transitions={'all_done': 'FINISH', 'failed': 'ERROR'},
        )

        smach.StateMachine.add(
            'FINISH',
            FinishState(node, world),
            transitions={'done': 'IDLE'},
        )
        smach.StateMachine.add(
            'ERROR',
            ErrorState(node, world),
            transitions={'reset': 'IDLE'},
        )

    # rqt_smach で見たいとき用
    sis = smach_ros.IntrospectionServer('smach_server', sm_top, '/SM_ROOT')
    sis.start()

    outcome = sm_top.execute()
    print(f"FSM 終了: {outcome}")

    sis.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
