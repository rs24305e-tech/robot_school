#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import math, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

from my_package_interfaces.srv import DxlSetAngle


# --- XL430 (Protocol 2.0) Control Table ---
ADDR_OPERATING_MODE        = 11   # 1B (3: position)
ADDR_TORQUE_ENABLE         = 64   # 1B
ADDR_STATUS_RETURN_LEVEL   = 68   # 1B (2: read&write)
ADDR_GOAL_POSITION         = 116  # 4B
ADDR_PRESENT_POSITION      = 132  # 4B
# 参考（ハードウェアプロファイルを使うときに使用）
ADDR_PROFILE_ACCEL         = 108  # 4B (unit≈21.46 deg/s^2 per LSB)
ADDR_PROFILE_VEL           = 112  # 4B (unit≈1.374 deg/s per LSB)

CNT_PER_REV = 4096
DEG_PER_CNT = 360.0 / CNT_PER_REV
CNT_PER_DEG = CNT_PER_REV / 360.0

def clamp(v, lo, hi): return max(lo, min(hi, v))

def wrap_deg_0_360(d):
    # 角度を[0,360)に正規化
    return (d % 360.0 + 360.0) % 360.0

def shortest_diff_deg(target, current):
    # [-180, +180) の最短差分
    diff = (target - current + 540.0) % 360.0 - 180.0
    return diff

class DxlOneNode(Node):
    def __init__(self):
        super().__init__('dxl_one')

        # ---- Parameters ----
        self.declare_parameter('port', '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTA2W8BP-if00-port0')
        self.declare_parameter('baud', 57600)
        self.declare_parameter('id', 1)
        self.declare_parameter('joint_name', 'joint1')
        self.declare_parameter('publish_rate', 50.0)   # Hz
        self.declare_parameter('ctrl_rate_hz', 100.0)  # Hz（ソフトモーション更新周期）
        self.declare_parameter('max_vel_deg_s', 120.0) # 最大速度 [deg/s]
        self.declare_parameter('max_acc_deg_s2', 480.0)# 最大加速度 [deg/s^2]
        self.declare_parameter('use_hw_profile', False)# TrueでDynamixel内蔵プロファイルを使用

        p = self.get_parameter
        self.port_name  = p('port').get_parameter_value().string_value
        self.baud       = p('baud').get_parameter_value().integer_value
        self.dxl_id     = p('id').get_parameter_value().integer_value
        self.joint_name = p('joint_name').get_parameter_value().string_value
        self.pub_rate   = float(p('publish_rate').get_parameter_value().double_value or 50.0)
        self.ctrl_rate  = float(p('ctrl_rate_hz').get_parameter_value().double_value or 100.0)
        self.v_max      = float(p('max_vel_deg_s').get_parameter_value().double_value or 120.0)
        self.a_max      = float(p('max_acc_deg_s2').get_parameter_value().double_value or 480.0)
        self.use_hw_profile = bool(p('use_hw_profile').get_parameter_value().bool_value)

        # ---- Dynamixel init ----
        self.port = PortHandler(self.port_name)
        self.packet = PacketHandler(2.0)

        if not self.port.openPort():
            raise RuntimeError(f'openPort({self.port_name}) failed')
        if not self.port.setBaudRate(self.baud):
            raise RuntimeError(f'setBaudRate({self.baud}) failed')

        self._write1(ADDR_STATUS_RETURN_LEVEL, 2)    # 念のため応答ON
        self._write1(ADDR_OPERATING_MODE, 3)         # 位置制御
        self._write1(ADDR_TORQUE_ENABLE, 1)          # トルクON

        # 内蔵プロファイルを使う場合はここで設定（任意）
        if self.use_hw_profile:
            # XL430の単位換算（近似）：Vel[deg/s]/1.374 -> LSB,  Acc[deg/s^2]/21.46 -> LSB
            vel_lsb = int(clamp(round(self.v_max / 1.374), 0, 2**32-1))
            acc_lsb = int(clamp(round(self.a_max / 21.4577), 0, 2**32-1))
            self._write4(ADDR_PROFILE_VEL,  vel_lsb)
            self._write4(ADDR_PROFILE_ACCEL, acc_lsb)
            self.get_logger().info(f'Use HW profile: vel_lsb={vel_lsb}, acc_lsb={acc_lsb}')

        # ---- ROS IO ----
        self.sub_cmd = self.create_subscription(Float64, '/dxl/command', self.on_command, 10)
        self.pub_js  = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_deg = self.create_publisher(Float64, '/dxl/position_deg', 10)

        # サービスサーバ: 目標角度を受け取ってモーション開始
        self.srv_set_angle = self.create_service(
            DxlSetAngle,
            '/dxl/set_angle',
            self.on_set_angle
        )


        # ---- State & Control ----
        self.last_read_deg = 0.0
        self.target_deg = None
        self.motion_active = False
        self.curr_vel_deg_s = 0.0
        self.eps_deg = 0.3  # 収束判定閾値

        self.state_timer = self.create_timer(1.0 / self.pub_rate, self.publish_state)
        self.ctrl_timer  = self.create_timer(1.0 / self.ctrl_rate, self.update_motion)

        self.get_logger().info(
            f'Connected {self.port_name} baud={self.baud} id={self.dxl_id} '
            f'v_max={self.v_max}deg/s a_max={self.a_max}deg/s^2 ctrl={self.ctrl_rate}Hz '
            f'profile={"HW" if self.use_hw_profile else "SW"}'
        )

    # ---- low-level helpers ----
    def _ok(self, rc, err): return (rc == COMM_SUCCESS) and (err == 0)

    def _write1(self, addr, val):
        rc, err = self.packet.write1ByteTxRx(self.port, self.dxl_id, addr, int(val) & 0xFF)
        if not self._ok(rc, err):
            self.get_logger().warn(f'write1 addr={addr} rc={rc} err={err}')

    def _write4(self, addr, val):
        rc, err = self.packet.write4ByteTxRx(self.port, self.dxl_id, addr, int(val) & 0xFFFFFFFF)
        if not self._ok(rc, err):
            self.get_logger().warn(f'write4 addr={addr} rc={rc} err={err}')

    def _read4(self, addr):
        val, rc, err = self.packet.read4ByteTxRx(self.port, self.dxl_id, addr)
        if not self._ok(rc, err):
            self.get_logger().warn(f'read4 addr={addr} rc={rc} err={err}')
            return None
        return val

    # ---- ROS Callbacks ----
    def on_command(self, msg: Float64):
        # 入力は度[deg]
        cmd_deg = float(msg.data)
        cmd_deg = wrap_deg_0_360(cmd_deg)

        if self.use_hw_profile:
            # ハードウェアプロファイル使用時は目標だけ一発書き込み
            cnt = int(clamp(round(cmd_deg * CNT_PER_DEG), 0, CNT_PER_REV - 1))
            self._write4(ADDR_GOAL_POSITION, cnt)
            self.get_logger().info(f'Cmd(HW prof) -> {cmd_deg:.2f} deg (cnt={cnt})')
            return

        # ソフトモーション：目標設定、制御タイマで台形/三角プロファイル実行
        self.target_deg = cmd_deg
        self.motion_active = True
        # 現在速度はそのまま（連続コマンドでも滑らかにつながる）
        self.get_logger().info(f'Cmd(SW prof) target={self.target_deg:.2f} deg')

    def on_set_angle(self, request: DxlSetAngle.Request, response: DxlSetAngle.Response):
        """
        /dxl/set_angle サービス用コールバック.
        Request: angle_deg [deg]
        Response: success, message
        """
        try:
            cmd_deg = wrap_deg_0_360(float(request.angle_deg))

            if self.use_hw_profile:
                # 内蔵プロファイル使用時: そのままゴール位置を書き込み
                cnt = int(clamp(round(cmd_deg * CNT_PER_DEG), 0, CNT_PER_REV - 1))
                self._write4(ADDR_GOAL_POSITION, cnt)
                self.get_logger().info(f'[SRV HW] angle={cmd_deg:.2f} deg (cnt={cnt})')
            else:
                # ソフトモーション使用時: on_command() と同じように目標だけセット
                self.target_deg = cmd_deg
                self.motion_active = True
                self.get_logger().info(f'[SRV SW] target={self.target_deg:.2f} deg')

            response.success = True
            response.message = f'Accepted angle_deg={cmd_deg:.2f}'
        except Exception as e:
            self.get_logger().error(f'[SRV] error: {e}')
            response.success = False
            response.message = f'Error: {e}'

        return response


    def publish_state(self):
        cnt = self._read4(ADDR_PRESENT_POSITION)
        if cnt is None:
            return
        self.last_read_deg = wrap_deg_0_360(cnt * DEG_PER_CNT)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.joint_name]
        js.position = [math.radians(self.last_read_deg)]  # ROSはrad
        self.pub_js.publish(js)

        msg_deg = Float64()
        msg_deg.data = float(self.last_read_deg)
        self.pub_deg.publish(msg_deg)

    def update_motion(self):
        if not self.motion_active or self.target_deg is None:
            return

        dt = 1.0 / self.ctrl_rate
        cur = self.last_read_deg
        diff = shortest_diff_deg(self.target_deg, cur)     # [-180,180)
        dist = abs(diff)
        sgn  = 1.0 if diff >= 0.0 else -1.0

        # 目標に十分近ければ停止
        if dist <= self.eps_deg and abs(self.curr_vel_deg_s) < 1.0:
            # 最終位置をスナップして完了
            final_cnt = int(clamp(round(self.target_deg * CNT_PER_DEG), 0, CNT_PER_REV - 1))
            self._write4(ADDR_GOAL_POSITION, final_cnt)
            self.curr_vel_deg_s = 0.0
            self.motion_active = False
            return

        # 台形/三角プロファイルの速度計画
        v = abs(self.curr_vel_deg_s)
        a = self.a_max
        v_max = self.v_max

        # 残距離でこの先減速が必要か判定（停止距離）
        stop_dist = v * v / (2.0 * a)  # v^2 = 2 a s
        if stop_dist >= dist:
            # 減速フェーズ：速度を落とす
            v = max(0.0, v - a * dt)
        else:
            # 加速フェーズ：v_maxまで上げる
            v = min(v_max, v + a * dt)

        self.curr_vel_deg_s = v * sgn

        # 位置更新（指令）——短いステップで追従
        step = self.curr_vel_deg_s * dt
        new_deg = wrap_deg_0_360(cur + step)
        cnt = int(clamp(round(new_deg * CNT_PER_DEG), 0, CNT_PER_REV - 1))
        self._write4(ADDR_GOAL_POSITION, cnt)

    def destroy_node(self):
        try:
            self._write1(ADDR_TORQUE_ENABLE, 0)
        except Exception:
            pass
        self.port.closePort()
        super().destroy_node()

def main():
    rclpy.init()
    node = None
    try:
        node = DxlOneNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
