# -*- coding: utf-8 -*-

from math import atan, asin, sqrt, atan2, acos, sin, cos, radians, degrees
import numpy as np
import serial
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

# def move_to_position_cart(x, y, z):

#     _l0 = 71.5
#     _l1 = 125
#     _l2 = 125
#     _l3 = 60 + 132

#     r_compensation = 1.02  # add 2 percent
#     z = z + 15  # compensation for backlash
#     r_hor = sqrt(x**2 + y**2)
#     r = sqrt(r_hor**2 + (z - 71.5)**2) * r_compensation

#     if y == 0:
#         if x <= 0:
#             theta_base = 180
#         else:
#             theta_base = 0
#     else:
#         theta_base = 90 - degrees(atan(x / y))  # add 2 degrees for backlash compensation
#     # print(theta_base)
#     # theta_base=backlash_compensation_base(theta_base)  #check if compensation is needed

#     # calulcate angles for level operation

#     alpha1 = acos(((r - _l2) / (_l1 + _l3)))
#     theta_shoulder = degrees(alpha1)
#     alpha3 = asin((sin(alpha1) * _l3 - sin(alpha1) * _l1) / _l2)  # compensate for the difference in arm length
#     theta_elbow = (90 - degrees(alpha1)) + degrees(alpha3)
#     theta_wrist = (90 - degrees(alpha1)) - degrees(alpha3)

#     if theta_wrist <= 0:  # when arm length compensation results in negative values
#         alpha1 = acos(((r - _l2) / (_l1 + _l3)))
#         theta_shoulder = degrees(alpha1 + asin((_l3 - _l1) / r))
#         theta_elbow = (90 - degrees(alpha1))
#         theta_wrist = (90 - degrees(alpha1))

#     # adjust shoulder angle to increase heigth
#     if z != _l0:
#         theta_shoulder = theta_shoulder + degrees(atan(((z - _l0) / r)))
#         # print(degrees(atan(((z-_l0)/r))))

#     # add compensation for bad line-up of servo with mount
#     theta_elbow = theta_elbow + 5
#     theta_wrist = theta_wrist + 5

#     theta_array = [round(theta_base), round(theta_shoulder), round(theta_elbow), round(theta_wrist)]

#     return theta_array

def _sat(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

def move_to_position_cart(x, y, z, alpha_deg: float = 0.0, lengths=None, prefer_elbow_down=True):
    """
    3D目標 (x,y,z) → ベース回転で平面化 → 3リンクIK（Qiita式）。
    戻り: [base, shoulder, elbow, wrist] (deg)
    alpha_deg: 先端の平面内姿勢角（+Xを0°、反時計回りが+）
    lengths: (l0, l1, l2, l3) [mm]
    """
    # 寸法
    if lengths is None:
        l0, l1, l2, l3 = 71.5, 125.0, 125.0, 60.0 + 132.0
    else:
        l0, l1, l2, l3 = lengths

    # 3D→平面
    theta_base = degrees(atan2(y, x))          # [-180,180]
    X = sqrt(x*x + y*y)                        # 前方距離
    Y = z - l0                                 # ★肩原点へオフセット（重要）

    # 手先姿勢
    alpha = radians(alpha_deg)
    A = X - l3 * cos(alpha)                    # 手首中心の座標
    B = Y - l3 * sin(alpha)
    D = sqrt(A*A + B*B)

    # 到達可能性
    if D > (l1 + l2) or D < abs(l1 - l2):
        raise ValueError(f"Unreachable: D={D:.2f}, l1+l2={l1+l2:.2f}, |l1-l2|={abs(l1-l2):.2f}")

    C = (A*A + B*B + l1*l1 - l2*l2) / (2.0 * l1)
    gamma = atan2(B, A)

    inner = _sat(C / max(D, 1e-9), -1.0, 1.0)  # 数値誤差保護
    phi1_a = gamma + acos(inner)   # 肘上/下 2解
    phi1_b = gamma - acos(inner)

    def solve(phi1):
        # 肩角 phi1 が決まれば
        phi2 = atan2(B - l1 * sin(phi1), A - l1 * cos(phi1)) - phi1
        phi3 = radians(alpha_deg) - phi1 - phi2
        return phi1, phi2, phi3

    cand = [solve(phi1_a), solve(phi1_b)]

    # 解の選択基準
    def score(sol):
        p1, p2, p3 = sol
        penalty = 0.0
        # 物理サーボが 0..π で素直に動く前提なら外れにペナルティ
        for p in (p1, p2, p3):
            if p < 0 or p > 3.1415926535:
                penalty += 10.0
        # 肘下を好む/肘上を好むを切替
        elbow_pref = abs(p2) if prefer_elbow_down else abs(p2 - 3.1415926535/2)
        return elbow_pref + penalty

    phi1, phi2, phi3 = min(cand, key=score)

    shoulder = degrees(phi1)
    elbow    = degrees(phi2)
    wrist    = degrees(phi3)

    return [round(theta_base), round(shoulder), round(elbow), round(wrist)]

def get_previous_teta2():
    text_file = open("prev_teta.txt", "r")
    prev_teta_string = text_file.read()
    text_file.close()

    prev_teta = list(prev_teta_string.split(";"))
    prev_teta.pop(6)
    prev_teta = [int(i) for i in prev_teta]
    return prev_teta


def backlash_compensation_base(theta_base):
    theta_base = round(theta_base)
    theta_base_comp = theta_base

    compensation_value_CW = 8  # degrees (CW roation)
    compensation_value_CCW = np.linspace(0, 14, 135)
    prev_angles = get_previous_teta2()  # get previous theta's from txt file
    theta_base_prev = prev_angles[0]

    delta_theta_base = theta_base - theta_base_prev
    # print(delta_theta_base)
    if delta_theta_base > 1:
        if theta_base <= 45:
            theta_base_comp = theta_base
        else:
            index = int(round(theta_base - 46))
            theta_base_comp = theta_base + compensation_value_CCW[index]
            theta_base_comp = round(theta_base_comp)
            # print("base theta compensated CCW, val: "+str(round(compensation_value_CCW[theta_base-46])))
    if delta_theta_base < -1:
        theta_base_comp = theta_base - compensation_value_CW
        # print("base theta compensated CW, val: "+str(compensation_value_CW))

    return theta_base_comp

class braccio_Controller(Node):
    def __init__(self):
        super().__init__('bracco_controller')  # ROS2ノード名を設定

        self.base =[0,0,180,0]  #default value for base, min value and max value, write location
        self.shoulder=[150,15,165,1]
        self.elbow=[0,0,180,2]
        self.wrist=[0,0,180,3]
        self.wristRot=[90,0,180,4]
        self.gripper=[73,73,0,5]

        # グリッパ角（要実機調整）
        self.GRIPPER_OPEN  = 10
        self.GRIPPER_CLOSE = 73

        # 腕の待避（戻り）姿勢：安全なキャリー/待機ポーズを各自の機体で調整推奨
        # [base, shoulder, elbow, wrist, wristRot, gripper]
        self.CARRY_POSE_OPEN  = [90, 150, 0, 0, 90, self.GRIPPER_OPEN]
        self.CARRY_POSE_CLOSE = [90, 150, 0, 0, 90, self.GRIPPER_CLOSE]

        # 動作の間に待つ時間（秒）：ファーム側の速度設定に応じて調整
        self.MOVE_DELAY = 1.5

        #パプリッシャーの作成 トピックから目標値の三次元座標(mm)と”catch”, ”release”の情報を受け取る
        self.subscription = self.create_subscription(
            Int32MultiArray, 'arm_move_request', self.catch_or_release, 10
        )

        self.arm = serial.Serial('/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_55736313737351019092-if00', 115200, timeout=5)
        print("Initializing arm") 
        time.sleep(2)
        self.arm.write(b'H\n')  #home the arm at low speeds
        time.sleep(2)

    def write_arduino(self,angles): #angles=[6個の各関節角度]
        # angles=[base, shoulder, elbow, wrist, wristRot, gripper]
        angles[0]=180-angles[0]  #invert degrees for base
        # angles[0]=angles[0]  #invert degrees for base
        angles[3]=180-angles[3]  #invert degrees for wrist
        angle_string=','.join([str(elem) for elem in angles])  # join the list values togheter
        angle_string="P"+angle_string+",100\n"    
        # self.arm.write(angle_string.encode())          #.encode encodes the string to bytes

        try:
            self.arm.write(angle_string.encode())
        except Exception as e:
            self.get_logger().error(f"Serial write failed: {e}. angle_string={angle_string}")

    def catch_or_release(self, msg): #msg=[x,y,z,catch_or_release] 目標位置と動作目的
            # 安全チェック
        if not hasattr(msg, "data") or len(msg.data) < 4:
            self.get_logger().warn(f"Invalid message: {msg}")
            return

        # msg.data から取り出し
        target_x = int(msg.data[0])
        target_y = int(msg.data[1])
        target_z = int(msg.data[2])
        requested_action = int(msg.data[3])  # 0: catch, 1: release

        # 目標姿勢（手首回転=90固定）
        target_theta = move_to_position_cart(target_x, target_y, target_z)  # 4要素
        target_theta.append(90)  # wristRot

        # 動作目的でグリッパ角を決定して6要素に
        if requested_action == 0: # catch
            # catch処理
            self.get_logger().info("Executing catch action...")
            self.get_logger().info("CATCH sequence: open -> move -> close -> return")

            # 1) まずグリッパを開いた待避姿勢へ（安全姿勢でオープン）
            carry_open = self.CARRY_POSE_OPEN[:]  # コピー
            self.write_arduino(carry_open)
            time.sleep(self.MOVE_DELAY)

            # 2) グリッパは開いたまま、指定位置へ移動
            at_target_open = target_theta[:] + [self.GRIPPER_OPEN]  # 6要素
            self.write_arduino(at_target_open)
            time.sleep(self.MOVE_DELAY)

            # 3) 指定位置でグリッパを閉じる
            at_target_close = target_theta[:] + [self.GRIPPER_CLOSE]
            self.write_arduino(at_target_close)
            time.sleep(self.MOVE_DELAY)

            # 4) 閉じたまま所定の位置（待避）へ戻る
            carry_close = self.CARRY_POSE_CLOSE[:]
            self.write_arduino(carry_close)
            time.sleep(self.MOVE_DELAY)

            self.get_logger().info("catch action is done.")

        elif requested_action == 1: # release
            # release処理
            self.get_logger().info("Executing release action...")
            self.get_logger().info("RELEASE sequence: move -> open -> return-open")

            # 1) 閉じたまま指定位置へ
            at_target_close = target_theta[:] + [self.GRIPPER_CLOSE]
            self.write_arduino(at_target_close)
            time.sleep(self.MOVE_DELAY)

            # 2) 開放
            at_target_open = target_theta[:] + [self.GRIPPER_OPEN]
            self.write_arduino(at_target_open)
            time.sleep(self.MOVE_DELAY)

            # 3) 開いたまま待避へ
            self.write_arduino(self.CARRY_POSE_OPEN[:])
            time.sleep(self.MOVE_DELAY)

            self.get_logger().info("release  action is done.")

        else:
            # 想定外の値
            self.get_logger().warn(f"Unknown action: {requested_action}")


    def open_griper(self):
        #直線のアームの角度を読み取った上でアームの値のみを書き込む
        #不要かも？
        return 0

    def close_gripper(self):
        #直線のアームの角度を読み取った上でアームの値のみを書き込む
        return 0

def main(args=None):
    rclpy.init(args=args)  # ROS2初期化
    braccio_node = braccio_Controller()  # ノードのインスタンス化

    try:
        rclpy.spin(braccio_node)  # ノードをスピン（実行）
    except KeyboardInterrupt:
        pass

    braccio_node.destroy_node()
    rclpy.shutdown()  # ROS2終了

if __name__ == '__main__':
    main()  # メイン関数の実行