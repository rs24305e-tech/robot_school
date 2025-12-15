# -*- coding: utf-8 -*-

from math import atan, asin, sqrt, atan2, acos, sin, cos, radians, degrees
import numpy as np
import serial
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Empty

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
    theta_base = degrees(atan2(x, y))         # [-180,180]
    X = sqrt(x*x + y*y)                        # 前方距離
    Y = z - l0                                 # ★肩原点へオフセット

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
        super().__init__('braccio_controller')  # ROS2ノード名を設定

        self.base =[0,0,180,0]  #default value for base, min value and max value, write location
        self.shoulder=[150,15,165,1]
        self.elbow=[0,0,180,2]
        self.wrist=[0,0,180,3]
        self.wristRot=[90,0,180,4]
        self.gripper=[73,73,0,5]

        # グリッパ角（要実機調整）
        self.GRIPPER_OPEN  = 10
        self.GRIPPER_CLOSE = 73

        # ★ ホームポジション（ダミー値）
        #    [base, shoulder, elbow, wrist, wristRot, gripper]
        #    実機で「これがホーム」と決めた角度にあとで書き換えてください
        self.HOME_POSE = [90, 140, 0, 45, 90, self.GRIPPER_CLOSE]
        # self.HOME_POSE = [180, 30, 10, 180, 90, self.GRIPPER_CLOSE]
        # self.HOME_POSE = [180, 45, 0, 135, 90, self.GRIPPER_CLOSE]

        # 腕の待避（戻り）姿勢：安全なキャリー/待機ポーズを各自の機体で調整推奨
        # [base, shoulder, elbow, wrist, wristRot, gripper]
        self.CARRY_POSE_OPEN  = [90, 140, 0, 45, 90, self.GRIPPER_OPEN]
        self.CARRY_POSE_CLOSE = [90, 140, 0, 45, 90, self.GRIPPER_CLOSE]

        # ★ 追加：深度計測時にカメラから退避させる姿勢
        #    あなた指定の [180, 30, 10, 180] をサーボ角として利用
        #    [base, shoulder, elbow, wrist, wristRot, gripper]
        self.DEPTH_AVOID_POSE = [180, 30, 10, 180, 90, self.GRIPPER_CLOSE]


        # ★ 物体リリース用の「エリア」設定
        #    base サーボ 180° に対応する IK base 角は 90° （servo = 90 + base_ik）
        #    半径 RELEASE_RADIUS [mm] の位置をリリースエリアとする（要実機調整）
        self.RELEASE_BASE_SERVO = 160
        self.RELEASE_BASE_IK    = self.RELEASE_BASE_SERVO - 90  # = 90 [deg]
        self.RELEASE_RADIUS     = 200.0  # mm (ダミー。実機の置きたい距離に合わせて調整)

        # 動作の間に待つ時間（秒）：ファーム側の速度設定に応じて調整
        self.MOVE_DELAY = 1.5

        # ★ 把持後に持ち上げるときのゆっくり速度（必要なら調整）
        self.LIFT_SPEED = 40   # 通常100より小さいほどゆっくり

        # ★ 把持アプローチ用パラメータ
        #   半径方向の探索開始距離 [mm]（ベースに近すぎると干渉しやすいので少し離す）
        self.APPROACH_R_MIN   = 80.0
        #   半径方向の探索刻み [mm]
        self.APPROACH_R_STEP  = 5.0
        #   最終的に XY からどれだけ外側に「突っ込む」か [mm]
        self.CATCH_OVERSHOOT  = 20.0

        # ★ 垂直リフト時のデフォルト分割数（3分割など）
        self.LIFT_SEGMENTS_DEFAULT = 2

        # パブリッシャーの作成 トピックから目標値の三次元座標(mm)と”catch”, ”release”の情報を受け取る
        self.subscription = self.create_subscription(
            Int32MultiArray, 'arm_move_request', self.catch_or_release, 10
        )

        # ★ 追加：テスト用「指定姿勢に移動してそのまま止まる」トピック
        # data = [x_mm, y_mm, z_mm]
        self.subscription_pose_test = self.create_subscription(
            Int32MultiArray, 'arm_pose_test', self.move_to_pose_test, 10
        )

        # ★ 追加：深度計測時にアームを退避させるトピック
        # /arm_depth_pose に std_msgs/Empty を publish すると、この姿勢に移動
        self.subscription_depth_pose = self.create_subscription(
            Empty, 'arm_depth_pose', self.move_to_depth_avoid_pose, 10
        )

        self.subscription_home_pose = self.create_subscription(
            Empty, 'arm_home_pose', self.move_to_home_pose, 10
        )


        # ★ 物体リリース（置きに行く）用
        #    msg.data = [z_hint_mm]
        self.subscription_release_zone = self.create_subscription(
            Int32MultiArray, 'arm_release_zone', self.release_to_zone, 10
        )

        self.arm = serial.Serial(
            '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_55736313737351019092-if00',
            115200,
            timeout=5
        )
        print("Initializing arm")
        time.sleep(2)
        # ★ これからは Python 側で定義した HOME_POSE を送る
        self.write_arduino(self.HOME_POSE)
        time.sleep(self.MOVE_DELAY)

    def _clamp(self, v, lo=0, hi=180):
        v = int(round(v))
        return lo if v < lo else hi if v > hi else v
    
    def _fold0_180(self, a):
        # 任意の度数 a を 0..180 に畳み込む（背面は前側へ左右対称に折り返す）
        a = a % 360.0
        return 360.0 - a if a > 180.0 else a

    def _ik_to_servo(self, ik4, wrist_rot, gripper, base_mode='invert'):
        """
        IK 角 [base, shoulder, elbow, wrist] → サーボ角6要素。
        ★ どれか 0〜180° を外れたら None を返して「動かさない」。
        """
        base, sh, el, wr = ik4

        # 0..180° に畳む（今は base の絶対値ではなく符号付きを使うが、一応残す）
        tb = self._fold0_180(base)

        # ベースの変換
        if base_mode == 'invert':
            servo_base = 90 + base  # tb ではなく base を使う仕様
        else:
            servo_base = base

        # 肩・肘・手首（あなたの規約）
        servo_shoulder = sh          # shoulder: そのまま
        servo_elbow    = 90 + el     # elbow:    90=相対0°
        servo_wrist    = 90 + wr     # wrist:    90=相対0°

        raw = [servo_base, servo_shoulder, servo_elbow, servo_wrist, wrist_rot, gripper]

        # ★ ここが重要：範囲外ならクランプせず None を返す
        out_of_range = [v for v in raw if (v < 0.0 or v > 180.0)]
        if out_of_range:
            self.get_logger().warn(
                f"IK result out of servo range, skip motion. raw={raw}"
            )
            return None

        # 0〜180 に収まっているので int に丸めるだけ
        clp = [int(round(v)) for v in raw]
        return clp


    def write_arduino(self, angles, speed: int = 50):  # ★ speed 追加
        # ★ None が来たら何もしない（保険）
        if angles is None:
            self.get_logger().warn("write_arduino called with None angles. Skip.")
            return

        if len(angles) != 6:
            self.get_logger().error(f"Angles must have 6 elems, got {len(angles)}: {angles}")
            return

        # speed は末尾の数値として Arduino に送る
        angle_string = "P" + ",".join(str(int(a)) for a in angles) + f",{int(speed)}\n"
        try:
            self.arm.write(angle_string.encode())
        except Exception as e:
            self.get_logger().error(f"Serial write failed: {e}. angle_string={angle_string}")



    def catch_or_release(self, msg):  # msg=[x,y,z,catch_or_release] 目標位置と動作目的
        # 安全チェック
        if not hasattr(msg, "data") or len(msg.data) < 4:
            self.get_logger().warn(f"Invalid message: {msg}")
            return

        # msg.data から取り出し
        target_x = int(msg.data[0])
        target_y = int(msg.data[1])
        target_z = int(msg.data[2])
        requested_action = int(msg.data[3])  # 0: catch, 1: release

        WROT = 90  # 手首回転は固定

        # -----------------------------
        # 0: CATCH（把持シーケンス）
        # -----------------------------
        if requested_action == 0:
            self.get_logger().info("Executing catch action with radial approach...")

            # 0-1) まず目標 XY で IK が存在するかチェック
            try:
                ik_target = move_to_position_cart(target_x, target_y, target_z)
            except ValueError as e:
                self.get_logger().warn(
                    f"[catch] Target unreachable by IK: x={target_x}, y={target_y}, z={target_z}, error={e}"
                )
                return

            cmd_target_open  = self._ik_to_servo(ik_target, WROT, self.GRIPPER_OPEN,  base_mode='invert')
            cmd_target_close = self._ik_to_servo(ik_target, WROT, self.GRIPPER_CLOSE, base_mode='invert')
            if cmd_target_open is None or cmd_target_close is None:
                self.get_logger().warn(
                    "[catch] Target pose out of servo range (open/close). Abort catch."
                )
                return

            # 0-2) ベース角（IK上）からサーボ角を計算
            base_angle_deg = degrees(atan2(target_x, target_y))  # IK 上の base 角
            servo_base = self._clamp(90 + base_angle_deg)

            # 1) まず「ベースだけ向けたキャリーポーズ + グリッパOPEN」
            carry_open = self.CARRY_POSE_OPEN[:]      # [base, shoulder, elbow, wrist, wristRot, gripper]
            carry_open[0] = servo_base                # ベースだけ目標方向へ
            carry_open[5] = self.GRIPPER_OPEN         # 念のためOPENにしておく
            self.get_logger().info(
                f"[catch] Step1: rotate base to {servo_base}deg and move to carry-open."
            )
            self.write_arduino(carry_open)
            time.sleep(self.MOVE_DELAY)

            # 半径方向の幾何
            R_target = sqrt(float(target_x) ** 2 + float(target_y) ** 2)
            if R_target < 1e-6:
                self.get_logger().warn("[catch] Target radius too small. Using direct catch.")
                # この場合は従来通りターゲットに一直線で行くしかない
                # → そのまま下の「アプローチシーケンス」をスキップして旧ロジックへ
                #   （ここでは簡単にターゲットへ直行）
                self.write_arduino(cmd_target_open)
                time.sleep(self.MOVE_DELAY)
                self.write_arduino(cmd_target_close)
                time.sleep(self.MOVE_DELAY)
                # 以降はリフト＆戻り（後ろの共通処理を使うので return しない）
                approach_entry_x = target_x
                approach_entry_y = target_y
                poke_x = target_x
                poke_y = target_y
            else:
                ux = target_x / R_target
                uy = target_y / R_target

                # 2) アプローチ用「半径方向の下限点」を探す（IK+サーボOKな最小R）
                R_min_global = self.APPROACH_R_MIN
                R_step = self.APPROACH_R_STEP

                approach_found = False
                approach_entry_x = target_x
                approach_entry_y = target_y
                cmd_entry_open = cmd_target_open  # フォールバック：見つからなければ直接ターゲットへ

                R_search_max = R_target  # 0～R_target の範囲で検索
                R = R_min_global
                while R <= R_search_max:
                    xE = ux * R
                    yE = uy * R
                    try:
                        ikE = move_to_position_cart(xE, yE, target_z)
                    except ValueError:
                        R += R_step
                        continue
                    cmdE_open = self._ik_to_servo(ikE, WROT, self.GRIPPER_OPEN, base_mode='invert')
                    if cmdE_open is None:
                        R += R_step
                        continue

                    # 見つかった！
                    approach_found = True
                    approach_entry_x = xE
                    approach_entry_y = yE
                    cmd_entry_open = cmdE_open
                    self.get_logger().info(
                        f"[catch] Found radial entry at R={R:.1f}mm "
                        f"(x={xE:.1f}, y={yE:.1f})"
                    )
                    break

                if not approach_found:
                    self.get_logger().warn(
                        "[catch] No radial entry point found; using direct approach to target."
                    )

                # 3) XY から外側に「突っ込む」ポイントを探す
                #    目標半径 R_target + CATCH_OVERSHOOT から内側へ戻りながら探索
                overshoot_desired = R_target + self.CATCH_OVERSHOOT
                R_overshoot = R_target  # フォールバック
                poke_x = target_x
                poke_y = target_y
                ik_poke = ik_target
                cmd_poke_open = cmd_target_open
                cmd_poke_close = cmd_target_close

                R = overshoot_desired
                while R >= R_target:
                    xP = ux * R
                    yP = uy * R
                    try:
                        ikP = move_to_position_cart(xP, yP, target_z)
                    except ValueError:
                        R -= R_step
                        continue
                    cmdP_open = self._ik_to_servo(ikP, WROT, self.GRIPPER_OPEN, base_mode='invert')
                    cmdP_close = self._ik_to_servo(ikP, WROT, self.GRIPPER_CLOSE, base_mode='invert')
                    if cmdP_open is None or cmdP_close is None:
                        R -= R_step
                        continue

                    # 見つかった！
                    R_overshoot = R
                    poke_x = xP
                    poke_y = yP
                    ik_poke = ikP
                    cmd_poke_open = cmdP_open
                    cmd_poke_close = cmdP_close
                    self.get_logger().info(
                        f"[catch] Found overshoot pose at R={R_overshoot:.1f}mm "
                        f"(x={xP:.1f}, y={yP:.1f})"
                    )
                    break

                if R_overshoot == R_target:
                    self.get_logger().info(
                        "[catch] Could not overshoot beyond XY; will grasp at XY."
                    )

            # 4) アプローチシーケンス：
            #    ① ベース回転済みキャリーOPEN → ② 下限Rのエントリ点 → ③ XY → ④ オーバーシュート → ⑤ 把持

            # 4-1) 下限Rのエントリ点へ（見つかった場合のみ）
            if (approach_entry_x != target_x) or (approach_entry_y != target_y):
                self.get_logger().info(
                    f"[catch] Step2: move to entry point "
                    f"(x={approach_entry_x:.1f}, y={approach_entry_y:.1f}, z={target_z})"
                )
                self.write_arduino(cmd_entry_open)
                time.sleep(self.MOVE_DELAY)

            # 4-2) XY へ（OPENのまま）
            self.get_logger().info(
                f"[catch] Step3: move to target XY (x={target_x}, y={target_y}, z={target_z})"
            )
            self.write_arduino(cmd_target_open)
            time.sleep(self.MOVE_DELAY)

            # 4-3) オーバーシュート位置へ（OPENのまま）
            if (poke_x != target_x) or (poke_y != target_y):
                self.get_logger().info(
                    f"[catch] Step4: overshoot to (x={poke_x:.1f}, y={poke_y:.1f}, z={target_z})"
                )
                self.write_arduino(cmd_poke_open)
                time.sleep(self.MOVE_DELAY)

            # 4-4) そこでグリッパを閉じる（把持）
            self.get_logger().info("[catch] Step5: close gripper at overshoot pose.")
            self.write_arduino(cmd_poke_close)
            time.sleep(self.MOVE_DELAY)

            # 5) 把持後、IK が存在する範囲で z を上げる。
            #    まず上限 z_top を探し、z_start～z_top を n_seg 分割して段階的に上昇する。

            z_start = target_z
            z_max_lift = 400  # 上方向の探索上限（必要に応じて調整）
            step_search = 10  # 上限探索用の粗い刻み [mm]

            # まず「どこまで上に行けるか」= z_top を探索
            z_top = z_start
            for z_val in range(z_start + step_search, z_max_lift + 1, step_search):
                try:
                    ik_lift = move_to_position_cart(poke_x, poke_y, z_val)
                except ValueError:
                    # これ以上上は幾何的に無理
                    break

                lift_cmd = self._ik_to_servo(
                    ik_lift, WROT, self.GRIPPER_CLOSE, base_mode='invert'
                )
                if lift_cmd is None:
                    # サーボ範囲外になったらここで終了
                    break

                z_top = z_val  # この z_val まではOK

            if z_top == z_start:
                self.get_logger().info(
                    "[catch] No higher reachable z for lift; skip vertical lift."
                )
            else:
                # 区間 [z_start, z_top] を n_seg 分割して、そのステップごとに上げる
                n_seg = self.LIFT_SEGMENTS_DEFAULT  # 任意分割数（クラス定数）
                if n_seg < 1:
                    n_seg = 1

                dz = (z_top - z_start) / float(n_seg)
                self.get_logger().info(
                    f"[catch] Vertical lift range z={z_start}->{z_top} "
                    f"split into {n_seg} segments (dz≈{dz:.1f})"
                )

                z_prev = z_start
                for i in range(1, n_seg + 1):
                    z_target = int(round(z_start + dz * i))
                    if z_target <= z_prev:
                        continue  # 丸めで同値になったときの保険

                    try:
                        ik_step = move_to_position_cart(poke_x, poke_y, z_target)
                    except ValueError:
                        self.get_logger().warn(
                            f"[catch] IK failed at lift step z={z_target}, stop lift."
                        )
                        break

                    cmd_step = self._ik_to_servo(
                        ik_step, WROT, self.GRIPPER_CLOSE, base_mode='invert'
                    )
                    if cmd_step is None:
                        self.get_logger().warn(
                            f"[catch] Servo range error at lift step z={z_target}, stop lift."
                        )
                        break

                    self.get_logger().info(
                        f"[catch] lift step {i}/{n_seg}: z={z_target} mm (speed={self.LIFT_SPEED})"
                    )
                    self.write_arduino(cmd_step, speed=self.LIFT_SPEED)
                    time.sleep(self.MOVE_DELAY)

                    z_prev = z_target

                self.get_logger().info(
                    f"[catch] Finished vertical lift up to z≈{z_prev} mm."
                )


            # 6) 閉じたまま所定の位置（待避）へ戻る
            carry_close = self.CARRY_POSE_CLOSE[:]
            self.get_logger().info("[catch] Step6: return to CARRY_POSE_CLOSE.")
            self.write_arduino(carry_close)
            time.sleep(self.MOVE_DELAY)

            self.get_logger().info("catch action is done.")
            return  # ここで終了

        # -----------------------------
        # 1: RELEASE（既存ロジック）
        # -----------------------------
        elif requested_action == 1:
            # release処理
            self.get_logger().info("Executing release action...")
            self.get_logger().info("RELEASE sequence: move -> open -> return-open")

            # リリースは従来通り、目標 XY のIKで動かす
            try:
                ik = move_to_position_cart(target_x, target_y, target_z)
            except ValueError as e:
                self.get_logger().warn(
                    f"[release] Target unreachable by IK: x={target_x}, y={target_y}, z={target_z}, error={e}"
                )
                return

            at_target_close = self._ik_to_servo(ik, WROT, self.GRIPPER_CLOSE, base_mode='invert')
            if at_target_close is None:
                self.get_logger().warn(
                    "[release] Target pose (release-move) out of servo range. Abort release."
                )
                return
            self.write_arduino(at_target_close)
            time.sleep(self.MOVE_DELAY)

            # 2) 開放
            at_target_open = self._ik_to_servo(ik, WROT, self.GRIPPER_OPEN, base_mode='invert')
            if at_target_open is None:
                self.get_logger().warn(
                    "[release] Target pose (release-open) out of servo range. Abort release."
                )
                return
            self.write_arduino(at_target_open)
            time.sleep(self.MOVE_DELAY)

            # 3) 開いたまま待避へ
            self.write_arduino(self.CARRY_POSE_OPEN[:])
            time.sleep(self.MOVE_DELAY)

            self.get_logger().info("release action is done.")

        else:
            # 想定外の値
            self.get_logger().warn(f"Unknown action: {requested_action}")


    def move_to_home_pose(self, msg):
        self.get_logger().info(f"[home_pose] Moving arm to HOME_POSE: {self.HOME_POSE}")
        self.write_arduino(self.HOME_POSE)
        time.sleep(self.MOVE_DELAY)
        self.get_logger().info("[home_pose] Arm moved to HOME_POSE.")





    def move_to_pose_test(self, msg):
        """
        /arm_pose_test 用コールバック
        msg.data = [x_mm, y_mm, z_mm]

        ・IK とサーボ範囲をチェック
        ・OK ならその姿勢に 1 回だけ移動して「その場にとどまる」
        ・グリッパは閉じた状態（GRIPPER_CLOSE）のまま
        """
        # メッセージの簡単なバリデーション
        if not hasattr(msg, "data") or len(msg.data) < 3:
            self.get_logger().warn(f"[pose_test] Invalid message: {msg}")
            return

        target_x = int(msg.data[0])
        target_y = int(msg.data[1])
        target_z = int(msg.data[2])

        self.get_logger().info(
            f"[pose_test] Request to move EE to x={target_x}, y={target_y}, z={target_z}"
        )

        # IK 計算（幾何的に届かない場合は例外）
        try:
            ik = move_to_position_cart(target_x, target_y, target_z)  # [base, sh, el, wr]
        except ValueError as e:
            self.get_logger().warn(
                f"[pose_test] Target unreachable by IK: x={target_x}, y={target_y}, z={target_z}, error={e}"
            )
            return

        # 手首回転は固定（必要ならここを変えてもOK）
        WROT = 90
        # グリッパは閉じたままテスト（手先位置だけを確認したいので）
        GRIP = self.GRIPPER_CLOSE

        servo_cmd = self._ik_to_servo(ik, WROT, GRIP, base_mode='invert')
        if servo_cmd is None:
            # サーボ可動域 0〜180° に入らなかった
            self.get_logger().warn(
                f"[pose_test] Target pose out of servo range. Abort. x={target_x}, y={target_y}, z={target_z}"
            )
            return

        # 実際に 1 回だけ移動（キャッチ/リリースのようなシーケンスは行わない）
        self.write_arduino(servo_cmd)
        time.sleep(self.MOVE_DELAY)

        self.get_logger().info("[pose_test] Move done (EE should be at requested pose).")

    def move_to_depth_avoid_pose(self, msg):
        """
        /arm_depth_pose 用コールバック
        ・深度データ取得時にカメラに写り込まないよう、
          あらかじめ決めた退避姿勢 self.DEPTH_AVOID_POSE に移動する。
        ・IK は使わず、サーボ角を直接送る。
        """
        self.get_logger().info(
            f"[depth_pose] Moving arm to depth-avoid pose: {self.DEPTH_AVOID_POSE}"
        )
        self.write_arduino(self.DEPTH_AVOID_POSE)
        time.sleep(self.MOVE_DELAY)
        self.get_logger().info("[depth_pose] Arm moved to depth-avoid pose.")

    def release_to_zone(self, msg):
        """
        /arm_release_zone 用コールバック
        msg.data = [z_hint_mm]

        挙動:
          1) z = z_hint から上方向に 1mm ずつ増やしながら、
             base=RELEASE_BASE_IK 方向の半径 R について
             「IK + サーボ可動域OKな R の区間 [R_min, R_max]」を探索
          2) 最初に見つかった z の区間 [R_min, R_max] の中点 R_mid をリリースポイントにする
             → (x_mid, y_mid, z_release) で閉じたまま移動
          3) そこでグリッパを開いて物体を置く
          4) その位置 (x_mid, y_mid) から z を IK の解がある限り上方向に上げる
          5) HOME_POSE へ戻る
        """
        if not hasattr(msg, "data") or len(msg.data) < 1:
            self.get_logger().warn(f"[release_zone] Invalid message: {msg}")
            return

        z_hint = int(msg.data[0])

        # ★ 分割数を msg から読む（あれば）、なければデフォルト
        if len(msg.data) >= 2:
            n_seg = int(msg.data[1])
        else:
            n_seg = self.LIFT_SEGMENTS_DEFAULT

        if n_seg < 1:
            n_seg = 1  # 保険

        self.get_logger().info(
            f"[release_zone] requested z_hint = {z_hint} mm, n_segments = {n_seg}"
        )

        # base=RELEASE_BASE_IK (例: 70°) の方向
        tb = radians(self.RELEASE_BASE_IK)
        WROT = 90

        # 半径方向の探索範囲 [R_min_global, R_max_global]
        R_min_global = 50   # mm
        R_max_global = 350  # mm
        R_step       = 5    # mm

        # z の探索範囲（上方向に探していく）
        z_min_search = z_hint
        z_max_search = 400  # 必要なら調整

        # 半径R, 高さz_val で IK+サーボが有効かどうか（グリッパ CLOSE）
        def feasible_with_close_R(R, z_val):
            x = R * sin(tb)
            y = R * cos(tb)
            try:
                ik_tmp = move_to_position_cart(x, y, z_val)
            except ValueError:
                return None
            cmd_tmp = self._ik_to_servo(ik_tmp, WROT, self.GRIPPER_CLOSE, base_mode='invert')
            if cmd_tmp is None:
                return None
            return ik_tmp, cmd_tmp, x, y

        # 1) z を z_hint から 1mm ずつ上げながら、半径方向の reachable 区間を探す
        found = False
        z_release = None
        R_min = None
        R_max = None

        for z_val in range(z_min_search, z_max_search + 1):
            R_min_local = None
            R_max_local = None

            R = R_min_global
            while R <= R_max_global:
                feas = feasible_with_close_R(R, z_val)
                if feas is not None:
                    if R_min_local is None:
                        R_min_local = R
                    R_max_local = R
                R += R_step

            if R_min_local is not None:
                # この z_val で reachable な半径区間が見つかった
                found = True
                z_release = z_val
                R_min = R_min_local
                R_max = R_max_local
                self.get_logger().info(
                    f"[release_zone] first reachable radius range found at z={z_release}: "
                    f"[{R_min}, {R_max}]"
                )
                break

        if not found:
            self.get_logger().warn(
                f"[release_zone] No reachable radius found for z in [{z_min_search}, {z_max_search}]. "
                "Abort release."
            )
            return

        # 2) 半径の中点 R_mid をリリースポイントに
        R_mid = 0.5 * (R_min + R_max)
        x_mid = R_mid * sin(tb)
        y_mid = R_mid * cos(tb)
        self.get_logger().info(
            f"[release_zone] release point: "
            f"R_mid={R_mid:.1f} -> x={x_mid:.1f}, y={y_mid:.1f}, z={z_release}"
        )

        # 3) リリースポイントへ閉じたまま移動
        try:
            ik_rel = move_to_position_cart(x_mid, y_mid, z_release)
        except ValueError as e:
            self.get_logger().warn(
                f"[release_zone] IK failed at release point: {e}"
            )
            return

        cmd_rel_close = self._ik_to_servo(ik_rel, WROT, self.GRIPPER_CLOSE, base_mode='invert')
        if cmd_rel_close is None:
            self.get_logger().warn(
                "[release_zone] Servo range error at release pose (close). Abort."
            )
            return

        self.write_arduino(cmd_rel_close)
        time.sleep(self.MOVE_DELAY)

        # 4) そこでグリッパを開いて物体を置く
        cmd_rel_open = self._ik_to_servo(ik_rel, WROT, self.GRIPPER_OPEN, base_mode='invert')
        if cmd_rel_open is None:
            self.get_logger().warn(
                "[release_zone] Servo range error at release pose (open). Abort."
            )
            return

        self.write_arduino(cmd_rel_open)
        time.sleep(self.MOVE_DELAY)

        # 5) その位置 (x_mid,y_mid) から z を IK の解がある限り上方向に上げるが、
        #    z_release と 上限 z_top の区間を n_seg 分割したステップで抜ける

        z_max_lift = z_max_search  # 上方向の探索上限
        z_top = z_release

        # まず上方向にどこまで行けるか（z_top）を 10mm ステップで探索
        for z_val in range(z_release + 10, z_max_lift + 1, 10):
            try:
                ik_up = move_to_position_cart(x_mid, y_mid, z_val)
            except ValueError:
                break
            cmd_up = self._ik_to_servo(ik_up, WROT, self.GRIPPER_OPEN, base_mode='invert')
            if cmd_up is None:
                break
            z_top = z_val

        if z_top == z_release:
            self.get_logger().info(
                "[release_zone] no higher reachable z for lift; skip vertical lift."
            )
        else:
            # z_release ～ z_top を n_seg 分割して、そのステップごとに上がる
            dz = (z_top - z_release) / float(n_seg)

            self.get_logger().info(
                f"[release_zone] vertical lift range z={z_release}->{z_top} "
                f"split into {n_seg} segments (dz≈{dz:.1f})"
            )

            z_prev = z_release
            for i in range(1, n_seg + 1):
                z_target = int(round(z_release + dz * i))
                if z_target <= z_prev:
                    continue  # 数値丸めで同じ高さになるのを回避

                try:
                    ik_step = move_to_position_cart(x_mid, y_mid, z_target)
                except ValueError:
                    self.get_logger().warn(
                        f"[release_zone] IK failed at lift step z={z_target}, stop lift."
                    )
                    break

                cmd_step = self._ik_to_servo(
                    ik_step, WROT, self.GRIPPER_OPEN, base_mode='invert'
                )
                if cmd_step is None:
                    self.get_logger().warn(
                        f"[release_zone] servo range error at lift step z={z_target}, stop lift."
                    )
                    break

                self.get_logger().info(
                    f"[release_zone] lift step {i}/{n_seg}: z={z_target} mm (speed={self.LIFT_SPEED})"
                )
                self.write_arduino(cmd_step, speed=self.LIFT_SPEED)
                time.sleep(self.MOVE_DELAY)

                z_prev = z_target

            self.get_logger().info(
                f"[release_zone] finished vertical lift up to z≈{z_prev} mm."
            )

        # 6) HOME ポジションへ戻る
        self.get_logger().info("[release_zone] Returning to HOME_POSE.")
        self.write_arduino(self.HOME_POSE)
        time.sleep(self.MOVE_DELAY)

        self.get_logger().info("[release_zone] release sequence is done.")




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
