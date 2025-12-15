#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import math
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.time import Time

import smach

from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray, Empty

# Dynamixel pitch
from my_package_interfaces.srv import DxlSetAngle

# detected objects message
from my_package_interfaces.msg import DetectedObjectArray  # /detected_objects, /detected_objects_yfront


# -------------------------
# Helper (reachability)
# -------------------------
def _sat(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

def _move_to_position_cart_local(x, y, z, alpha_deg: float = 0.0,
                                 lengths=(71.5, 125.0, 125.0, 60.0 + 132.0),
                                 prefer_elbow_down=True):
    """
    braccio_ik_solver.py の move_to_position_cart と同等（SMACH側ローカル版）
    戻り: [base, shoulder, elbow, wrist] (deg)
    """
    l0, l1, l2, l3 = lengths

    theta_base = math.degrees(math.atan2(x, y))
    X = math.sqrt(x*x + y*y)
    Y = z - l0

    alpha = math.radians(alpha_deg)
    A = X - l3 * math.cos(alpha)
    B = Y - l3 * math.sin(alpha)
    D = math.sqrt(A*A + B*B)

    if D > (l1 + l2) or D < abs(l1 - l2):
        raise ValueError("Unreachable")

    C = (A*A + B*B + l1*l1 - l2*l2) / (2.0 * l1)
    gamma = math.atan2(B, A)
    inner = _sat(C / max(D, 1e-9), -1.0, 1.0)

    phi1_a = gamma + math.acos(inner)
    phi1_b = gamma - math.acos(inner)

    def solve(phi1):
        phi2 = math.atan2(B - l1 * math.sin(phi1), A - l1 * math.cos(phi1)) - phi1
        phi3 = math.radians(alpha_deg) - phi1 - phi2
        return phi1, phi2, phi3

    cand = [solve(phi1_a), solve(phi1_b)]

    def score(sol):
        p1, p2, p3 = sol
        penalty = 0.0
        for p in (p1, p2, p3):
            if p < 0 or p > math.pi:
                penalty += 10.0
        elbow_pref = abs(p2) if prefer_elbow_down else abs(p2 - math.pi/2)
        return elbow_pref + penalty

    phi1, phi2, phi3 = min(cand, key=score)

    shoulder = math.degrees(phi1)
    elbow    = math.degrees(phi2)
    wrist    = math.degrees(phi3)

    return [round(theta_base), round(shoulder), round(elbow), round(wrist)]

def _ik_to_servo_local(ik4, wrist_rot=90, gripper=73, base_mode='invert'):
    """
    braccio_ik_solver.py の _ik_to_servo と同等（範囲外なら None）
    """
    base, sh, el, wr = ik4

    if base_mode == 'invert':
        servo_base = 90 + base
    else:
        servo_base = base

    servo_shoulder = sh
    servo_elbow    = 90 + el
    servo_wrist    = 90 + wr

    raw = [servo_base, servo_shoulder, servo_elbow, servo_wrist, wrist_rot, gripper]
    if any((v < 0.0 or v > 180.0) for v in raw):
        return None
    return [int(round(v)) for v in raw]

def reachable_radius_range_mm(z_mm: float,
                              l0=71.5, l1=125.0, l2=125.0, l3=60.0 + 132.0,
                              r_scan_min=50.0, r_scan_max=450.0, r_step=1.0,
                              x_mm=0.0, alpha_deg=0.0,
                              wrist_rot=90, gripper_close=73):
    """
    ★修正版：IKが存在するだけでなく「サーボ角(0..180)に収まる」Rだけを可達とする
    - x_mm は通常 0 でOK（センタリング後ならほぼ0）
    """
    lengths = (l0, l1, l2, l3)

    def feasible(R):
        try:
            ik4 = _move_to_position_cart_local(x_mm, R, z_mm, alpha_deg=alpha_deg, lengths=lengths)
        except Exception:
            return False
        cmd = _ik_to_servo_local(ik4, wrist_rot=wrist_rot, gripper=gripper_close, base_mode='invert')
        return cmd is not None

    rmin = None
    rmax = None

    r = r_scan_min
    while r <= r_scan_max:
        if feasible(r):
            if rmin is None:
                rmin = r
            rmax = r
        r += r_step

    if rmin is None:
        return None, None
    return float(rmin), float(rmax)



def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x



# -------------------------
# Data containers
# -------------------------
@dataclass
class TargetProj:
    x: float  # maybe cm or m (we auto-normalize)
    y: float  # maybe cm or m
    dist_m: float


@dataclass
class TargetYFront:
    x_m: float
    y_m: float
    z_m: float
    width_m: float
    height_m: float
    depth_m: float


# -------------------------
# SMACH Node (shared I/O)
# -------------------------
class SmachCommander(Node):
    def __init__(self):
        super().__init__('smach_fetch_and_carry')

        # ----- Parameters (tune on site) -----
        self.declare_parameter('cam_height_search_mm', 390.0)
        self.declare_parameter('cam_height_approach_mm', 50.0)
        self.declare_parameter('pitch_search_deg', 45.0)
        self.declare_parameter('pitch_approach_deg', 20.0)

        self.declare_parameter('rotate_speed_mps', 0.10)     # wheel_controller validates speed
        self.declare_parameter('move_speed_mps', 0.08)

        self.declare_parameter('x_center_thresh_m', 0.02)    # |X| < this => centered
        self.declare_parameter('centering_step_deg', 2.0)    # closed-loop step
        self.declare_parameter('post_rotate_wait_s', 0.20)   # camera/YOLO delay absorption

        self.declare_parameter('y_match_thresh_m', 0.08)     # confirm target by |Y_front - Y_proj|
        self.declare_parameter('max_centering_iters', 60)

        self.declare_parameter('width_ok_m', 0.10)

        self.declare_parameter('arm_base_offset_y_m', 0.15)  # measured

        self.declare_parameter('approach_step_m', 0.05)      # cautious forward step
        self.declare_parameter('approach_final_margin_m', 0.00)  # if you want slightly deeper, set >0

        # motion time estimates (no feedback topic exists)
        self.declare_parameter('rot_deg_per_sec_est', 45.0)  # conservative estimate
        self.declare_parameter('move_m_per_sec_est', 0.08)   # conservative estimate
        self.declare_parameter('motion_extra_wait_s', 0.30)

        self.declare_parameter('camera_settle_wait_s', 0.8)   # 昇降＆俯角反映待ち
        self.declare_parameter('base_settle_wait_s', 1.5)     # 前進/旋回の惰性が止まる待ち

        self.declare_parameter('arm_home_wait_s', 2.5)  # home指令後に待つ秒

        # ---- stability gate (yfront) ----
        self.declare_parameter('y_stable_tol_m', 0.02)        # 2cm以内なら同じとみなす
        self.declare_parameter('y_stable_count', 5)           # 5回連続で安定ならOK
        self.declare_parameter('y_stable_timeout_s', 4.0)     # 最大4秒待つ
        self.declare_parameter('y_stable_sample_timeout_s', 0.7)  # 1サンプル待ち時間
        self.declare_parameter('x_stable_thresh_m', 0.05)     # ついでにXもこの範囲に入っていること

        # ---- arm occlusion avoidance during approach ----
        self.declare_parameter('arm_avoid_during_approach', True)
        self.declare_parameter('arm_avoid_repeat_after_move', False)  # まずはFalse推奨
        self.declare_parameter('arm_avoid_pub_wait_s', 0.05)          # publish直後に少し待つ

        self.declare_parameter('arm_avoid_resend_on_lost', True)  # 検出ロスト時のみ再送

        self.declare_parameter('camera_move_wait_s', 10.0)  # 昇降は常に10秒待つ

        # 姿勢変更直後の不安定/遅延フレームを捨てる
        self.declare_parameter('min_det_delay_after_pose_change_s', 0.7)  # まず 0.6〜0.9 で調整

        self.declare_parameter('yfront_median_samples', 3)
        self.declare_parameter('yfront_median_window_s', 3.0)  # 3サンプルをこの時間内で集める







        # ----- Publishers (to wheel / arm) -----
        self.pub_rotate = self.create_publisher(Float32MultiArray, 'mobile_rotate', 10)
        self.pub_move_to = self.create_publisher(Float32MultiArray, 'mobile_move_to', 10)
        self.pub_cam_height = self.create_publisher(Float32, 'camera_height', 10)

        self.pub_arm_req = self.create_publisher(Int32MultiArray, 'arm_move_request', 10)
        # arm pose helpers (avoid camera / go home)
        self.pub_arm_depth_pose = self.create_publisher(Empty, 'arm_depth_pose', 10)
        self.pub_arm_home_pose  = self.create_publisher(Empty, 'arm_home_pose', 10)

        # 最新メッセージと、その受信時刻（ROS time）
        self._latest_proj = None
        self._latest_proj_rx_time = None
        self._latest_yfront = None
        self._latest_yfront_rx_time = None

        # 姿勢変更時刻
        self._pose_change_time = None

        # ----- Subscribers (detections) -----
        self.create_subscription(DetectedObjectArray, '/detected_objects', self._cb_proj, 10)
        self.create_subscription(DetectedObjectArray, '/detected_objects_yfront', self._cb_yfront, 10)

        # ----- DXL service client -----
        self.cli_pitch = self.create_client(DxlSetAngle, '/dxl/set_angle')
        self.get_logger().info('Waiting for /dxl/set_angle ...')
        self.cli_pitch.wait_for_service()

    # ----- publish helpers -----
    def set_camera_height_mm(self, mm: float):
        m = Float32()
        m.data = float(mm)
        self.pub_cam_height.publish(m)

    def set_pitch_deg(self, deg: float, timeout_s=2.0) -> bool:
        req = DxlSetAngle.Request()
        req.angle_deg = float(deg)
        fut = self.cli_pitch.call_async(req)
        t0 = time.time()
        while time.time() - t0 < timeout_s and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if fut.done():
                try:
                    res = fut.result()
                    return bool(res.success)
                except Exception as e:
                    self.get_logger().error(f'dxl service failed: {e}')
                    return False
        self.get_logger().error('dxl service timeout')
        return False

    def rotate_deg(self, speed_mps: float, theta_deg: float):
        # ★追加：ベース旋回開始前に古い検出を捨てる
        self.mark_pose_change(f"base rotate {theta_deg:.2f}deg")

        msg = Float32MultiArray()
        msg.data = [float(speed_mps), float(theta_deg)]
        self.pub_rotate.publish(msg)
        self._sleep_motion_rotate(theta_deg)

    def move_straight_m(self, speed_mps: float, dist_m: float):
        # wheel_controller.move_to expects [speed, x[m], y[m]] and rotates then straight.
        # We send x=0 and y=dist for straight only.
        # ★追加：前進/後退開始前に古い検出を捨てる
        self.mark_pose_change(f"base move {dist_m:.3f}m")

        msg = Float32MultiArray()
        msg.data = [float(speed_mps), 0.0, float(dist_m)]
        self.pub_move_to.publish(msg)
        self._sleep_motion_move(dist_m)

    def _sleep_motion_rotate(self, theta_deg: float):
        degps = float(self.get_parameter('rot_deg_per_sec_est').value)
        extra = float(self.get_parameter('motion_extra_wait_s').value)
        t = abs(theta_deg) / max(1e-3, degps) + extra
        self.get_logger().info(
            f'[MOTION] rot deg={theta_deg:.2f} est_wait={t:.2f}s (degps={degps:.1f} extra={extra:.2f})'
        )
        time.sleep(t)

    def _sleep_motion_move(self, dist_m: float):
        mps = float(self.get_parameter('move_m_per_sec_est').value)
        extra = float(self.get_parameter('motion_extra_wait_s').value)
        t = abs(dist_m) / max(1e-3, mps) + extra
        self.get_logger().info(
            f'[MOTION] move dist={dist_m:.3f}m est_wait={t:.2f}s (mps={mps:.2f} extra={extra:.2f})'
        )
        time.sleep(t)

    # ----- wait helpers -----
    def wait_proj(self, timeout_s=3.0):
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            msg = self._latest_proj
            if msg is not None and len(msg.objects) > 0:
                if self._is_after_pose_change_rx(self._latest_proj_rx_time):
                    return msg
        return None

    def wait_yfront(self, timeout_s=3.0):
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            msg = self._latest_yfront
            if msg is not None and len(msg.objects) > 0:
                if self._is_after_pose_change_rx(self._latest_yfront_rx_time):
                    return msg
        return None
    
    def wait_yfront_median_y(self, timeout_s=1.2, samples=3):
        ys = []
        t0 = time.time()
        per = timeout_s / max(1, samples)

        while rclpy.ok() and (time.time() - t0) < timeout_s and len(ys) < samples:
            msg = self.wait_yfront(timeout_s=per)
            if msg is None or len(msg.objects) == 0:
                continue
            o = min(msg.objects, key=lambda a: abs(float(a.x)))
            ys.append(float(o.y))

        if not ys:
            return None
        ys.sort()
        return ys[len(ys)//2]



    
    def arm_depth_avoid(self):
        self.get_logger().info('[ARM] cmd=arm_depth_pose')
        self.pub_arm_depth_pose.publish(Empty())

    def arm_go_home(self):
        self.get_logger().info('[ARM] cmd=arm_home_pose')
        self.pub_arm_home_pose.publish(Empty())

    def _is_after_pose_change_rx(self, rx_time) -> bool:
        if self._pose_change_time is None:
            return True
        if rx_time is None:
            return True

        # ★追加：姿勢変更から一定時間経つまで、検出を採用しない
        min_delay = float(self.get_parameter('min_det_delay_after_pose_change_s').value)
        dt = (self.get_clock().now() - self._pose_change_time).nanoseconds * 1e-9
        if dt < min_delay:
            return False

        return rx_time > self._pose_change_time


        
    def _cb_proj(self, msg: DetectedObjectArray):
        self._latest_proj = msg
        self._latest_proj_rx_time = self.get_clock().now()

    def _cb_yfront(self, msg: DetectedObjectArray):
        self._latest_yfront = msg
        self._latest_yfront_rx_time = self.get_clock().now()

    def mark_pose_change(self, reason: str = ""):
        """ベース/カメラ姿勢が変わった直後に古い検出を捨てるための共通関数"""
        self._latest_proj = None
        self._latest_proj_rx_time = None
        self._latest_yfront = None
        self._latest_yfront_rx_time = None
        self._pose_change_time = self.get_clock().now()
        if reason:
            self.get_logger().info(f"[POSE_CHANGE] {reason}")




# -------------------------
# SMACH States
# -------------------------
class SetCameraPose(smach.State):
    def __init__(self, node: SmachCommander, height_mm: float, pitch_deg: float):
        super().__init__(outcomes=['ok', 'ng'])
        self.node = node
        self.height_mm = height_mm
        self.pitch_deg = pitch_deg

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')

        self.node.mark_pose_change("camera pose updated")

        self.node.get_logger().info(
            f'[SetCameraPose] move camera: height={self.height_mm}mm pitch={self.pitch_deg}deg'
        )

        # カメラ昇降・俯角指令
        self.node.set_camera_height_mm(self.height_mm)
        ok = self.node.set_pitch_deg(self.pitch_deg)

        # ★ 距離に関係なく必ず10秒待つ
        wait_s = float(self.node.get_parameter('camera_move_wait_s').value)
        self.node.get_logger().info(f'[SetCameraPose] wait {wait_s:.1f}s for camera move')
        time.sleep(wait_s)

        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> {"ok" if ok else "ng"}')
        return 'ok' if ok else 'ng'

    
class ArmDepthAvoidPose(smach.State):
    """カメラ認識の邪魔にならない退避姿勢へ（/arm_depth_pose）"""
    def __init__(self, node: SmachCommander, wait_s: float = 2.0):
        super().__init__(outcomes=['ok'])
        self.node = node
        self.wait_s = wait_s

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        self.node.get_logger().info('[ArmDepthAvoidPose] -> arm_depth_pose')
        self.node.arm_depth_avoid()
        time.sleep(self.wait_s)
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class ArmHomePose(smach.State):
    """把持前にホームポジションへ（/arm_home_pose）"""
    def __init__(self, node: SmachCommander, wait_s: float = 2.5):
        super().__init__(outcomes=['ok'])
        self.node = node
        self.wait_s = wait_s

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        self.node.get_logger().info('[ArmHomePose] -> arm_home_pose')
        self.node.arm_go_home()
        time.sleep(self.wait_s)
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class DetectProjective(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'], output_keys=['proj_msg'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        msg = self.node.wait_proj(timeout_s=3.0)
        if msg is None:
            self.node.get_logger().warn('[DetectProjective] timeout or empty')
            self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
            return 'ng'
        ud.proj_msg = msg
        self.node.get_logger().info(f'[DetectProjective] n={len(msg.objects)}')
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class SelectNearestTarget(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'], input_keys=['proj_msg'], output_keys=['target_proj'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        msg: DetectedObjectArray = ud.proj_msg

        best = None
        best_d = 1e9

        # auto unit normalize: if values look like centimeters (e.g., tens), convert to meters
        # heuristic: if |x| or |y| > 3.0, assume cm
        for o in msg.objects:
            x = float(o.x)
            y = float(o.y)
            if abs(x) > 3.0 or abs(y) > 3.0:
                x_m = x / 100.0
                y_m = y / 100.0
            else:
                x_m = x
                y_m = y

            d = math.sqrt(x_m*x_m + y_m*y_m)
            if d < best_d:
                best_d = d
                best = (x_m, y_m)

        if best is None:
            self.node.get_logger().warn('[SelectNearestTarget] no objects')
            self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
            return 'ng'

        ud.target_proj = TargetProj(x=best[0], y=best[1], dist_m=best_d)
        self.node.get_logger().info(f'[SelectNearestTarget] target_proj: x={best[0]:.3f}m y={best[1]:.3f}m dist={best_d:.3f}m')
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class RotateToFaceTargetRough(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok'], input_keys=['target_proj'], output_keys=['yaw_sum_deg'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        t: TargetProj = ud.target_proj
        # base_link: X right, Y forward. yaw needed to face the target is atan2(x, y).
        yaw_deg = math.degrees(math.atan2(t.x, t.y))
        speed = float(self.node.get_parameter('rotate_speed_mps').value)

        self.node.get_logger().info(f'[RotateToFaceTargetRough] rotate {yaw_deg:.2f} deg')
        self.node.rotate_deg(speed, yaw_deg)

        ud.yaw_sum_deg = float(yaw_deg)
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class DetectYFront(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'], output_keys=['yfront_msg'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        msg = self.node.wait_yfront(timeout_s=3.0)
        if msg is None:
            self.node.get_logger().warn('[DetectYFront] timeout or empty')
            self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
            return 'ng'
        ud.yfront_msg = msg
        self.node.get_logger().info(f'[DetectYFront] n={len(msg.objects)}')
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class ConfirmTargetByYMatch(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'],
                         input_keys=['yfront_msg', 'target_proj'],
                         output_keys=['target_yfront'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        msg: DetectedObjectArray = ud.yfront_msg
        proj: TargetProj = ud.target_proj
        thresh = float(self.node.get_parameter('y_match_thresh_m').value)

        best = None
        best_err = 1e9

        for o in msg.objects:
            # yfront node: x,y,z,width,height,depth are meters
            y = float(o.y)
            err = abs(y - proj.dist_m)  # use previous proj distance as reference
            if err < best_err:
                best_err = err
                best = o

        if best is None or best_err > thresh:
            self.node.get_logger().warn(f'[ConfirmTargetByYMatch] no match. best_err={best_err:.3f} (th={thresh:.3f})')
            self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
            return 'ng'

        ud.target_yfront = TargetYFront(
            x_m=float(best.x),
            y_m=float(best.y),
            z_m=float(best.z),
            width_m=float(best.width),
            height_m=float(best.height),
            depth_m=float(best.depth)
        )
        self.node.get_logger().info(f'[ConfirmTargetByYMatch] matched: x={best.x:.3f} y={best.y:.3f} z={best.z:.3f} w={best.width:.3f} h={best.height:.3f}')
        self.node.get_logger().info(
            f'[ConfirmTargetByYMatch] proj_dist={proj.dist_m:.3f} best_y={float(best.y):.3f} best_err={best_err:.3f} th={thresh:.3f}'
        )

        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class CenteringRotateClosedLoop(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'],
                         output_keys=['yaw_center_sum_deg', 'target_yfront_fixed'],
                         input_keys=['target_proj'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        xth = float(self.node.get_parameter('x_center_thresh_m').value)
        step = float(self.node.get_parameter('centering_step_deg').value)
        maxit = int(self.node.get_parameter('max_centering_iters').value)
        speed = float(self.node.get_parameter('rotate_speed_mps').value)
        wait_s = float(self.node.get_parameter('post_rotate_wait_s').value)

        yaw_sum = 0.0
        last_good = None

        for i in range(maxit):
            msg = self.node.wait_yfront(timeout_s=1.5)
            if msg is None or len(msg.objects) == 0:
                self.node.get_logger().warn('[Centering] no yfront detections')
                continue

            # choose object closest to center by |x|
            o = min(msg.objects, key=lambda a: abs(float(a.x)))
            x = float(o.x)

            last_good = TargetYFront(
                x_m=float(o.x), y_m=float(o.y), z_m=float(o.z),
                width_m=float(o.width), height_m=float(o.height), depth_m=float(o.depth)
            )

            self.node.get_logger().info(f'[Centering] iter={i} x={x:.3f}m')

            if abs(x) < xth:
                ud.yaw_center_sum_deg = yaw_sum
                ud.target_yfront_fixed = last_good
                self.node.get_logger().info(f'[Centering] centered. yaw_center_sum={yaw_sum:.2f}deg')
                self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
                return 'ok'

            # If object is to the right (x>0), rotate right by small deg (positive yaw)
            # base_link X right: to reduce x, rotate towards that side
            d_yaw = step if x > 0 else -step
            self.node.rotate_deg(speed, d_yaw)
            yaw_sum += d_yaw
            time.sleep(wait_s)

        self.node.get_logger().warn('[Centering] failed to center within max iterations')
        self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
        return 'ng'
    
class CenteringRotateAfterApproach(smach.State):
    """
    前進後に yfront を使って再センタリングするだけの最小State。
    - input_keys なし
    - output: yaw_center2_sum_deg（Unrotateで使うなら加算する）
    - output: target_yfront_fixed2（この時点のスナップショットが欲しければ）
    """
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'],
                         output_keys=['yaw_center2_sum_deg', 'target_yfront_fixed2'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')

        xth = float(self.node.get_parameter('x_center_thresh_m').value)
        step = float(self.node.get_parameter('centering_step_deg').value)
        maxit = int(self.node.get_parameter('max_centering_iters').value)
        speed = float(self.node.get_parameter('rotate_speed_mps').value)
        wait_s = float(self.node.get_parameter('post_rotate_wait_s').value)

        yaw_sum = 0.0
        last_good = None

        for i in range(maxit):
            msg = self.node.wait_yfront(timeout_s=1.5)
            if msg is None or len(msg.objects) == 0:
                self.node.get_logger().warn('[CenteringAfter] no yfront detections')
                continue

            o = min(msg.objects, key=lambda a: abs(float(a.x)))
            x = float(o.x)

            last_good = TargetYFront(
                x_m=float(o.x), y_m=float(o.y), z_m=float(o.z),
                width_m=float(o.width), height_m=float(o.height), depth_m=float(o.depth)
            )

            self.node.get_logger().info(f'[CenteringAfter] iter={i} x={x:.3f}m')

            if abs(x) < xth:
                ud.yaw_center2_sum_deg = yaw_sum
                ud.target_yfront_fixed2 = last_good
                self.node.get_logger().info(f'[CenteringAfter] centered. yaw_center2_sum={yaw_sum:.2f}deg')
                self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
                return 'ok'

            d_yaw = step if x > 0 else -step
            self.node.rotate_deg(speed, d_yaw)
            yaw_sum += d_yaw
            time.sleep(wait_s)

        self.node.get_logger().warn('[CenteringAfter] failed to center within max iterations')
        self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
        return 'ng'

    
class WaitYStable(smach.State):
    """
    yfront検出の (x,y) が「連続N回」安定したら ok を返すゲート。
    - yの変動が tol 以内
    - かつ |x| がしきい値以内（任意。不要なら外す）
    """
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        tol_y = float(self.node.get_parameter('y_stable_tol_m').value)
        need = int(self.node.get_parameter('y_stable_count').value)
        timeout = float(self.node.get_parameter('y_stable_timeout_s').value)
        sample_to = float(self.node.get_parameter('y_stable_sample_timeout_s').value)
        xth = float(self.node.get_parameter('x_stable_thresh_m').value)

        resend_on_lost = bool(self.node.get_parameter('arm_avoid_resend_on_lost').value)

        t0 = time.time()
        last_y = None
        stable = 0

        self.node.get_logger().info(
            f'[WaitYStable] start: tol_y={tol_y:.3f}m need={need} timeout={timeout:.1f}s xth={xth:.3f}m'
        )

        # ★入った瞬間に1回だけ退避（基本これで十分）
        self.node.arm_depth_avoid()
        time.sleep(0.05)

        while rclpy.ok() and (time.time() - t0) < timeout:
            msg = self.node.wait_yfront(timeout_s=sample_to)

            # 検出ロスト時だけ（必要なら）再送
            if msg is None or len(msg.objects) == 0:
                stable = 0
                last_y = None
                self.node.get_logger().warn('[WaitYStable] no yfront detections -> reset')

                if resend_on_lost:
                    self.node.get_logger().info('[WaitYStable] resend arm_depth_pose (lost detection)')
                    self.node.arm_depth_avoid()
                    time.sleep(0.05)

                continue

            o = min(msg.objects, key=lambda a: abs(float(a.x)))
            x = float(o.x)
            y = float(o.y)

            elapsed = time.time() - t0
            self.node.get_logger().info(
                f'[WaitYStable] t={elapsed:.2f}s x={x:.3f} y={y:.3f} stable={stable}/{need}'
            )

            if abs(x) > xth:
                stable = 0
                last_y = None
                self.node.get_logger().info(f'[WaitYStable] |x|={abs(x):.3f} > {xth:.3f} -> reset')
                continue

            if last_y is None:
                last_y = y
                stable = 1
            else:
                if abs(y - last_y) <= tol_y:
                    stable += 1
                else:
                    stable = 1
                last_y = y

            self.node.get_logger().info(f'[WaitYStable] x={x:.3f} y={y:.3f} stable={stable}/{need}')
            if stable >= need:
                self.node.get_logger().info('[WaitYStable] OK (stable)')
                self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
                return 'ok'

        self.node.get_logger().warn('[WaitYStable] NG (timeout)')
        self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
        return 'ng'




class MeasureAndFixGraspParams(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'],
                         input_keys=['target_yfront_fixed'],
                         output_keys=['grasp_z_m', 'fixed_width_m', 'fixed_height_m', 'target_now'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        t: TargetYFront = ud.target_yfront_fixed
        width_ok = float(self.node.get_parameter('width_ok_m').value)

        if t.width_m > width_ok:
            self.node.get_logger().warn(f'[Measure] width too large: {t.width_m:.3f}m > {width_ok:.3f}m')
            self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
            return 'ng'

        grasp_z = t.height_m / 2.0
        ud.grasp_z_m = float(grasp_z)
        ud.fixed_width_m = float(t.width_m)
        ud.fixed_height_m = float(t.height_m)
        ud.target_now = t  # freeze snapshot for approach calculation
        self.node.get_logger().info(f'[Measure] width={t.width_m:.3f}m height={t.height_m:.3f}m grasp_z={grasp_z:.3f}m')
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class ComputeReachAndApproach(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok', 'ng'],
                         input_keys=['grasp_z_m', 'target_now'],
                         output_keys=['advance_sum_m', 'target_arm_mm'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        # 前進中は必ずアームをカメラ退避姿勢に固定
        self.node.arm_depth_avoid()
        time.sleep(0.3)        
        grasp_z_m = float(ud.grasp_z_m)
        t: TargetYFront = ud.target_now

        arm_off = float(self.node.get_parameter('arm_base_offset_y_m').value)
        step_m = float(self.node.get_parameter('approach_step_m').value)
        margin_m = float(self.node.get_parameter('approach_final_margin_m').value)
        move_speed = float(self.node.get_parameter('move_speed_mps').value)

        # reach range at grasp_z
        z_mm = grasp_z_m * 1000.0

        # ★サーボ制限込み版 reachable を使う（xはセンタリング後なので0近似でOK）
        rmin, rmax = reachable_radius_range_mm(
            z_mm,
            r_scan_min=50.0, r_scan_max=450.0, r_step=1.0,
            x_mm=0.0
        )

        if rmin is None:
            self.node.get_logger().warn('[Reach] unreachable at this Z (servo-limited)')
            self.node.get_logger().warn(f'[{self.__class__.__name__}] EXIT -> ng')
            return 'ng'

        rmid_mm = 0.5 * (rmin + rmax)
        rmid_mm = clamp(rmid_mm, rmin, rmax)  # ★保険
        rmin_m, rmax_m, rmid_m = rmin/1000.0, rmax/1000.0, rmid_mm/1000.0

        # current object position in base_link:
        x_arm_m = t.x_m
        y_arm_m = t.y_m - arm_off

        # ★desiredは必ず [Rmin,Rmax] に収める
        desired_y_arm_m = clamp(rmid_m + margin_m, rmin_m, rmax_m)

        forward_needed_m = (y_arm_m - desired_y_arm_m)

        self.node.get_logger().info(
            f'[Reach] z={z_mm:.1f}mm Rmin={rmin:.1f} Rmax={rmax:.1f} Rmid={rmid_mm:.1f}mm '
            f'current y_arm={y_arm_m:.3f}m -> desired {desired_y_arm_m:.3f}m => forward {forward_needed_m:.3f}m'
        )

        if forward_needed_m < 0:
            # already closer than desired; do not go forward (avoid collision)
            forward_needed_m = 0.0



        # ---- cautious stepping (improved) ----
        avoid_on = bool(self.node.get_parameter('arm_avoid_during_approach').value)
        avoid_after = bool(self.node.get_parameter('arm_avoid_repeat_after_move').value)
        avoid_wait = float(self.node.get_parameter('arm_avoid_pub_wait_s').value)

        # 前進開始前に必ず退避（1回）
        if avoid_on:
            self.node.get_logger().info('[Approach] arm_depth_pose before approach')
            self.node.arm_depth_avoid()
            time.sleep(avoid_wait)

        # “予定距離 remaining” を固定で減らすのではなく、
        # 毎ステップ yfront を読んで remaining を再計算する。
        remaining = float(forward_needed_m)
        advance_sum = 0.0

        # yfront が追従しているかの監視（動いてないのにadvanceだけ増える事故防止）
        y_prev = None
        no_change_count = 0
        NO_CHANGE_MAX = 3            # 3回連続で変化小さいなら疑う
        Y_CHANGE_EPS = 0.005         # 5mm 以内は“変化なし”扱い

        # ループの上限（無限ループ防止）
        MAX_STEPS = int(max(1, math.ceil((abs(forward_needed_m) / max(step_m, 1e-6)) * 4.0)))

        for k in range(MAX_STEPS):
            if remaining <= 1e-4:
                break

            d = min(step_m, remaining)
            self.node.get_logger().info(
                f'[Approach] step#{k} d={d:.3f} remaining={remaining:.3f} advance_sum={advance_sum:.3f}'
            )

            # 毎ステップ「前進前」に退避
            if avoid_on:
                self.node.arm_depth_avoid()
                time.sleep(avoid_wait)

            # 前進
            self.node.move_straight_m(move_speed, d)

            # （任意）前進後にも退避
            if avoid_on and avoid_after:
                self.node.arm_depth_avoid()
                time.sleep(avoid_wait)

            advance_sum += d

            # ---- yfrontで現在距離を再計算 ----
            samples = int(self.node.get_parameter('yfront_median_samples').value)
            win = float(self.node.get_parameter('yfront_median_window_s').value)

            y_now = self.node.wait_yfront_median_y(timeout_s=win, samples=samples)
            if y_now is None:
                remaining = max(0.0, remaining - d)
                self.node.get_logger().warn('[Approach] yfront unavailable -> fallback remaining update')
                continue

            y_arm_now = y_now - arm_off

            # 追従チェック（yが変わってないのにadvanceだけ増えてないか）
            if y_prev is not None and abs(y_arm_now - y_prev) <= Y_CHANGE_EPS:
                no_change_count += 1
            else:
                no_change_count = 0
            y_prev = y_arm_now


            # “今どれだけ前進が必要か” を再計算
            remaining = max(0.0, y_arm_now - desired_y_arm_m)

            self.node.get_logger().info(
                f'[Approach] yfront: y={y_now:.3f} -> y_arm_now={y_arm_now:.3f} '
                f'desired={desired_y_arm_m:.3f} => remaining={remaining:.3f} (no_change={no_change_count})'
            )

            # もし yfront が全然変わらないなら止める（センサ追従してない/車輪が滑ってる等）
            if no_change_count >= NO_CHANGE_MAX:
                self.node.get_logger().warn(
                    f'[Approach] yfront not changing (<= {Y_CHANGE_EPS:.3f}m) for {NO_CHANGE_MAX} steps -> stop'
                )
                break


        ud.advance_sum_m = float(advance_sum)

        # ---- after approach: decide final y_arm for arm target ----
        y_arm_final = desired_y_arm_m
        msg = self.node.wait_yfront(timeout_s=1.0)

        if msg is not None and len(msg.objects) > 0:
            o = min(msg.objects, key=lambda a: abs(float(a.x)))
            y_arm_meas = float(o.y) - arm_off

            # まだ遠い（rmaxより遠い）なら、rmaxに入るまで追加前進する
            if y_arm_meas > (rmax_m + 0.005):  # 5mmの余裕
                self.node.get_logger().warn(
                    f'[Reach] still too far: y_arm_meas={y_arm_meas:.3f} > rmax={rmax_m:.3f} -> extra approach'
                )

                extra_remaining = y_arm_meas - rmax_m
                extra_steps = int(max(1, math.ceil(extra_remaining / max(step_m, 1e-6))))
                extra_steps = min(extra_steps, 10)  # 念のため上限

                for kk in range(extra_steps):
                    d2 = min(step_m, extra_remaining)

                    if avoid_on:
                        self.node.arm_depth_avoid()
                        time.sleep(avoid_wait)

                    self.node.move_straight_m(move_speed, d2)

                    if avoid_on and avoid_after:
                        self.node.arm_depth_avoid()
                        time.sleep(avoid_wait)

                    advance_sum += d2
                    ud.advance_sum_m = float(advance_sum)

                    msg2 = self.node.wait_yfront(timeout_s=1.0)
                    if msg2 is None or len(msg2.objects) == 0:
                        extra_remaining = max(0.0, extra_remaining - d2)
                        self.node.get_logger().warn('[Reach] extra: yfront unavailable -> fallback')
                        continue

                    o2 = min(msg2.objects, key=lambda a: abs(float(a.x)))
                    y_arm_meas2 = float(o2.y) - arm_off
                    extra_remaining = max(0.0, y_arm_meas2 - rmax_m)

                    self.node.get_logger().info(
                        f'[Reach] extra#{kk}: y_arm_meas={y_arm_meas2:.3f} rmax={rmax_m:.3f} '
                        f'extra_remaining={extra_remaining:.3f}'
                    )

                    if extra_remaining <= 1e-4:
                        break

                # 追加前進後の最終測定で決める
                msg = self.node.wait_yfront(timeout_s=1.0)
                if msg is not None and len(msg.objects) > 0:
                    o = min(msg.objects, key=lambda a: abs(float(a.x)))
                    y_arm_meas = float(o.y) - arm_off

            # 最終的に [rmin, rmax] にクランプ
            y_arm_final = clamp(y_arm_meas, rmin_m, rmax_m)
            self.node.get_logger().info(
                f'[Reach] final y_arm from yfront={y_arm_meas:.3f} -> clamped {y_arm_final:.3f}'
            )
        else:
            self.node.get_logger().warn('[Reach] final yfront unavailable -> use desired_y_arm_m')
            y_arm_final = clamp(desired_y_arm_m, rmin_m, rmax_m)


        # target for arm (mm, relative to arm base)
        x_mm = int(round(x_arm_m * 1000.0))
        y_mm = int(round(y_arm_final * 1000.0))
        z_mm_i = int(round(z_mm))
        ud.target_arm_mm = (x_mm, y_mm, z_mm_i)

        self.node.get_logger().info(f'[Approach] advance_sum={advance_sum:.3f}m -> arm target(mm)=({x_mm},{y_mm},{z_mm_i})')

        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class Grasp(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok'], input_keys=['target_arm_mm'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        x_mm, y_mm, z_mm = ud.target_arm_mm

        msg = Int32MultiArray()
        msg.data = [int(x_mm), int(y_mm), int(z_mm), 0]  # 0: catch
        self.node.get_logger().info(f'[Grasp] send catch: {msg.data}')
        self.node.pub_arm_req.publish(msg)

        # arm side is sequential; give time
        time.sleep(6.0)
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'


class Backtrack(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok'], input_keys=['advance_sum_m'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        dist = float(ud.advance_sum_m)
        speed = float(self.node.get_parameter('move_speed_mps').value)
        self.node.get_logger().info(f'[Backtrack] back {dist:.3f}m')
        if dist > 1e-6:
            self.node.move_straight_m(speed, -dist)
        else:
            self.node.get_logger().info('[Backtrack] dist too small -> skip')
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'



class UnrotateToInitial(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok'], input_keys=['yaw_sum_deg', 'yaw_center_sum_deg', 'yaw_center2_sum_deg'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        yaw1 = float(ud.yaw_sum_deg)
        yaw2 = float(ud.yaw_center_sum_deg)
        yaw3 = float(ud.yaw_center2_sum_deg)
        total = yaw1 + yaw2 + yaw3
        speed = float(self.node.get_parameter('rotate_speed_mps').value)
        self.node.get_logger().info(f'[Unrotate] undo total yaw {total:.2f}deg')
        if abs(total) > 1e-6:
            self.node.rotate_deg(speed, -total)
        else:
            self.node.get_logger().info('[Unrotate] total yaw small -> skip')
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'



class Release(smach.State):
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok'])

        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        msg = Int32MultiArray()
        # release position is handled inside braccio node by other topics too,
        # but simplest is to publish "release" with dummy xyz (ignored by that branch if implemented),
        # HOWEVER your braccio_ik_solver expects [x,y,z, action] and uses xyz.
        # So we release at current grasp target (safe) with action=1.
        # If you want a dedicated release zone, switch to arm_release_zone topic.
        x_mm = int(0)
        y_mm = int(150)  # small forward
        z_mm = int(80)   # safe height
        msg.data = [x_mm, y_mm, z_mm, 1]  # 1: release
        self.node.get_logger().info(f'[Release] send release: {msg.data}')
        self.node.pub_arm_req.publish(msg)

        time.sleep(4.0)
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'
    
class WaitBaseSettle(smach.State):
    """ベースが完全停止するのを待つ（時間推定制御のズレ吸収）"""
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        t = float(self.node.get_parameter('base_settle_wait_s').value)
        self.node.get_logger().info(f'[WaitBaseSettle] sleep {t:.2f}s')
        time.sleep(t)
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'
    
class ArmHomeBeforeGrasp(smach.State):
    """把持直前のみ HOME に移行"""
    def __init__(self, node: SmachCommander):
        super().__init__(outcomes=['ok'])
        self.node = node

    def execute(self, ud):
        self.node.get_logger().info(f'[{self.__class__.__name__}] ENTER')
        self.node.get_logger().info('[ArmHomeBeforeGrasp] -> arm_home_pose (just before grasp)')
        self.node.arm_go_home()
        time.sleep(float(self.node.get_parameter('arm_home_wait_s').value))
        self.node.get_logger().info(f'[{self.__class__.__name__}] EXIT -> ok')
        return 'ok'



# -------------------------
# Build State Machine
# -------------------------
def build_sm(node: SmachCommander):
    sm = smach.StateMachine(outcomes=['DONE', 'FAILED'])
    sm.userdata.yaw_sum_deg = 0.0
    sm.userdata.yaw_center_sum_deg = 0.0
    sm.userdata.advance_sum_m = 0.0
    sm.userdata.yaw_center2_sum_deg = 0.0
    sm.userdata.target_yfront_fixed2 = None

    cam_h_search = float(node.get_parameter('cam_height_search_mm').value)
    cam_h_app = float(node.get_parameter('cam_height_approach_mm').value)
    pitch_search = float(node.get_parameter('pitch_search_deg').value)
    pitch_app = float(node.get_parameter('pitch_approach_deg').value)

    with sm:
        smach.StateMachine.add('ARM_AVOID_BEFORE_45',
                               ArmDepthAvoidPose(node, wait_s=2.0),
                              transitions={'ok': 'SET_POSE_45'})

        smach.StateMachine.add('SET_POSE_45',
                               SetCameraPose(node, cam_h_search, pitch_search),
                               transitions={'ok': 'DETECT_PROJ', 'ng': 'FAILED'})

        smach.StateMachine.add('DETECT_PROJ',
                               DetectProjective(node),
                               transitions={'ok': 'SELECT_NEAREST', 'ng': 'FAILED'})

        smach.StateMachine.add('SELECT_NEAREST',
                               SelectNearestTarget(node),
                               transitions={'ok': 'ROTATE_ROUGH', 'ng': 'FAILED'})

        smach.StateMachine.add('ROTATE_ROUGH',
                               RotateToFaceTargetRough(node),
                               transitions={'ok': 'ARM_AVOID_BEFORE_20'})
        
        smach.StateMachine.add('ARM_AVOID_BEFORE_20',
                               ArmDepthAvoidPose(node, wait_s=2.0),
                               transitions={'ok': 'SET_POSE_20'})

        smach.StateMachine.add('SET_POSE_20',
                               SetCameraPose(node, cam_h_app, pitch_app),
                               transitions={'ok': 'DETECT_YFRONT', 'ng': 'FAILED'})

        smach.StateMachine.add('DETECT_YFRONT',
                               DetectYFront(node),
                               transitions={'ok': 'CONFIRM_TARGET', 'ng': 'FAILED'})

        smach.StateMachine.add('CONFIRM_TARGET',
                               ConfirmTargetByYMatch(node),
                               transitions={'ok': 'CENTERING', 'ng': 'FAILED'})

        smach.StateMachine.add('CENTERING',
                               CenteringRotateClosedLoop(node),
                               transitions={'ok': 'MEASURE_FIX', 'ng': 'FAILED'})

        smach.StateMachine.add('MEASURE_FIX',
                               MeasureAndFixGraspParams(node),
                               transitions={'ok': 'REACH_APPROACH', 'ng': 'FAILED'})

        smach.StateMachine.add('REACH_APPROACH',
                               ComputeReachAndApproach(node),
                               transitions={'ok': 'WAIT_BASE_SETTLE', 'ng': 'FAILED'})
        
        smach.StateMachine.add('WAIT_BASE_SETTLE',
                            WaitBaseSettle(node),
                            transitions={'ok': 'CENTERING_AFTER_APPROACH'})

        smach.StateMachine.add('CENTERING_AFTER_APPROACH',
                            CenteringRotateAfterApproach(node),
                            transitions={'ok': 'WAIT_Y_STABLE',
                                            'ng': 'FAILED'})

        

        smach.StateMachine.add('WAIT_Y_STABLE',
                               WaitYStable(node),
                               transitions={'ok': 'ARM_HOME_JUST_BEFORE_GRASP',
                                            'ng': 'FAILED'})

        smach.StateMachine.add('ARM_HOME_JUST_BEFORE_GRASP',
                               ArmHomeBeforeGrasp(node),
                               transitions={'ok': 'GRASP'})

        smach.StateMachine.add('GRASP',
                               Grasp(node),
                               transitions={'ok': 'BACKTRACK'})

        smach.StateMachine.add('BACKTRACK',
                               Backtrack(node),
                               transitions={'ok': 'UNROTATE'})

        smach.StateMachine.add('UNROTATE',
                               UnrotateToInitial(node),
                               transitions={'ok': 'RELEASE'})

        smach.StateMachine.add('RELEASE',
                               Release(node),
                               transitions={'ok': 'DONE'})

    return sm


# def main(args=None):
#     rclpy.init(args=args)
#     node = SmachCommander()

#     sm = build_sm(node)

#     node.get_logger().info('=== SMACH fetch-and-carry start ===')
#     outcome = sm.execute()
#     node.get_logger().info(f'=== SMACH finished: {outcome} ===')

#     node.destroy_node()
#     rclpy.shutdown()

def main(args=None):
    import sys
    rclpy.init(args=args)

    # ===== reachability debug mode (NO SmachCommander, NO DXL wait) =====
    if '--reach_debug' in sys.argv:
        node = Node('reach_debug')
        node.get_logger().info('=== REACH DEBUG MODE (no SMACH, no DXL) ===')

        for z_mm in [80, 100, 111, 120, 130, 150]:
            rmin, rmax = reachable_radius_range_mm(
                float(z_mm),
                r_scan_min=50.0, r_scan_max=450.0, r_step=1.0,
                x_mm=0.0
            )
            node.get_logger().info(f'[ReachDBG] z={z_mm:.1f}mm -> Rmin={rmin} Rmax={rmax}')

        node.get_logger().info('=== REACH DEBUG DONE ===')
        node.destroy_node()
        rclpy.shutdown()
        return

    # ===== normal run =====
    node = SmachCommander()
    sm = build_sm(node)

    node.get_logger().info('=== SMACH fetch-and-carry start ===')
    outcome = sm.execute()
    node.get_logger().info(f'=== SMACH finished: {outcome} ===')

    node.destroy_node()
    rclpy.shutdown()




if __name__ == '__main__':
    main()

# if __name__ == '__main__':
#     import sys
#     if '--reach_debug' in sys.argv:
#         for z_mm in [111]:
#             rmin, rmax = reachable_radius_range_mm(z_mm, x_mm=0.0)
#             print(f'z={z_mm} -> rmin={rmin}, rmax={rmax}')
#         sys.exit(0)
#     main()
