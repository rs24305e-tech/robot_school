#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Braccio アーム XY可達ヒートマップ + クリックでアームを動かすツール

・z=z0 のときの可達領域をヒートマップ表示
・ヒートマップ上をクリックすると、その (x,y,z0) を
  /arm_move_request (Int32MultiArray: [x,y,z,action]) に publish する
"""

import math
from typing import List

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

# ─────────────────────────────────────
# アーム寸法（IK と一致させる）
# ─────────────────────────────────────
L0 = 71.5
L1 = 125.0
L2 = 125.0
L3 = 60.0 + 132.0

# ─────────────────────────────────────
# IK & サーボ可達判定（あなたのロジック準拠）
# ─────────────────────────────────────
def _sat(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

def move_to_position_cart(
    x: float,
    y: float,
    z: float,
    alpha_deg: float = 0.0,
    lengths=None,
    prefer_elbow_down: bool = True
) -> List[float]:
    if lengths is None:
        l0, l1, l2, l3 = L0, L1, L2, L3
    else:
        l0, l1, l2, l3 = lengths

    theta_base = math.degrees(math.atan2(x, y))
    X = math.sqrt(x*x + y*y)
    Y = z - l0

    alpha = math.radians(alpha_deg)
    A = X - l3 * math.cos(alpha)
    B = Y - l3 * math.sin(alpha)
    D = math.sqrt(A*A + B*B)

    if D > (l1 + l2) or D < abs(l1 - l2):
        raise ValueError("Unreachable geometry")

    C = (A*A + B*B + l1*l1 - l2*l2) / (2*l1)
    gamma = math.atan2(B, A)
    inner = _sat(C / max(D, 1e-9), -1.0, 1.0)

    phi1_a = gamma + math.acos(inner)
    phi1_b = gamma - math.acos(inner)

    def solve(phi1):
        phi2 = math.atan2(
            B - l1*math.sin(phi1),
            A - l1*math.cos(phi1)
        ) - phi1
        phi3 = math.radians(alpha_deg) - phi1 - phi2
        return phi1, phi2, phi3

    cand = [solve(phi1_a), solve(phi1_b)]

    def score(sol):
        p1, p2, p3 = sol
        pen = 0.0
        for p in (p1, p2, p3):
            if p < 0 or p > math.pi:
                pen += 10.0
        elbow_pref = abs(p2) if prefer_elbow_down else abs(p2 - math.pi/2)
        return pen + elbow_pref

    p1, p2, p3 = min(cand, key=score)

    shoulder = math.degrees(p1)
    elbow    = math.degrees(p2)
    wrist    = math.degrees(p3)

    return [round(theta_base), round(shoulder), round(elbow), round(wrist)]

def _fold0_180(a: float) -> float:
    a = a % 360.0
    return 360.0 - a if a > 180.0 else a

def ik_to_servo_angles_or_none(
    ik4: List[float],
    wrist_rot: float = 90.0,
    gripper: float = 73.0,
    base_mode: str = "invert",
):
    base, sh, el, wr = ik4
    tb = _fold0_180(base)

    if base_mode == "invert":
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

def is_reachable(x: float, y: float, z: float, alpha_deg: float = 0.0) -> bool:
    try:
        ik_angles = move_to_position_cart(x, y, z, alpha_deg)
    except ValueError:
        return False
    servo = ik_to_servo_angles_or_none(ik_angles)
    return servo is not None

# ─────────────────────────────────────
# XY 平面の可達マップ
# ─────────────────────────────────────
def compute_xy_reachability(z0: float):
    x_min, x_max, dx = -450.0, 450.0, 2.0
    y_min, y_max, dy =  -50.0, 450.0, 2.0


    xs = np.arange(x_min, x_max + dx, dx)
    ys = np.arange(y_min, y_max + dy, dy)
    X_grid, Y_grid = np.meshgrid(xs, ys)
    R = np.zeros_like(X_grid, dtype=float)

    alpha_deg = 0.0

    Ny, Nx = X_grid.shape
    for i in range(Ny):
        for j in range(Nx):
            x = X_grid[i, j]
            y = Y_grid[i, j]
            R[i, j] = 1.0 if is_reachable(x, y, z0, alpha_deg) else 0.0

    return X_grid, Y_grid, R

def reachable_radius_range_1d(z0: float, r_min=0.0, r_max=450.0, dr=1.0):
    """
    x=0 上で y=R をスキャンして、可達な R の [Rmin, Rmax] を返す
    （is_reachable をそのまま使う）
    """
    rmin = None
    rmax = None
    R = r_min
    while R <= r_max + 1e-9:
        ok = is_reachable(0.0, float(R), float(z0), alpha_deg=0.0)
        if ok:
            if rmin is None:
                rmin = float(R)
            rmax = float(R)
        R += dr
    if rmin is None:
        return None, None
    return rmin, rmax


# ─────────────────────────────────────
# ROS2 ノード
# ─────────────────────────────────────
class ArmClickPublisher(Node):
    def __init__(self):
        super().__init__("arm_click_publisher")
        # self.pub = self.create_publisher(Int32MultiArray, "arm_pose_test", 10)
        self.pub = self.create_publisher(Int32MultiArray, "arm_move_request", 10)

    def send_goal(self, x_mm: int, y_mm: int, z_mm: int, action: int = 0):
        msg = Int32MultiArray()
        msg.data = [x_mm, y_mm, z_mm, action]
        self.get_logger().info(
            f"Publish /arm_move_request: x={x_mm}, y={y_mm}, z={z_mm}, action={action}"
        )
        self.pub.publish(msg)

# ─────────────────────────────────────
# メイン
# ─────────────────────────────────────
def main():
    # 高さを指定
    line = input("クリック平面の高さ z0 [mm]（例: 150）> ").strip()
    try:
        z0 = float(line) if line else 150.0
    except ValueError:
        print("数値で解釈できなかったので z0=150mm とします。")
        z0 = 150.0

    line2 = input("確認したい x [mm]（例: 0, 50, -30）> ").strip()
    try:
        x_query = float(line2) if line2 else 0.0
    except ValueError:
        print("数値で解釈できなかったので x=0mm とします。")
        x_query = 0.0


    print(f"z0 = {z0:.1f} mm で可達ヒートマップを計算中...")

    # ---- Rmin/Rmax/Rmid を 1D スキャンで計算（x=0上）----
    rmin, rmax = reachable_radius_range_1d(z0, r_min=0.0, r_max=450.0, dr=1.0)
    if rmin is None:
        print("[WARN] この z では可達半径が見つかりませんでした。")
        rmid = None
    else:
        rmid = 0.5 * (rmin + rmax)
        print(f"[RANGE] z={z0:.1f}mm -> Rmin={rmin:.1f} Rmax={rmax:.1f} Rmid={rmid:.1f}")


    # ROS2 初期化 & ノード作成
    rclpy.init()
    node = ArmClickPublisher()

    # ヒートマップ描画
    fig, ax = plt.subplots(figsize=(6, 6))
    plt.subplots_adjust(bottom=0.25)  # スライダー2本分の余白

    # 初期計算
    X, Y, R = compute_xy_reachability(z0)

    x_min, x_max = X[0, 0], X[0, -1]
    y_min, y_max = Y[0, 0], Y[-1, 0]

    img = ax.imshow(
        R,
        origin="lower",
        extent=[x_min, x_max, y_min, y_max],
        interpolation="nearest",
        aspect="equal"
    )

    ax.set_xlabel("X [mm] (左右)")
    ax.set_ylabel("Y [mm] (前後)")
    ax.axhline(0, linewidth=0.5)
    ax.axvline(0, linewidth=0.5)

    fig.colorbar(img, ax=ax, label="Reachable")

    # ---- 初期 x_query（入力値 or 0）----
    # ここは main() 冒頭で x_query を input している想定
    xq0 = float(x_query)

    # ---- そのzでの Rmin/Rmax/Rmid を計算 ----
    def calc_rmid(z_mm: float):
        rmin, rmax = reachable_radius_range_1d(z_mm, r_min=0.0, r_max=450.0, dr=1.0)
        if rmin is None:
            return None, None, None
        return rmin, rmax, 0.5 * (rmin + rmax)

    rmin, rmax, rmid = calc_rmid(z0)

    # ---- overlay（縦線・青点・原点からの線）を作成（更新対象）----
    vline = ax.axvline(xq0, linewidth=1.0, linestyle="--")
    point, = ax.plot([], [], marker="o", linestyle="None")          # 青点
    seg,   = ax.plot([], [], linewidth=1.5)                         # 原点→青点の線分

    def y_mid_from_rmid(x_mm: float, rmid_mm: float):
        if rmid_mm is None:
            return None
        if abs(x_mm) > rmid_mm:
            return None
        return math.sqrt(max(0.0, rmid_mm*rmid_mm - x_mm*x_mm))

    def refresh_all(xq: float, z_mm: float, redraw_heatmap: bool):
        nonlocal X, Y, R, rmin, rmax, rmid

        # zが変わるなら、Rmin/Rmax/Rmidを更新
        rmin, rmax, rmid = calc_rmid(z_mm)

        # ヒートマップも更新（重い：必要に応じてOFFにできる）
        if redraw_heatmap:
            X, Y, R = compute_xy_reachability(z_mm)
            img.set_data(R)
            ax.set_title("")  # 後で更新

        # 縦線
        vline.set_xdata([xq, xq])

        # 青点（Rmid円とxの交点）
        ymid = y_mid_from_rmid(xq, rmid)

        if (rmid is None) or (ymid is None):
            point.set_data([], [])
            seg.set_data([], [])
            ax.set_title(f"Reachable XY | z={z_mm:.1f}mm | Rmid: none | x={xq:.1f} -> y_mid: none")
            fig.canvas.draw_idle()
            return

        # 青色の点にしたいのでここで色指定
        point.set_color("blue")
        point.set_data([xq], [ymid])

        # 原点(0,0) → (xq, ymid) の線分
        seg.set_data([0.0, xq], [0.0, ymid])

        # その点が本当に可達か（表示だけ）
        ok = is_reachable(float(xq), float(ymid), float(z_mm), alpha_deg=0.0)
        tag = "OK" if ok else "NG"

        ax.set_title(
            f"Reachable XY | z={z_mm:.1f}mm | Rmin={rmin:.1f} Rmax={rmax:.1f} Rmid={rmid:.1f} | "
            f"x={xq:.1f} -> y_mid={ymid:.1f} [{tag}]"
        )
        fig.canvas.draw_idle()

    # 初回反映（ヒートマップあり）
    refresh_all(xq0, z0, redraw_heatmap=False)

    # ---- スライダー：x_query ----
    ax_sx = fig.add_axes([0.15, 0.12, 0.7, 0.03])
    slider_x = Slider(
        ax=ax_sx, label="x_query [mm]",
        valmin=float(x_min), valmax=float(x_max),
        valinit=xq0, valstep=1.0
    )

    # ---- スライダー：z ----
    ax_sz = fig.add_axes([0.15, 0.06, 0.7, 0.03])
    slider_z = Slider(
        ax=ax_sz, label="z [mm]",
        valmin=50.0, valmax=200.0,      # 必要なら範囲変更
        valinit=float(z0), valstep=1.0
    )

    def on_slider_x(val):
        refresh_all(float(val), float(slider_z.val), redraw_heatmap=False)

    def on_slider_z(val):
        nonlocal z0
        z0 = float(val)
        refresh_all(float(slider_x.val), float(val), redraw_heatmap=True)


    slider_x.on_changed(on_slider_x)
    slider_z.on_changed(on_slider_z)

    # クリックイベントハンドラ
    def onclick(event):
        # キャンバス外 or 軸外は無視
        if event.inaxes != ax:
            return
        if event.xdata is None or event.ydata is None:
            return

        x = event.xdata
        y = event.ydata
        z = float(slider_z.val)

        # とりあえず mm 単位をそのまま整数に
        xi = int(round(x))
        yi = int(round(y))
        zi = int(round(z))

        # 念のため reachable 再チェック
        if not is_reachable(xi, yi, zi, alpha_deg=0.0):
            print(f"[UNREACHABLE] x={xi}, y={yi}, z={zi}")
            return

        print(f"[CLICK] x={xi}, y={yi}, z={zi}  → /arm_pose_testに送信")
        # action: 0=catch にしておく（必要なら UI で変えられるように拡張）
        node.send_goal(xi, yi, zi)

        # print(f"[CLICK] x={xi}, y={yi}, z={zi}  → /arm_pose_testに送信")
        # # action: 0=catch にしておく（必要なら UI で変えられるように拡張）
        # node.send_goal(xi, yi, zi, action = 0)

    cid = fig.canvas.mpl_connect("button_press_event", onclick)

    try:
        plt.show()
    finally:
        # ウィンドウを閉じたら ROS2 シャットダウン
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
