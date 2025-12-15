#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Braccio アーム可達範囲のインタラクティブ断面ビューア

・事前に 3D グリッド上の可達点 (x,y,z) をサンプリング
・スライダーで
    z0: XY 平面の高さ
    x0: YZ 平面の左右位置
  を動かすと、その場で XY / YZ の断面を更新表示
"""

import math
from typing import List, Tuple

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider

# ─────────────────────────────────────
# アーム寸法（braccio_ik_solver.py と同じ）
# ─────────────────────────────────────
L0 = 71.5
L1 = 125.0
L2 = 125.0
L3 = 60.0 + 132.0

# ─────────────────────────────────────
# IK ソルバ（元ロジック準拠）
# ─────────────────────────────────────
def _sat(x, lo, hi): return lo if x < lo else hi if x > hi else x

def move_to_position_cart(x, y, z,
                          alpha_deg: float = 0.0,
                          lengths=None,
                          prefer_elbow_down: bool = True) -> List[float]:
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
        raise ValueError("Unreachable")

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
        for p in sol:
            if p < 0 or p > math.pi:
                pen += 10.0
        elbow_pref = abs(p2) if prefer_elbow_down else abs(p2 - math.pi/2)
        return pen + elbow_pref

    p1, p2, p3 = min(cand, key=score)

    shoulder = math.degrees(p1)
    elbow = math.degrees(p2)
    wrist = math.degrees(p3)

    return [round(theta_base), round(shoulder), round(elbow), round(wrist)]

# ─────────────────────────────────────
# サーボ変換（0〜180°チェック）
# ─────────────────────────────────────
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
    servo_elbow = 90 + el
    servo_wrist = 90 + wr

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
# 3D 可達点の事前サンプリング
# ─────────────────────────────────────
def sample_reachable_points():
    """
    グリッド上で可達点 (x,y,z) を全部サンプリングして保持しておく。
    スライダー操作時はこの中からスライスを切り出すだけなので高速。
    """
    xs, ys, zs = [], [], []

    # サンプリング範囲（必要ならここを調整）
    x_min, x_max, x_step = -450, 450, 20   # 左右 [mm]
    y_min, y_max, y_step =  -50, 450, 20   # 前後 [mm]
    z_min, z_max, z_step =    0, 400, 20   # 高さ [mm]

    alpha_deg = 0.0

    for x in range(x_min, x_max + 1, x_step):
        for y in range(y_min, y_max + 1, y_step):
            for z in range(z_min, z_max + 1, z_step):
                if is_reachable(x, y, z, alpha_deg):
                    xs.append(x)
                    ys.append(y)
                    zs.append(z)

    return np.array(xs), np.array(ys), np.array(zs), x_step, z_step

# ─────────────────────────────────────
# メイン（インタラクティブ表示）
# ─────────────────────────────────────
def main():
    print("3D 可達点をサンプリング中...")
    xs, ys, zs, dx, dz = sample_reachable_points()
    print(f"サンプル可達点数: {len(xs)}")

    # 初期値
    z0_init = 150.0
    x0_init = 0.0

    # 図と axes のレイアウト
    plt.close("all")
    fig = plt.figure(figsize=(10, 8))

    # 上段：XY, YZ
    ax_xy = fig.add_subplot(2, 2, 1)
    ax_yz = fig.add_subplot(2, 2, 2)

    # 下段：スライダー領域
    slider_ax_z = fig.add_subplot(2, 2, 3)
    slider_ax_x = fig.add_subplot(2, 2, 4)

    # スライス選択の閾値（どのくらいの厚みをスライスとみなすか）
    # dx, dz を使って 1 グリッドぶんくらいを許容
    slab_thickness_z = dz * 0.6
    slab_thickness_x = dx * 0.6

    # 初期スライス
    def slice_xy(z0):
        mask = np.abs(zs - z0) <= slab_thickness_z
        return xs[mask], ys[mask]

    def slice_yz(x0):
        mask = np.abs(xs - x0) <= slab_thickness_x
        return ys[mask], zs[mask]

    xs_xy, ys_xy = slice_xy(z0_init)
    ys_yz, zs_yz = slice_yz(x0_init)

    # XY 平面プロット
    sc_xy = ax_xy.scatter(xs_xy, ys_xy, s=5)
    ax_xy.set_title(f"XY slice (z ≈ {z0_init:.0f} mm)")
    ax_xy.set_xlabel("X [mm]")
    ax_xy.set_ylabel("Y [mm]")
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.axhline(0, linewidth=0.5)
    ax_xy.axvline(0, linewidth=0.5)
    ax_xy.set_xlim(-500, 500)
    ax_xy.set_ylim(-100, 500)

    # YZ 平面プロット
    sc_yz = ax_yz.scatter(ys_yz, zs_yz, s=5)
    ax_yz.set_title(f"YZ slice (x ≈ {x0_init:.0f} mm)")
    ax_yz.set_xlabel("Y [mm]")
    ax_yz.set_ylabel("Z [mm]")
    ax_yz.set_aspect("equal", adjustable="box")
    ax_yz.axhline(0, linewidth=0.5)
    ax_yz.axvline(0, linewidth=0.5)
    ax_yz.set_xlim(-100, 500)
    ax_yz.set_ylim(0, 450)

    # スライダー（Z用, X用）
    plt.subplots_adjust(left=0.1, right=0.95, top=0.93, bottom=0.15, hspace=0.4)

    slider_ax_z.set_title("z0 (XY slice height)")
    slider_ax_x.set_title("x0 (YZ slice lateral)")

    slider_z = Slider(
        ax=slider_ax_z,
        label="z0 [mm]",
        valmin=0,
        valmax=400,
        valinit=z0_init,
        valstep=5,
    )

    slider_x = Slider(
        ax=slider_ax_x,
        label="x0 [mm]",
        valmin=-450,
        valmax=450,
        valinit=x0_init,
        valstep=5,
    )

    # 更新関数
    def update_z(val):
        z0 = slider_z.val
        xs_xy_new, ys_xy_new = slice_xy(z0)
        if len(xs_xy_new) == 0:
            sc_xy.set_offsets(np.empty((0, 2)))
        else:
            sc_xy.set_offsets(np.c_[xs_xy_new, ys_xy_new])
        ax_xy.set_title(f"XY slice (z ≈ {z0:.0f} mm)")
        fig.canvas.draw_idle()

    def update_x(val):
        x0 = slider_x.val
        ys_yz_new, zs_yz_new = slice_yz(x0)
        if len(ys_yz_new) == 0:
            sc_yz.set_offsets(np.empty((0, 2)))
        else:
            sc_yz.set_offsets(np.c_[ys_yz_new, zs_yz_new])
        ax_yz.set_title(f"YZ slice (x ≈ {x0:.0f} mm)")
        fig.canvas.draw_idle()

    slider_z.on_changed(update_z)
    slider_x.on_changed(update_x)

    plt.suptitle("Braccio Reachable Workspace Slices (interactive)")
    plt.show()


if __name__ == "__main__":
    main()
