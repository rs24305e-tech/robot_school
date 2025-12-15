#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Braccio アームの 3D 可達領域 + アーム可視化インタラクティブビューア

・元の IK ソルバと同じ計算＆リンク長
・サーボ角 0〜180° の範囲に収まる点のみ「可達」とみなす
・3D 散布図で可達点を表示しつつ
  スライダーで指定したターゲット (x,y,z) に対するアーム姿勢を表示
"""

import math
from typing import List, Tuple

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

# ─────────────────────────────────────
# アーム寸法（braccio_ik_solver.py と合わせる）
# ─────────────────────────────────────
L0 = 71.5
L1 = 125.0
L2 = 125.0
L3 = 60.0 + 132.0

# ─────────────────────────────────────
# IK ソルバ（元ロジック準拠）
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
    """
    3D 目標 (x,y,z) → ベース回転で平面化 → 3リンク IK 解を求める。
    戻り値は [base, shoulder, elbow, wrist] (deg)
    """
    if lengths is None:
        l0, l1, l2, l3 = L0, L1, L2, L3
    else:
        l0, l1, l2, l3 = lengths

    # 3D → 平面
    theta_base = math.degrees(math.atan2(x, y))  # [-180,180]
    X = math.sqrt(x * x + y * y)
    Y = z - l0

    # 手先姿勢（平面内角）
    alpha = math.radians(alpha_deg)
    A = X - l3 * math.cos(alpha)
    B = Y - l3 * math.sin(alpha)
    D = math.sqrt(A * A + B * B)

    # 到達可能性チェック（幾何）
    if D > (l1 + l2) or D < abs(l1 - l2):
        raise ValueError("Unreachable (geometry)")

    C = (A * A + B * B + l1 * l1 - l2 * l2) / (2.0 * l1)
    gamma = math.atan2(B, A)
    inner = _sat(C / max(D, 1e-9), -1.0, 1.0)

    phi1_a = gamma + math.acos(inner)
    phi1_b = gamma - math.acos(inner)

    def solve(phi1: float) -> Tuple[float, float, float]:
        phi2 = math.atan2(
            B - l1 * math.sin(phi1),
            A - l1 * math.cos(phi1)
        ) - phi1
        phi3 = math.radians(alpha_deg) - phi1 - phi2
        return phi1, phi2, phi3

    cand = [solve(phi1_a), solve(phi1_b)]

    def score(sol: Tuple[float, float, float]) -> float:
        p1, p2, p3 = sol
        pen = 0.0
        for p in (p1, p2, p3):
            if p < 0 or p > math.pi:
                pen += 10.0
        elbow_pref = abs(p2) if prefer_elbow_down else abs(p2 - math.pi / 2.0)
        return pen + elbow_pref

    p1, p2, p3 = min(cand, key=score)

    shoulder = math.degrees(p1)
    elbow = math.degrees(p2)
    wrist = math.degrees(p3)

    return [round(theta_base), round(shoulder), round(elbow), round(wrist)]

# ─────────────────────────────────────
# サーボ変換（0〜180°から外れたら「不可達」）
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
    """
    braccio_ik_solver.py の _ik_to_servo と同じ変換。
    0〜180° 外に一つでも出たら None を返す。
    """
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
    """
    IK が解けて、かつサーボ角も 0〜180° に収まるかどうか。
    """
    try:
        ik_angles = move_to_position_cart(x, y, z, alpha_deg)
    except ValueError:
        return False
    servo = ik_to_servo_angles_or_none(ik_angles)
    return servo is not None

# ─────────────────────────────────────
# Forward Kinematics（可視化用）
# ─────────────────────────────────────
def forward_kinematics_from_ik(
    base_deg: float,
    shoulder_deg: float,
    elbow_deg: float,
    wrist_deg: float,
    lengths=(L0, L1, L2, L3),
):
    """
    IK 角（base, shoulder, elbow, wrist）から
    各節点の 3D 座標を計算。
    戻り値: [base, shoulder, elbow, wrist, ee]
    """
    l0, l1, l2, l3 = lengths

    tb = math.radians(base_deg)
    p1 = math.radians(shoulder_deg)
    p2 = math.radians(elbow_deg)
    p3 = math.radians(wrist_deg)

    alpha = p1 + p2 + p3

    # 肩を原点にした 2D (X,Y)
    sx, sy = 0.0, 0.0
    ex = sx + l1 * math.cos(p1)
    ey = sy + l1 * math.sin(p1)
    wx = ex + l2 * math.cos(p1 + p2)
    wy = ey + l2 * math.sin(p1 + p2)
    ee_x = wx + l3 * math.cos(alpha)
    ee_y = wy + l3 * math.sin(alpha)

    def to_3d(x_2d, y_2d):
        R = x_2d
        Z = y_2d + l0
        x = R * math.sin(tb)
        y = R * math.cos(tb)
        return (x, y, Z)

    base_3d = (0.0, 0.0, 0.0)
    shoulder_3d = (0.0, 0.0, l0)
    elbow_3d = to_3d(ex, ey)
    wrist_3d = to_3d(wx, wy)
    ee_3d = to_3d(ee_x, ee_y)

    return [base_3d, shoulder_3d, elbow_3d, wrist_3d, ee_3d]

# ─────────────────────────────────────
# 3D 可達点サンプリング
# ─────────────────────────────────────
def sample_reachable_points():
    """
    グリッド上で可達点 (x,y,z) をサンプリング。
    戻り値: xs, ys, zs, (レンジ情報)
    """
    xs, ys, zs = [], [], []

    # サンプリング範囲（必要に応じて調整）
    x_min, x_max, x_step = -450, 450, 30   # 左右
    y_min, y_max, y_step =  -50, 450, 30   # 前後
    z_min, z_max, z_step =    0, 400, 30   # 高さ

    alpha_deg = 0.0

    for x in range(x_min, x_max + 1, x_step):
        for y in range(y_min, y_max + 1, y_step):
            for z in range(z_min, z_max + 1, z_step):
                if is_reachable(x, y, z, alpha_deg):
                    xs.append(x)
                    ys.append(y)
                    zs.append(z)

    return (np.array(xs), np.array(ys), np.array(zs),
            x_min, x_max, y_min, y_max, z_min, z_max)

# ─────────────────────────────────────
# メイン（インタラクティブ 3D + アーム可視化）
# ─────────────────────────────────────
def main():
    print("3D 可達点をサンプリング中...")
    xs, ys, zs, x_min, x_max, y_min, y_max, z_min, z_max = sample_reachable_points()
    print(f"可達点サンプル数: {len(xs)}")

    # 初期ターゲット（適当に真ん中っぽい点）
    if len(xs) > 0:
        x0_init = float(np.median(xs))
        y0_init = float(np.median(ys))
        z0_init = float(np.median(zs))
    else:
        x0_init, y0_init, z0_init = 0.0, 200.0, 150.0

    # 図の準備
    plt.close("all")
    fig = plt.figure(figsize=(8, 8))
    ax = fig.add_subplot(111, projection="3d")

    # 可達点クラウド（背景として固定）
    ax.scatter(xs, ys, zs, s=5, alpha=0.2)

    ax.set_xlabel("X [mm] (左右)")
    ax.set_ylabel("Y [mm] (前後)")
    ax.set_zlabel("Z [mm] (高さ)")
    ax.set_xlim(x_min - 50, x_max + 50)
    ax.set_ylim(y_min - 50, y_max + 50)
    ax.set_zlim(z_min - 10, z_max + 50)
    ax.view_init(elev=25, azim=45)

    # 初期ターゲット点
    target_scatter = ax.scatter([x0_init], [y0_init], [z0_init],
                                s=40, c="red", label="Target")

    # 初期アーム姿勢（到達可能なら描く）
    try:
        ik_angles = move_to_position_cart(x0_init, y0_init, z0_init, alpha_deg=0.0)
        servo_angles = ik_to_servo_angles_or_none(ik_angles)
        if servo_angles is None:
            arm_line = ax.plot([], [], [], "-o", linewidth=2, c="blue")[0]
            reachable_flag = False
        else:
            base, sh, el, wr = ik_angles
            pts = forward_kinematics_from_ik(base, sh, el, wr)
            xs_arm = [p[0] for p in pts]
            ys_arm = [p[1] for p in pts]
            zs_arm = [p[2] for p in pts]
            arm_line = ax.plot(xs_arm, ys_arm, zs_arm, "-o", linewidth=2, c="blue")[0]
            reachable_flag = True
    except ValueError:
        arm_line = ax.plot([], [], [], "-o", linewidth=2, c="blue")[0]
        reachable_flag = False

    title_text = ax.set_title(
        f"Target=({x0_init:.0f},{y0_init:.0f},{z0_init:.0f})  "
        + ("[reachable]" if reachable_flag else "[UNREACHABLE]")
    )

    # スライダーのレイアウト
    plt.subplots_adjust(left=0.15, right=0.95, bottom=0.15)

    ax_x = plt.axes([0.15, 0.05, 0.7, 0.02])
    ax_y = plt.axes([0.15, 0.035, 0.7, 0.02])
    ax_z = plt.axes([0.15, 0.02, 0.7, 0.02])

    slider_x = Slider(ax_x, "X [mm]", x_min, x_max, valinit=x0_init, valstep=5)
    slider_y = Slider(ax_y, "Y [mm]", y_min, y_max, valinit=y0_init, valstep=5)
    slider_z = Slider(ax_z, "Z [mm]", z_min, z_max, valinit=z0_init, valstep=5)

    # 更新関数
    def update(val):
        x_t = slider_x.val
        y_t = slider_y.val
        z_t = slider_z.val

        # ターゲット点の更新
        target_scatter._offsets3d = ([x_t], [y_t], [z_t])

        # IK & サーボ範囲チェック
        try:
            ik = move_to_position_cart(x_t, y_t, z_t, alpha_deg=0.0)
            servo = ik_to_servo_angles_or_none(ik)
            if servo is None:
                # 不可達 → アームを消す
                arm_line.set_data([], [])
                arm_line.set_3d_properties([])
                title_text.set_text(
                    f"Target=({x_t:.0f},{y_t:.0f},{z_t:.0f})  [UNREACHABLE]"
                )
            else:
                base, sh, el, wr = ik
                pts = forward_kinematics_from_ik(base, sh, el, wr)
                xs_arm = [p[0] for p in pts]
                ys_arm = [p[1] for p in pts]
                zs_arm = [p[2] for p in pts]
                arm_line.set_data(xs_arm, ys_arm)
                arm_line.set_3d_properties(zs_arm)
                title_text.set_text(
                    f"Target=({x_t:.0f},{y_t:.0f},{z_t:.0f})  [reachable]"
                )
        except ValueError:
            # IK 不可 → アーム消す
            arm_line.set_data([], [])
            arm_line.set_3d_properties([])
            title_text.set_text(
                f"Target=({x_t:.0f},{y_t:.0f},{z_t:.0f})  [UNREACHABLE]"
            )

        fig.canvas.draw_idle()

    slider_x.on_changed(update)
    slider_y.on_changed(update)
    slider_z.on_changed(update)

    plt.show()


if __name__ == "__main__":
    main()
