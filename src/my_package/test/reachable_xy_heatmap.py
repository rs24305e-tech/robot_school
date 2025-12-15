#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Braccio アームの XY 平面可達領域（z=z0）の色付き可視化ツール

・元の braccio_ik_solver.py と同じ IK & サーボ制限ロジック
・指定した高さ z0 において、
    各 (x,y) が reachable かどうかをグリッド上で判定し、
    到達可能領域をヒートマップとして表示する。
"""

import math
from typing import List, Tuple

import numpy as np
import matplotlib.pyplot as plt

# ─────────────────────────────────────
# アーム寸法（あなたの IK と同じ）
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
    3D 目標 (x,y,z) → ベース回転で平面化 → 3リンク IK。
    戻り値: [base, shoulder, elbow, wrist] (deg)
    """
    if lengths is None:
        l0, l1, l2, l3 = L0, L1, L2, L3
    else:
        l0, l1, l2, l3 = lengths

    theta_base = math.degrees(math.atan2(x, y))  # [-180,180]
    X = math.sqrt(x*x + y*y)
    Y = z - l0

    alpha = math.radians(alpha_deg)
    A = X - l3 * math.cos(alpha)
    B = Y - l3 * math.sin(alpha)
    D = math.sqrt(A*A + B*B)

    # 幾何的に届くか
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
    elbow = math.degrees(p2)
    wrist = math.degrees(p3)

    return [round(theta_base), round(shoulder), round(elbow), round(wrist)]

# ─────────────────────────────────────
# サーボ変換（0〜180°外なら不可達扱い）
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
    tb = _fold0_180(base)  # （今は使っていないが元コード準拠で残す）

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
# XY 平面の可達マップ生成
# ─────────────────────────────────────
def compute_xy_reachability(z0: float):
    """
    高さ z0 における (x,y) の可達性をグリッド上で判定。
    戻り値:
        X_grid, Y_grid: 2D 配列（座標値）
        R: 2D 配列（reachable=1, unreachable=0）
    """

    # 範囲と刻み（必要ならここを調整）
    x_min, x_max, dx = -450.0, 450.0, 10.0
    y_min, y_max, dy =  -50.0, 450.0, 10.0

    xs = np.arange(x_min, x_max + dx, dx)
    ys = np.arange(y_min, y_max + dy, dy)

    X_grid, Y_grid = np.meshgrid(xs, ys)  # shape: (Ny, Nx)
    R = np.zeros_like(X_grid, dtype=float)

    alpha_deg = 0.0

    Ny, Nx = X_grid.shape
    for i in range(Ny):
        for j in range(Nx):
            x = X_grid[i, j]
            y = Y_grid[i, j]
            if is_reachable(x, y, z0, alpha_deg):
                R[i, j] = 1.0
            else:
                R[i, j] = 0.0

    return X_grid, Y_grid, R

# ─────────────────────────────────────
# メイン
# ─────────────────────────────────────
def main():
    print("=== XY Reachable Region (filled) at z = z0 ===")
    line = input("高さ z0 [mm] を入力してください（例: 150）> ").strip()
    try:
        z0 = float(line) if line else 150.0
    except ValueError:
        print("数値として解釈できなかったので z0=150mm とします。")
        z0 = 150.0

    print(f"z0 = {z0:.1f} mm で可達領域を計算中...")
    X, Y, R = compute_xy_reachability(z0)

    # ヒートマップ表示
    fig, ax = plt.subplots(figsize=(6, 6))

    # imshow 用に extent を設定（座標に対応させる）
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
    ax.set_title(f"Reachable region in XY plane at z={z0:.1f} mm")

    # カラーバー（1=reachable, 0=unreachable）
    cbar = fig.colorbar(img, ax=ax)
    cbar.set_label("Reachable (1=yes, 0=no)")

    # 軸の原点線（参考）
    ax.axhline(0, linewidth=0.5)
    ax.axvline(0, linewidth=0.5)

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
