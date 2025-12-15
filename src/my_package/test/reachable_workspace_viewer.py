#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Braccio アームの可達範囲を可視化するツール。

・元の braccio_ik_solver.py と同じ IK 計算・リンク長・サーボ変換ロジックを使用
・グリッド上の (x, y, z) ターゲットについて
    - IK が解ける
    - かつサーボ角が 0〜180° に収まる
  点のみを可達点として 3D で表示する
"""

import math
from typing import List, Tuple

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401


# ─────────────────────────────────────
# アーム寸法（braccio_ik_solver.py と同じ）
# ─────────────────────────────────────
L0 = 71.5             # ベースから肩までの高さ [mm]
L1 = 125.0            # 肩〜肘 [mm]
L2 = 125.0            # 肘〜手首 [mm]
L3 = 60.0 + 132.0     # 手首〜先端 [mm]


# ─────────────────────────────────────
# IK ソルバ（元コードと同じロジック）
# ─────────────────────────────────────
def _sat(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def move_to_position_cart(
    x: float, y: float, z: float,
    alpha_deg: float = 0.0,
    lengths=None,
    prefer_elbow_down: bool = True
) -> List[float]:
    """
    3D目標 (x,y,z) → ベース回転で平面化 → 3リンクIK。
    戻り: [base, shoulder, elbow, wrist] (deg)

    alpha_deg: 先端の平面内姿勢角（+Xを0°、反時計回りが+）
    lengths:   (l0, l1, l2, l3) [mm]
    """
    if lengths is None:
        l0, l1, l2, l3 = L0, L1, L2, L3
    else:
        l0, l1, l2, l3 = lengths

    # 3D → 平面
    theta_base = math.degrees(math.atan2(x, y))  # [-180,180]
    X = math.sqrt(x * x + y * y)                 # 前方距離
    Y = z - l0                                   # 肩原点へオフセット

    # 手先姿勢
    alpha = math.radians(alpha_deg)
    A = X - l3 * math.cos(alpha)                 # 手首中心の座標
    B = Y - l3 * math.sin(alpha)
    D = math.sqrt(A * A + B * B)

    # 到達可能性チェック
    if D > (l1 + l2) or D < abs(l1 - l2):
        raise ValueError(
            f"Unreachable: D={D:.2f}, l1+l2={l1+l2:.2f}, |l1-l2|={abs(l1-l2):.2f}"
        )

    C = (A * A + B * B + l1 * l1 - l2 * l2) / (2.0 * l1)
    gamma = math.atan2(B, A)

    inner = _sat(C / max(D, 1e-9), -1.0, 1.0)
    phi1_a = gamma + math.acos(inner)  # 肘上/肘下の2解
    phi1_b = gamma - math.acos(inner)

    def solve(phi1: float) -> Tuple[float, float, float]:
        phi2 = math.atan2(
            B - l1 * math.sin(phi1),
            A - l1 * math.cos(phi1)
        ) - phi1
        phi3 = math.radians(alpha_deg) - phi1 - phi2
        return phi1, phi2, phi3

    cand = [solve(phi1_a), solve(phi1_b)]

    # 解の選択基準（元コード相当）
    def score(sol: Tuple[float, float, float]) -> float:
        p1, p2, p3 = sol
        penalty = 0.0
        for p in (p1, p2, p3):
            if p < 0 or p > math.pi:
                penalty += 10.0
        elbow_pref = abs(p2) if prefer_elbow_down else abs(p2 - math.pi / 2.0)
        return elbow_pref + penalty

    phi1, phi2, phi3 = min(cand, key=score)

    shoulder = math.degrees(phi1)
    elbow = math.degrees(phi2)
    wrist = math.degrees(phi3)

    return [round(theta_base), round(shoulder), round(elbow), round(wrist)]


# ─────────────────────────────────────
# サーボ変換（_ik_to_servo 相当＋可達チェック）
# ─────────────────────────────────────
def _fold0_180(a: float) -> float:
    a = a % 360.0
    return 360.0 - a if a > 180.0 else a


def ik_to_servo_angles_or_none(
    ik4: List[float],
    wrist_rot: float,
    gripper: float,
    base_mode: str = "invert",
) -> List[float] | None:
    """
    braccio_ik_solver.py の _ik_to_servo と同じ変換を行うが、
    0〜180°から外れるサーボ角が一つでもあれば None を返す。
    """
    base, sh, el, wr = ik4

    tb = _fold0_180(base)  # 元コード同様、今は使っていないが残しておく

    if base_mode == "invert":
        servo_base = 90 + base
    else:
        servo_base = base

    servo_shoulder = sh          # そのまま
    servo_elbow    = 90 + el     # 90=相対0°
    servo_wrist    = 90 + wr     # 90=相対0°

    raw = [servo_base, servo_shoulder, servo_elbow, servo_wrist, wrist_rot, gripper]

    for v in raw:
        if v < 0.0 or v > 180.0:
            return None  # サーボ可動域外 → 不可達

    # 0〜180に収まっているので int に丸めるだけ
    return [int(round(v)) for v in raw]


# ─────────────────────────────────────
# 可達範囲サンプリング
# ─────────────────────────────────────
def sample_reachable_points():
    """
    一定範囲のグリッド上で可達点をサンプリングして返す。
    戻り値: (Xs, Ys, Zs) 各 list[float]
    """

    reachable_x = []
    reachable_y = []
    reachable_z = []

    # ★ここがサンプリング範囲・刻み幅
    #   必要に応じて調整してください
    x_min, x_max, x_step = -400.0, 400.0, 20.0   # 左右 [mm]
    y_min, y_max, y_step =  0.0, 500.0, 20.0   # 前後 [mm]
    z_min, z_max, z_step =   0.0, 400.0, 20.0   # 高さ [mm]

    alpha_deg = 0.0  # 先端姿勢はとりあえず 0°

    x = x_min
    while x <= x_max:
        y = y_min
        while y <= y_max:
            z = z_min
            while z <= z_max:
                try:
                    # 1) IK が解けるか
                    ik_angles = move_to_position_cart(x, y, z, alpha_deg=alpha_deg)
                except ValueError:
                    z += z_step
                    continue

                # 2) サーボ可動域チェック
                servo_angles = ik_to_servo_angles_or_none(
                    ik_angles,
                    wrist_rot=90.0,  # 仮の値（元コードの標準に近い）
                    gripper=73.0,    # クローズ側
                )
                if servo_angles is None:
                    z += z_step
                    continue

                # ここまで来たら「IK上もサーボ上も可達」
                reachable_x.append(x)
                reachable_y.append(y)
                reachable_z.append(z)

                z += z_step
            y += y_step
        x += x_step

    return reachable_x, reachable_y, reachable_z


# ─────────────────────────────────────
# 描画ユーティリティ
# ─────────────────────────────────────
def set_axes_equal(ax: Axes3D):
    x_limits = ax.get_xlim3d()
    y_limits = ax.get_ylim3d()
    z_limits = ax.get_zlim3d()

    x_range = abs(x_limits[1] - x_limits[0])
    y_range = abs(y_limits[1] - y_limits[0])
    z_range = abs(z_limits[1] - z_limits[0])
    max_range = max([x_range, y_range, z_range])

    x_middle = sum(x_limits) * 0.5
    y_middle = sum(y_limits) * 0.5
    z_middle = sum(z_limits) * 0.5

    ax.set_xlim3d([x_middle - max_range / 2, x_middle + max_range / 2])
    ax.set_ylim3d([y_middle - max_range / 2, y_middle + max_range / 2])
    ax.set_zlim3d([z_middle - max_range / 2, z_middle + max_range / 2])


def main():
    print("=== Reachable Workspace Viewer ===")
    print("グリッドサンプリングで可達範囲を計算中...")

    xs, ys, zs = sample_reachable_points()
    print(f"可達点サンプル数: {len(xs)}")

    fig = plt.figure(figsize=(7, 7))
    ax = fig.add_subplot(111, projection="3d")

    # 3D 散布図（色指定なし＝デフォルト）
    ax.scatter(xs, ys, zs, s=10)

    ax.set_xlabel("X [mm] (左右)")
    ax.set_ylabel("Y [mm] (前後)")
    ax.set_zlabel("Z [mm] (高さ)")
    ax.set_title("Reachable workspace (IK + servo limits)")

    set_axes_equal(ax)
    ax.view_init(elev=30, azim=45)

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
