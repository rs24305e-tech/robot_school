#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
IK と サーボ変換後の姿勢を並べて表示するツール。

入力: 目標座標 (x, y, z [, alpha_deg]) [mm, deg]
    x : ベース中心から見て左右方向（+は右手系で X）
    y : 前方方向
    z : 地面からの高さ

左図 : IK（制限なし）の関節角から描いた腕
右図 : 現在の _ik_to_servo ロジックでサーボ角へ変換し、
       そこから「想定される実機の姿勢」を描いた腕
"""

import math
from typing import List, Tuple

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401


# ─────────────────────────────────────
# 元コードと同じ寸法パラメータ
# ─────────────────────────────────────
L0 = 71.5             # ベースから肩までの高さ [mm]
L1 = 125.0            # 肩〜肘 [mm]
L2 = 125.0            # 肘〜手首 [mm]
L3 = 60.0 + 132.0     # 手首〜先端 [mm]


# ─────────────────────────────────────
# IK の実装（元コードと同じ構造）
# ─────────────────────────────────────
def _sat(x: float, lo: float, hi: float) -> float:
    """飽和関数（元コードと同じイメージ）"""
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

    # 3D→平面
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

    inner = _sat(C / max(D, 1e-9), -1.0, 1.0)  # 数値誤差保護
    phi1_a = gamma + math.acos(inner)          # 肘上/下 2解
    phi1_b = gamma - math.acos(inner)

    def solve(phi1: float) -> Tuple[float, float, float]:
        # 肩角 phi1 が決まれば
        phi2 = math.atan2(B - l1 * math.sin(phi1),
                          A - l1 * math.cos(phi1)) - phi1
        phi3 = math.radians(alpha_deg) - phi1 - phi2
        return phi1, phi2, phi3

    cand = [solve(phi1_a), solve(phi1_b)]

    # 解の選択基準（元コードに近い発想）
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
# サーボ変換（元コードの _ik_to_servo 相当）
# ─────────────────────────────────────
def _fold0_180(a: float) -> float:
    """任意の度数 a を 0..180 に畳み込む（元コード相当）"""
    a = a % 360.0
    return 360.0 - a if a > 180.0 else a


def _clamp(v: float, lo: float = 0.0, hi: float = 180.0) -> int:
    v = int(round(v))
    return lo if v < lo else hi if v > hi else v


def ik_to_servo_angles(
    ik4: List[float],
    wrist_rot: float,
    gripper: float,
    base_mode: str = "invert",
) -> List[int]:
    """
    元の _ik_to_servo と同じ変換を行う。

    入力:
        ik4: [base, shoulder, elbow, wrist] (deg)
        wrist_rot, gripper: そのままサーボ角として使う想定

    出力:
        [servo_base, servo_shoulder, servo_elbow, servo_wrist, servo_wrot, servo_grip]
        （0〜180 にクランプ済み）
    """
    base, sh, el, wr = ik4

    tb = _fold0_180(base)  # 一応計算するが、元コード同様 base そのものを使用

    # ベースの変換
    if base_mode == "invert":
        servo_base = 90 + base   # ★元コード通り tb ではなく base を使用
    else:
        servo_base = base

    # 肩・肘・手首の変換（元コードと同じ）
    servo_shoulder = sh          # shoulder: そのまま
    servo_elbow = 90 + el        # elbow: 90=相対0°
    servo_wrist = 90 + wr        # wrist: 90=相対0°

    raw = [servo_base, servo_shoulder, servo_elbow, servo_wrist, wrist_rot, gripper]
    clp = [_clamp(v) for v in raw]

    # どれかがクランプされていたら一応表示
    if raw != clp:
        print(f"[WARN] Servo angles clamped: raw={raw} -> {clp}")

    return clp


# ─────────────────────────────────────
# Forward Kinematics（姿勢の描画用）
# ─────────────────────────────────────
def forward_kinematics_from_ik(
    base_deg: float,
    shoulder_deg: float,
    elbow_deg: float,
    wrist_deg: float,
    lengths=(L0, L1, L2, L3),
) -> List[Tuple[float, float, float]]:
    """
    IK 角度（base, shoulder, elbow, wrist）から各節点座標を求める。

    戻り値: [base, shoulder, elbow, wrist, ee] 各 (x, y, z) [mm]
    """
    l0, l1, l2, l3 = lengths

    tb = math.radians(base_deg)
    p1 = math.radians(shoulder_deg)
    p2 = math.radians(elbow_deg)
    p3 = math.radians(wrist_deg)

    alpha = p1 + p2 + p3  # 先端姿勢角

    # 肩を原点とした 2D (X,Y) 平面
    sx, sy = 0.0, 0.0
    ex = sx + l1 * math.cos(p1)
    ey = sy + l1 * math.sin(p1)
    wx = ex + l2 * math.cos(p1 + p2)
    wy = ey + l2 * math.sin(p1 + p2)
    ee_x = wx + l3 * math.cos(alpha)
    ee_y = wy + l3 * math.sin(alpha)

    # 3D へ持ち上げ（ベース高さ l0、ベース回転 tb）
    def to_3d(x_2d: float, y_2d: float) -> Tuple[float, float, float]:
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


def forward_kinematics_from_servo(
    servo_angles: List[float],
    base_mode: str = "invert",
    lengths=(L0, L1, L2, L3),
) -> List[Tuple[float, float, float]]:
    """
    サーボ角から「想定される幾何学的関節角」を求め、
    そこから FK で座標を出す。

    ここでは元の _ik_to_servo の逆変換を仮定している:

        base_geom    = servo_base - 90  (invert モード)
        shoulder_geom= servo_shoulder
        elbow_geom   = servo_elbow - 90
        wrist_geom   = servo_wrist - 90
    """
    servo_base, servo_shoulder, servo_elbow, servo_wrist, _, _ = servo_angles

    if base_mode == "invert":
        base_geom = servo_base - 90.0
    else:
        base_geom = servo_base

    shoulder_geom = servo_shoulder
    elbow_geom = servo_elbow - 90.0
    wrist_geom = servo_wrist - 90.0

    return forward_kinematics_from_ik(
        base_geom, shoulder_geom, elbow_geom, wrist_geom, lengths=lengths
    )


# ─────────────────────────────────────
# 描画まわり
# ─────────────────────────────────────
def set_axes_equal(ax: Axes3D):
    """3D plot で軸スケールを揃える"""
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


def plot_two_poses(
    pts_ik: List[Tuple[float, float, float]],
    pts_servo: List[Tuple[float, float, float]],
    title_ik: str = "",
    title_servo: str = "",
):
    """
    左: IK だけ
    右: サーボ変換後
    を並べて描画
    """
    fig = plt.figure(figsize=(10, 5))
    ax1 = fig.add_subplot(121, projection="3d")
    ax2 = fig.add_subplot(122, projection="3d")

    # IK
    xs = [p[0] for p in pts_ik]
    ys = [p[1] for p in pts_ik]
    zs = [p[2] for p in pts_ik]
    ax1.plot(xs, ys, zs, marker="o")
    for i, (x, y, z) in enumerate(pts_ik):
        ax1.text(x, y, z + 10, f"P{i}", fontsize=8)
    ax1.set_title(title_ik or "IK Pose")
    ax1.set_xlabel("X [mm]")
    ax1.set_ylabel("Y [mm]")
    ax1.set_zlabel("Z [mm]")

    # Servo
    xs2 = [p[0] for p in pts_servo]
    ys2 = [p[1] for p in pts_servo]
    zs2 = [p[2] for p in pts_servo]
    ax2.plot(xs2, ys2, zs2, marker="o")
    for i, (x, y, z) in enumerate(pts_servo):
        ax2.text(x, y, z + 10, f"P{i}", fontsize=8)
    ax2.set_title(title_servo or "Servo-limited Pose")
    ax2.set_xlabel("X [mm]")
    ax2.set_ylabel("Y [mm]")
    ax2.set_zlabel("Z [mm]")

    set_axes_equal(ax1)
    set_axes_equal(ax2)

    # 見やすい角度
    ax1.view_init(elev=30, azim=45)
    ax2.view_init(elev=30, azim=45)

    plt.tight_layout()
    plt.show()


# ─────────────────────────────────────
# メインループ
# ─────────────────────────────────────
def main():
    print("=== IK vs Servo Pose Viewer ===")
    print("目標座標 (x, y, z [, alpha_deg]) を mm, deg で入力してください。")
    print("  x: 左右 [mm], y: 前後 [mm], z: 高さ [mm]")
    print("  alpha_deg: 先端姿勢角（省略時 0deg）")
    print("例: 100 200 150    /   100 200 150 0")
    print("終了: q / quit / exit")

    while True:
        line = input("\n(x y z [alpha_deg]) > ").strip()
        if not line:
            continue
        if line.lower() in ("q", "quit", "exit"):
            print("終了します。")
            break

        parts = line.replace(",", " ").split()
        if len(parts) not in (3, 4):
            print("3つ or 4つの値 x y z [alpha_deg] を入力してください。")
            continue

        try:
            vals = [float(p) for p in parts]
        except ValueError:
            print("数値に変換できませんでした。スペース区切りで入力してください。")
            continue

        if len(vals) == 3:
            x, y, z = vals
            alpha_deg = 0.0
        else:
            x, y, z, alpha_deg = vals

        print(f"\n  Target: x={x:.1f} mm, y={y:.1f} mm, z={z:.1f} mm, alpha={alpha_deg:.1f} deg")

        try:
            ik_angles = move_to_position_cart(x, y, z, alpha_deg=alpha_deg)
        except ValueError as e:
            print(f"[IK] Unreachable: {e}")
            continue

        base, sh, el, wr = ik_angles
        print(f"[IK] base={base:.1f}, shoulder={sh:.1f}, elbow={el:.1f}, wrist={wr:.1f}")

        # 仮に wrist_rot=90, gripper=73 としておく（元コードのデフォルトに近い）
        servo_angles = ik_to_servo_angles(ik_angles, wrist_rot=90.0, gripper=73.0)
        print(f"[Servo] angles (clamped): {servo_angles}")

        pts_ik = forward_kinematics_from_ik(base, sh, el, wr)
        pts_servo = forward_kinematics_from_servo(servo_angles)

        plot_two_poses(
            pts_ik,
            pts_servo,
            title_ik=f"IK Pose\n({base:.1f}, {sh:.1f}, {el:.1f}, {wr:.1f})",
            title_servo=f"Servo Pose\n{servo_angles}",
        )


if __name__ == "__main__":
    main()
