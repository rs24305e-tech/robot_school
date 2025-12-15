#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import re
import json
import math
from dataclasses import dataclass
from typing import List, Optional, Tuple, Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from my_package_interfaces.msg import DetectedObjectArray


# -------------------------
# Data structures
# -------------------------
@dataclass
class Obj2D:
    object_id: str
    x: float  # cm
    y: float  # cm
    color: str  # "red" | "green" | "blue" | "gray"


@dataclass
class PlanResult:
    ok: bool
    question: Optional[str] = None
    candidates: Optional[List[str]] = None
    target_id: Optional[str] = None
    obstacles: Optional[List[str]] = None
    plan_queue: Optional[List[str]] = None
    debug: Optional[Dict] = None


# -------------------------
# NLP: command parsing
# -------------------------
_COLOR_WORDS = {
    "赤": "red", "red": "red",
    "青": "blue", "blue": "blue",
    "緑": "green", "green": "green",
}

_DEPTH_NEAR = {"手前", "近い", "近く"}
_DEPTH_FAR  = {"奥", "遠い", "遠く"}
_SUPERLATIVE = {"一番", "もっとも", "最も"}


def _extract_color(cmd: str) -> Optional[str]:
    for k, v in _COLOR_WORDS.items():
        if k in cmd:
            return v
    return None


def _want_near(cmd: str) -> bool:
    return any(w in cmd for w in _DEPTH_NEAR)


def _want_far(cmd: str) -> bool:
    return any(w in cmd for w in _DEPTH_FAR)


def _want_most(cmd: str) -> bool:
    return any(w in cmd for w in _SUPERLATIVE)


def _want_between_same_color(cmd: str) -> Optional[str]:
    """
    "赤のbottleの間のbottle" などを検出。
    """
    m = re.search(r"(赤|青|緑|red|blue|green).*(間)", cmd)
    if not m:
        return None
    return _COLOR_WORDS.get(m.group(1), None)


def _rank_by_depth(objs: List[Obj2D], far: bool) -> List[Obj2D]:
    # y が大きいほど奥（y=0がロボット足元）
    return sorted(objs, key=lambda o: o.y, reverse=far)


def _rank_by_left_right(objs: List[Obj2D], right: bool) -> List[Obj2D]:
    return sorted(objs, key=lambda o: o.x, reverse=right)


def _best_disambiguation_question(cands: List[Obj2D]) -> str:
    """
    候補が複数のとき、最も分離できる軸で質問を作る。
    """
    xs = [c.x for c in cands]
    ys = [c.y for c in cands]
    spread_x = max(xs) - min(xs) if len(xs) >= 2 else 0.0
    spread_y = max(ys) - min(ys) if len(ys) >= 2 else 0.0

    if spread_y >= spread_x:
        # 奥行で分ける
        near = min(cands, key=lambda o: o.y)
        far  = max(cands, key=lambda o: o.y)
        return (
            f"候補が{len(cands)}個あります。どれですか？\n"
            f"1) 一番手前: {near.object_id} (x={near.x:.0f}, y={near.y:.0f})\n"
            f"2) 一番奥  : {far.object_id} (x={far.x:.0f}, y={far.y:.0f})\n"
            f"返答例: 『1』/『2』/『手前』/『奥』"
        )
    else:
        left = min(cands, key=lambda o: o.x)
        right = max(cands, key=lambda o: o.x)
        return (
            f"候補が{len(cands)}個あります。どれですか？\n"
            f"1) 左: {left.object_id} (x={left.x:.0f}, y={left.y:.0f})\n"
            f"2) 右: {right.object_id} (x={right.x:.0f}, y={right.y:.0f})\n"
            f"返答例: 『1』/『2』/『左』/『右』"
        )


def resolve_target_from_command(cmd: str, objects: List[Obj2D]) -> PlanResult:
    cmd = cmd.strip()

    # (A) 「間」指定（同色2本の間にあるボトル）
    between_color = _want_between_same_color(cmd)
    if between_color is not None:
        anchors = [o for o in objects if o.color == between_color]
        others  = [o for o in objects if o.color != between_color]
        if len(anchors) < 2:
            return PlanResult(
                ok=False,
                question=f"'{between_color}' のボトルが2本以上必要です。色指定を変えるか、別条件（手前/奥/左/右）で指示してください。",
                candidates=[o.object_id for o in objects],
            )
        # 2本のアンカーを「xが最小/最大」のペアとして採用（簡易）
        a1 = min(anchors, key=lambda o: o.x)
        a2 = max(anchors, key=lambda o: o.x)
        xmin, xmax = sorted([a1.x, a2.x])

        # x が間に入ってるものを候補
        cands = [o for o in others if xmin <= o.x <= xmax]
        if len(cands) == 1:
            return PlanResult(ok=True, target_id=cands[0].object_id)
        if len(cands) == 0:
            return PlanResult(
                ok=False,
                question=f"{between_color} の2本 ( {a1.object_id}, {a2.object_id} ) の間に見えるボトルがありません。別条件で指示してください。",
                candidates=[o.object_id for o in objects],
            )
        return PlanResult(
            ok=False,
            question=_best_disambiguation_question(cands),
            candidates=[o.object_id for o in cands],
        )

    # (B) 色指定
    color = _extract_color(cmd)
    cands = objects
    if color is not None:
        cands = [o for o in cands if o.color == color]
        if len(cands) == 0:
            return PlanResult(
                ok=False,
                question=f"{color} のボトルが見つかりません。別の色/条件で指示してください。",
                candidates=[o.object_id for o in objects],
            )

    # (C) 手前/奥（最上級なら一番手前/一番奥を一意に）
    near = _want_near(cmd)
    far  = _want_far(cmd)
    most = _want_most(cmd)

    if near and far:
        return PlanResult(
            ok=False,
            question="『手前』と『奥』が同時に入っています。どちらか一方で指示してください。",
            candidates=[o.object_id for o in cands],
        )

    if near:
        ranked = _rank_by_depth(cands, far=False)
        if most or len(ranked) == 1:
            return PlanResult(ok=True, target_id=ranked[0].object_id)
        # 近い候補が複数あるなら質問
        return PlanResult(ok=False, question=_best_disambiguation_question(ranked[:min(4, len(ranked))]),
                          candidates=[o.object_id for o in ranked])

    if far:
        ranked = _rank_by_depth(cands, far=True)
        if most or len(ranked) == 1:
            return PlanResult(ok=True, target_id=ranked[0].object_id)
        return PlanResult(ok=False, question=_best_disambiguation_question(ranked[:min(4, len(ranked))]),
                          candidates=[o.object_id for o in ranked])

    # (D) ここまでで1つに定まらない場合
    if len(cands) == 1:
        return PlanResult(ok=True, target_id=cands[0].object_id)

    # 何も条件が無い/曖昧 → 役に立つ質問
    return PlanResult(
        ok=False,
        question=_best_disambiguation_question(cands),
        candidates=[o.object_id for o in cands],
    )


# -------------------------
# Geometry: obstacle planning
# -------------------------
def compute_obstacles_and_queue(objects: List[Obj2D], target_id: str, width_cm: float = 55.0) -> Tuple[List[str], List[str], Dict]:
    obj_map = {o.object_id: o for o in objects}
    if target_id not in obj_map:
        return [], [], {"error": "target not in objects"}

    target = obj_map[target_id]
    tx, ty = target.x, target.y
    dist = math.hypot(tx, ty)
    if dist < 1e-6:
        # targetが原点付近は扱いづらいので
        return [], [target_id], {"warning": "target at origin-ish"}

    # 単位方向ベクトル u（原点→目標）
    ux, uy = tx / dist, ty / dist
    # 法線 n
    nx, ny = -uy, ux

    half = width_cm / 2.0
    s_target = dist

    obstacles = []
    debug_each = []

    for o in objects:
        if o.object_id == target_id:
            continue
        px, py = o.x, o.y

        # 射影距離 s と 横ズレ d
        s = px * ux + py * uy
        d = abs(px * nx + py * ny)

        # 「通路内」かつ「目標より手前(0<s<s_target)」を障害とみなす
        is_block = (0.0 < s < s_target) and (d <= half)

        debug_each.append({"id": o.object_id, "s": s, "d": d, "block": is_block})

        if is_block:
            obstacles.append((s, o.object_id))

    obstacles_sorted = [oid for s, oid in sorted(obstacles, key=lambda t: t[0])]  # 手前→奥
    queue = obstacles_sorted + [target_id]

    dbg = {
        "target": {"id": target_id, "x": tx, "y": ty, "dist": dist},
        "width_cm": width_cm,
        "half_cm": half,
        "u": (ux, uy),
        "n": (nx, ny),
        "items": debug_each,
    }
    return obstacles_sorted, queue, dbg


# -------------------------
# Visualization
# -------------------------
def _mpl_color(c: str) -> str:
    return {"red": "r", "green": "g", "blue": "b"}.get(c, "k")


def save_plan_plot(objects: List[Obj2D], queue: List[str], target_id: str, width_cm: float, out_path: str) -> None:
    obj_map = {o.object_id: o for o in objects}
    target = obj_map[target_id]
    tx, ty = target.x, target.y
    dist = math.hypot(tx, ty)
    if dist < 1e-6:
        dist = 1.0

    ux, uy = tx / dist, ty / dist
    nx, ny = -uy, ux
    half = width_cm / 2.0

    # 表示範囲（x=0中心、y=0下端）
    xs = [o.x for o in objects] + [0.0]
    ys = [o.y for o in objects] + [0.0]
    max_abs_x = max(abs(min(xs)), abs(max(xs)), 10.0)
    max_y = max(max(ys), 10.0)

    step = 10  # 10cm grid
    margin = 10
    x_half = math.ceil((max_abs_x + margin) / step) * step
    y_top = math.ceil((max_y + margin) / step) * step

    fig, ax = plt.subplots(1, 1, figsize=(7, 6))
    ax.set_title("Carry plan (queue numbered)")
    ax.set_facecolor("white")
    ax.set_xlabel("X [cm]")
    ax.set_ylabel("Y [cm]")
    ax.set_xlim(-x_half, x_half)
    ax.set_ylim(0, y_top)
    ax.set_xticks(list(range(int(-x_half), int(x_half) + step, step)))
    ax.set_yticks(list(range(0, int(y_top) + step, step)))
    ax.grid(True, linewidth=0.6)
    ax.axvline(0, linewidth=1.0)
    ax.axhline(0, linewidth=1.0)
    ax.set_aspect("equal", adjustable="box")

    # 通路（中心線 + 平行線2本）
    # 描画長さは y_top 相当まで
    L = max(y_top, dist + 20.0)
    # 中心線
    ax.plot([0, ux * L], [0, uy * L], linewidth=1.5)
    # 平行線
    ax.plot([nx * half, nx * half + ux * L], [ny * half, ny * half + uy * L], linewidth=1.2)
    ax.plot([-nx * half, -nx * half + ux * L], [-ny * half, -ny * half + uy * L], linewidth=1.2)

    # まず全点を描画
    for o in objects:
        ax.scatter(o.x, o.y, marker="+", s=120, color=_mpl_color(o.color), linewidths=2)
        ax.text(o.x + 1, o.y + 1, f"{o.object_id}", fontsize=9, color=_mpl_color(o.color))

    # キュー順に番号付け（1..N）
    for idx, oid in enumerate(queue, start=1):
        o = obj_map[oid]
        ax.text(o.x + 1, o.y - 3, f"#{idx}", fontsize=14, weight="bold", color=_mpl_color(o.color))

    # target 強調
    ax.scatter(target.x, target.y, marker="o", s=80, facecolors="none", edgecolors=_mpl_color(target.color), linewidths=2)
    ax.text(target.x + 1, target.y + 6, "TARGET", fontsize=12, weight="bold", color=_mpl_color(target.color))

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


# -------------------------
# ROS2 Node
# -------------------------
class CarryPlannerNode(Node):
    def __init__(self):
        super().__init__("carry_planner")

        self.objects: List[Obj2D] = []
        self.pending_candidates: Optional[List[str]] = None

        self.sub = self.create_subscription(DetectedObjectArray, "detected_objects", self.on_detected, 10)
        self.cmd_sub = self.create_subscription(String, "carry_command", self.on_command, 10)

        self.plan_pub = self.create_publisher(String, "carry_plan", 10)
        self.q_pub = self.create_publisher(String, "carry_question", 10)

        self.get_logger().info("carry_planner ready. Publish command to /carry_command (std_msgs/String).")

    def on_detected(self, msg: DetectedObjectArray):
        objs = []
        for o in msg.objects:
            # colorは support_object_id に "red/green/blue" を入れておく運用が一番ラク
            c = (o.support_object_id or "").strip().lower()
            if c not in ("red", "green", "blue"):
                c = "gray"
            objs.append(Obj2D(object_id=o.object_id, x=float(o.x), y=float(o.y), color=c))
        self.objects = objs

    def on_command(self, msg: String):
        cmd = msg.data.strip()
        if not self.objects:
            self.q_pub.publish(String(data="物体が未検出です。/detected_objects を待っています。"))
            return

        # 追加質問の返答（"1"/"2"/"手前"/"奥"/"左"/"右" 等）で絞り込み
        if self.pending_candidates:
            cand_objs = [o for o in self.objects if o.object_id in self.pending_candidates]
            if not cand_objs:
                self.pending_candidates = None
            else:
                ans = cmd
                chosen: Optional[Obj2D] = None
                if ans in ("1", "手前", "近い"):
                    chosen = min(cand_objs, key=lambda o: o.y)
                elif ans in ("2", "奥", "遠い"):
                    chosen = max(cand_objs, key=lambda o: o.y)
                elif ans in ("左",):
                    chosen = min(cand_objs, key=lambda o: o.x)
                elif ans in ("右",):
                    chosen = max(cand_objs, key=lambda o: o.x)

                if chosen:
                    self.pending_candidates = None
                    self._make_and_publish_plan(chosen.object_id)
                    return
                # まだ解決できない
                self.q_pub.publish(String(data="その返答では特定できません。『1/2』『手前/奥』『左/右』のいずれかで返してください。"))
                return

        # 通常の命令解析
        res = resolve_target_from_command(cmd, self.objects)
        if not res.ok:
            self.pending_candidates = res.candidates
            self.q_pub.publish(String(data=res.question or "候補が複数です。追加で指定してください。"))
            return

        self._make_and_publish_plan(res.target_id)

    def _make_and_publish_plan(self, target_id: str):
        obstacles, queue, dbg = compute_obstacles_and_queue(self.objects, target_id, width_cm=55.0)

        # ログ出力
        self.get_logger().info(f"[target] {target_id}")
        self.get_logger().info(f"[obstacles] {obstacles}")
        self.get_logger().info(f"[queue] {queue}")

        # 画像保存
        out_path = "/tmp/carry_plan.png"
        save_plan_plot(self.objects, queue, target_id, width_cm=55.0, out_path=out_path)
        self.get_logger().info(f"[plot] saved to {out_path}")

        payload = {
            "target": target_id,
            "obstacles": obstacles,
            "queue": queue,
            "plot_path": out_path,
            "debug": dbg,
        }
        self.plan_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = CarryPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
