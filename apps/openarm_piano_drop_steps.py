"""Bake the left-wrist drop probe poses, then read the console journal.

The piano arms run in POS_VEL, so the probe does not open CAN itself. It writes
the six poses the console needs, checks the planned path, and analyses the
console journal afterwards. Every pose is measured from the piano origin, so the
whole test lives above the keyboard: the space below it is only a dozen mm.

  config   - point table -> IK -> joint angles at fixed heights above the origin
  check    - replay the console plan offline, report the lowest wrist point
  analyze  - journal samples -> commanded drop, peak error, residual per step
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from build_openarm_piano_points import WristModel
from openarm_app.kinematics import OpenArmIK
from openarm_piano_origin import load_origin

ROOT = Path(__file__).resolve().parents[1]
MM = 1000.


def _arm(side):
    right = OpenArmIK(side="right")
    return right if side == "right" else OpenArmIK(side="left", model=right.setup.model)


def _solve(ik, xyz_mm, quat, seed, note):
    q = np.asarray(ik.inverse(np.r_[np.asarray(xyz_mm) / MM, quat], np.asarray(seed),
                              max_iterations=100, position_tolerance=4e-6,
                              orientation_tolerance=6e-5), dtype=float)
    lo, hi = ik.limits[:, 0], ik.limits[:, 1]
    if np.any(q < lo) or np.any(q > hi):
        raise ValueError(f"{note} 逆解超出关节限位")
    return q


def _find(points, side, note):
    for point in points[side].values():
        if point.note == note:
            return point
    raise ValueError(f"{side} 点表没有 {note}")


def emit_config(args):
    """Bake the probe poses into a config the console can play without IK.

    Everything is measured from the piano origin (the left index on A3). The
    transfer sweep runs on one plane above the origin, where a servo dip cannot
    reach the keys; the descent floor is a separate, slow, purely vertical move,
    so the two risks (lateral lag, vertical droop) are measured independently.
    """
    points, _, digest = load_origin()
    ik = _arm("left")
    wrist = WristModel(ik)
    origin = _find(points, "left", args.origin)
    start, goal = _find(points, "left", args.point), _find(points, "left", args.goal)
    seed = np.deg2rad(origin.deg)
    quat = wrist.forward(seed)[3:]

    def at(point, dz, previous, note):
        return _solve(ik, np.asarray(point.xyz, dtype=float) + np.array([0., 0., dz]),
                      quat, previous, note)

    sweep = at(origin, args.sweep_mm, seed, "扫描面")
    floor = at(origin, args.floor_mm, sweep, "下限")
    left = at(start, args.sweep_mm, sweep, f"{start.note} 扫描面")
    right = at(goal, args.sweep_mm, left, f"{goal.note} 扫描面")
    ordered = dict(origin=seed, sweep=sweep, floor=floor, point=left, goal=right)
    planes = dict(origin=0., sweep=args.sweep_mm, floor=args.floor_mm,
                  point=args.sweep_mm, goal=args.sweep_mm)
    origin_z = float(origin.xyz[2])
    for name, q in ordered.items():
        z = float(wrist.forward(np.asarray(q, dtype=float))[2]) * MM
        if z - origin_z < -0.05:
            raise SystemExit(f"{name} 落在原位下方 {origin_z - z:.2f} mm，拒绝生成")
    document = dict(schema=2, origin=args.origin, point=args.point, goal=args.goal,
                    origin_z_mm=round(origin_z, 6),
                    sweep_mm=args.sweep_mm, floor_mm=args.floor_mm,
                    hold_s=args.hold_s, lift_s=args.lift_s, descend_s=args.descend_s,
                    delays_s=list(args.delays), points_sha256=digest,
                    left_deg={k: [round(float(v), 6) for v in np.rad2deg(q)]
                              for k, q in ordered.items()})
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(document, ensure_ascii=False, indent=2), encoding="utf8")
    print(f"{args.out}  原位 {args.origin}@{origin_z:.2f} mm · {args.point}→{args.goal} · "
          f"扫描面 {args.sweep_mm:g} mm · 下限 {args.floor_mm:g} mm")
    print(f"{'姿':6s} {'平面':>6s} {'腕Z':>9s} {'ΔZ':>7s}   " +
          " ".join(f"{f'J{i}':>7s}" for i in range(1, 8)))
    for name, q in ordered.items():
        z = float(wrist.forward(np.asarray(q, dtype=float))[2]) * MM
        text = " ".join(f"{v:+7.2f}" for v in np.rad2deg(q))
        print(f"{name:6s} {planes[name]:+6.1f} {z:9.2f} {z - origin_z:+7.2f}   {text}")



def _wrist_z(side, model, values):
    return float(model.forward(np.asarray(values, dtype=float))[2]) * MM


def check(args):
    """Replay the console plan offline and report the lowest wrist point."""
    from openarm_joint_mapping import load_mapping
    from openarm_monitor_motion import MotionPlanner

    document = json.loads(args.config.read_text(encoding="utf8"))
    version, mappings = load_mapping(ROOT / "configs/openarm_joint_mapping.json", hardware=True)
    planner = MotionPlanner(version, mappings, virtual=False)
    model = WristModel(planner.arms["left"])
    origin = np.deg2rad(np.asarray(document["left_deg"]["origin"], dtype=float))
    current = {("left", j): float(v) for j, v in enumerate(origin, 1)} | \
              {("right", j): 0. for j in range(1, 8)}
    plan, _ = planner.prepare_drop_probe(current, holding=None)
    keys = plan["keys"]
    index = {key: i for i, key in enumerate(keys)}
    origin_z = _wrist_z("left", model, origin)

    print(f"{args.config.name}: 共 {plan['duration']:.2f} s，{len(plan['steps'])} 段，"
          f"{len(keys)} 轴；原位腕 Z {origin_z:.2f} mm")
    print(f"{'段':30s} {'时长':>5s} {'起ΔZ':>7s} {'止ΔZ':>7s} {'最低ΔZ':>7s} "
          f"{'J3峰':>6s} {'J4峰':>6s}")
    lowest, where, t0 = 1e9, "", 0.
    for name, seconds, _ in plan["steps"]:
        count = max(int(round(seconds / args.period)) + 1, 2)
        stamps = [t0 + k * seconds / (count - 1) for k in range(count)]
        samples = [plan["trajectory"].sample(t) for t in stamps]
        z = [_wrist_z("left", model, q) for q, _ in samples]
        peaks = {}
        for joint in (3, 4):
            i = index[("left", joint)]
            peaks[joint] = max(abs(math.degrees(v[i])) for _, v in samples)
        low = min(z)
        if low < lowest:
            lowest, where = low, name
        print(f"{name:30s} {seconds:5.2f} {z[0] - origin_z:+7.2f} {z[-1] - origin_z:+7.2f} "
              f"{low - origin_z:+7.2f} {peaks[3]:6.1f} {peaks[4]:6.1f}")
        t0 += seconds
    print()
    print(f"全程最低点 原位 {lowest - origin_z:+.2f} mm（{where}）；"
          f"可用下限 {-args.budget_mm:+.2f} mm，余量 {lowest - origin_z + args.budget_mm:.2f} mm")
    if lowest - origin_z < -args.budget_mm:
        raise SystemExit("计划低于可用空间，拒绝使用")
    return lowest - origin_z


def _segments(block, sequence):
    """Slice one job's samples by the console's own step list."""
    out, t0 = [], 0.
    for name, duration in sequence:
        t1 = t0 + float(duration)
        part = [item for item in block if t0 - 1e-9 <= item[0] < t1 - 1e-9]
        if len(part) >= 3:
            out.append((name, part))
        t0 = t1
    return out


def _stats(model, side, part, origin_z=0.):
    zc = [_wrist_z(side, model, t) for _, t, _ in part]
    zm = [_wrist_z(side, model, m) for _, _, m in part]
    err = [m - c for m, c in zip(zm, zc)]
    return dict(samples=len(part), cmd_sag=min(zc) - min(zc[0], zc[-1]),
                low=min(zm) - origin_z, peak=min(err),
                residual=float(np.mean(err[-5:])),
                span=part[-1][0] - part[0][0])


def _origin_z(config, side, model):
    """Wrist Z of the piano origin, the datum every clearance figure uses."""
    try:
        document = json.loads(Path(config).read_text(encoding="utf8"))
        return _wrist_z(side, model, np.deg2rad(np.asarray(document["left_deg"]["origin"],
                                                         dtype=float)))
    except (OSError, KeyError, ValueError):
        return 0.


def analyze(args):
    model = WristModel(_arm(args.side))
    origin_z = _origin_z(args.config, args.side, model)
    wanted = set(args.request_ids.split(",")) if args.request_ids else None
    offset = 0 if args.side == "left" else 7
    probe, rows = None, {}
    with Path(args.log).open(encoding="utf8") as stream:
        for line in stream:
            if "motion.drop_probe" in line:
                row = json.loads(line)
                data = row.get("data") or {}
                if data.get("sequence"):
                    probe = (row.get("request_id"), [(s["name"], s["duration_s"])
                                                     for s in data["sequence"]])
            if '"motion.sample"' not in line:
                continue
            row = json.loads(line)
            if row.get("event") != "motion.sample":
                continue
            data = row.get("data") or {}
            target, measured = data.get("target"), data.get("measured")
            if not target or not measured:
                continue
            if len(target) == 14:
                target, measured = target[offset:offset + 7], measured[offset:offset + 7]
            rows.setdefault(row.get("request_id"), []).append(
                (data.get("t", 0.), target, measured))

    if probe and (wanted is None or probe[0] in wanted):
        rid, sequence = probe
        block = sorted(rows.get(rid, []), key=lambda item: item[0])
        if not block:
            raise SystemExit(f"日志里没有 request {rid} 的采样")
        entries = [(name, _stats(model, args.side, part, origin_z))
                   for name, part in _segments(block, sequence)]
        print(f"{'步骤':34s} {'样本':>4s} {'最低ΔZ':>7s} {'指令下探':>8s} {'峰值误差':>8s} "
              f"{'末段残差':>8s}")
        for name, st in entries:
            print(f"{name:34s} {st['samples']:4d} {st['low']:7.2f} {st['cmd_sag']:8.2f} "
                  f"{st['peak']:8.2f} {st['residual']:8.2f}")
        holds = [st for name, st in entries if "保持" in name]
        moves = [st for name, st in entries if "→" in name]
        if args.json:
            Path(args.json).write_text(json.dumps(
                dict(request_id=rid, segments=[dict(name=name, **st) for name, st in entries]),
                ensure_ascii=False, indent=2), encoding="utf8")
        print()
        deepest = min(st["low"] for _, st in entries)
        print(f"实测最低点 原位 {deepest:+.2f} mm"
              + ("  （仍在原位上方）" if deepest >= 0 else "  （低于原位！）"))
        if moves:
            print(f"原因 1 指令下探   最小 {min(st['cmd_sag'] for st in moves):+.2f} mm")
            print(f"原因 2+3 峰值     最深 {min(st['peak'] for st in moves):+.2f} mm")
        if holds:
            print(f"原因 3 末段残差   平均 {np.mean([st['residual'] for st in holds]):+.2f} mm "
                  f"[{min(st['residual'] for st in holds):+.2f}, "
                  f"{max(st['residual'] for st in holds):+.2f}]")
        return

    if not rows:
        raise SystemExit("日志里没有匹配的 motion.sample 行")
    print(f"{'步骤 (request)':16s} {'样本':>4s} {'最低ΔZ':>7s} {'指令下探':>8s} "
          f"{'峰值误差':>8s} {'末段残差':>8s} {'日志跨度':>8s}")
    result = []
    for rid, block in rows.items():
        if wanted is not None and rid not in wanted:
            continue
        block.sort(key=lambda item: item[0])
        st = _stats(model, args.side, block, origin_z)
        print(f"{rid[:16]:16s} {st['samples']:4d} {st['low']:7.2f} {st['cmd_sag']:8.2f} "
              f"{st['peak']:8.2f} {st['residual']:8.2f} {st['span']:8.3f}")
        result.append(dict(request_id=rid, **st))
    if result:
        print()
        print(f"原因 1 指令下探   最小 {min(r['cmd_sag'] for r in result):+.2f} mm")
        print(f"原因 2+3 峰值     最深 {min(r['peak'] for r in result):+.2f} mm")
        print(f"原因 3 末段残差   平均 {np.mean([r['residual'] for r in result]):+.2f} mm")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)

    cfg = sub.add_parser("config", help="生成控制台用的点位配置")
    cfg.add_argument("--origin", default="A3", help="原位（左手食指键）")
    cfg.add_argument("--point", default="G3")
    cfg.add_argument("--goal", default="D3")
    cfg.add_argument("--sweep-mm", type=float, default=22.,
                     help="往返所在平面，默认原位上方 22 mm")
    cfg.add_argument("--floor-mm", type=float, default=6., help="慢速下探下限，默认 6 mm")
    cfg.add_argument("--hold-s", type=float, default=3.)
    cfg.add_argument("--lift-s", type=float, default=2., help="每次升降用时")
    cfg.add_argument("--descend-s", type=float, default=6., help="下探到下限的用时，宜慢")
    cfg.add_argument("--delays", type=float, nargs="+", default=[0.15, 0.3, 0.6, 1.0])
    cfg.add_argument("--out", type=Path, required=True)

    run = sub.add_parser("check", help="离线复盘这条计划，报最低腕点")
    run.add_argument("--config", type=Path, default=ROOT / "configs/openarm_drop_probe.json")
    run.add_argument("--period", type=float, default=.01, help="采样周期，默认 10 ms")
    run.add_argument("--budget-mm", type=float, default=12., help="原位下方的可用空间")

    read = sub.add_parser("analyze", help="读控制台日志，拆出三项误差")
    read.add_argument("--log", type=Path, required=True)
    read.add_argument("--config", type=Path, default=ROOT / "configs/openarm_drop_probe.json")
    read.add_argument("--side", choices=("left", "right"), default="left")
    read.add_argument("--request-ids", help="逗号分隔，只分析这些步骤")
    read.add_argument("--json", type=Path)

    args = parser.parse_args(argv)
    dict(config=emit_config, check=check, analyze=analyze)[args.command](args)


if __name__ == "__main__":
    main()
