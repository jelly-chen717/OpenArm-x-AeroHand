"""Compile console positioning and excerpts with the current physical piano calibration."""
from openarm_joint_mapping import finite
from openarm_piano_origin import SIDES, load_origin, position_trial
from openarm_piano_performance import PASSIVE, SCOPES, compile_performance, preparation_moves
from openarm_piano_wrist import US_PER_S, WristPath, compile_fixed_wrist, held_point
from openarm_start_pose import PoseStep


def compile_trial(payload, held_plan, mappings, *, compile_curve=compile_fixed_wrist):
    scope = payload.get("scope")
    run = payload.get("anchor_run", 3)
    if type(run) is not int or run not in (1, 2, 3) or scope not in ("start", *SCOPES):
        raise ValueError("请选择要定位或试弹的范围。")
    if scope == "start":
        points, anchors, digest = load_origin()
        steps, info, fingers = position_trial(payload, (points, anchors, digest))
        side = info["side"]
        target, anchor = points[side][info["target_key"]], anchors[side]
        source = held_point(points[side], side, (held_plan or {}).get("goal", {}))
        entry = 0.
        if source is None and target != anchor:
            entry = 3.
            steps.insert(0, PoseStep(f"{side} 钢琴原位 · {anchor.note}",
                                     anchor.deg if side == "right" else PASSIVE,
                                     anchor.deg if side == "left" else PASSIVE, entry))
            source = anchor
        length, moves = preparation_moves({side: source}, {side: target}, (points, anchors, digest),
                                          mappings, round(entry*US_PER_S), steps[-1].duration_s, compile_curve)
        step = steps[-1]
        steps[-1] = PoseStep(step.name, step.right_deg, step.left_deg, length)
        info.update(prepare_s=entry + length, start_key=(source or anchor).key)
        paths = {side: WristPath(preparation=(moves[side],))} if moves else None
        return steps, info, fingers, paths

    speed = finite(payload.get("speed", .35))
    if not .35 <= speed <= 1.:
        raise ValueError("试弹倍率范围为 0.35 至 1。")
    # Earlier C4 trial requests keep their right-hand scope on the current table.
    hand = payload.get("trial_hand", "right" if run in (1, 2) else "both")
    if hand not in ("both", "right"):
        raise ValueError("请选择双手或右手试弹。")
    return compile_performance(payload.get("score_id", "jin-chords"), held_plan, mappings,
                               scope=scope, speed=speed, sides=SIDES if hand == "both" else ("right",),
                               trial=True, compile_curve=compile_curve)
