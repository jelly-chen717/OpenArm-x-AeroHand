"""The simulation-only wrist preset library for fixed-hand scores."""
import json
from pathlib import Path


WEI_YI_SCORE = "唯一（G3-G4 固定双手·72 BPM·两遍）"
PROFILE_COMMENT = "# wrist_profile = wei_yi_g3_g4"
PROFILE_PATH = Path(__file__).with_name("wei_yi_wrist_profile.json")


def uses_fixed_wrist(lines):
    return any(line.strip() == PROFILE_COMMENT for line in lines)


def load_wrist_profile():
    return json.loads(PROFILE_PATH.read_bytes())


def resolve_presets(profile, pitch_mm, scene_config):
    """Map (side, index) -> joints_deg for one key pitch.

    One hand may hold several presets; the score's own ``arm_move`` index
    selects which one applies. A side entry written in the old single-pose
    form (``{"index": ..., "joints_deg": ...}``) is still accepted as a
    one-item list. A pitch block whose ``scene`` signature does not match the
    running scene yields no presets, so the caller falls back to generic IK.
    """
    block = profile.get("simulation", {}).get(f"{pitch_mm:g}", {})
    if any(scene_config.get(key) != value for key, value in block.get("scene", {}).items()):
        return {}
    presets = {}
    for side in ("left", "right"):
        entry = block.get(side)
        if not isinstance(entry, dict):
            continue
        items = entry.get("presets")
        if items is None:
            items = [entry] if "index" in entry else []
        for item in items:
            presets[side, int(item["index"])] = item["joints_deg"]
    return presets
