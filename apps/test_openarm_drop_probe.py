"""The console drop probe is a fixed step recipe read from configs/."""
import json
import math
from pathlib import Path

import numpy as np
import pytest

from build_openarm_piano_points import WristModel
from openarm_joint_mapping import load_mapping
from openarm_monitor_motion import MotionPlanner, SIDES

ROOT = Path(__file__).resolve().parents[1]
PROBE = json.loads((ROOT / "configs/openarm_drop_probe.json").read_text(encoding="utf8"))


@pytest.fixture(scope="module")
def planner():
    version, mappings = load_mapping(ROOT / "configs/openarm_joint_mapping.json", hardware=True)
    return MotionPlanner(version, mappings, virtual=False)


def test_drop_probe_runs_from_the_piano_origin(planner):
    current = dict(planner.home)
    # The console always hands over the axes it already holds, which is how the
    # right arm ends up in the plan without being in any step.
    plan, request = planner.prepare_drop_probe(current, holding=current, delays=[0.2, 1.0])

    names = [name for name, _, _ in plan["steps"]]
    assert names[0].startswith("原位保持（钢琴原位")
    assert names[1] == f"抬到扫描面 +{PROBE['sweep_mm']:g} mm"
    assert names[3].startswith("就位")
    assert sum(name.startswith("第1组") for name in names) == 4
    assert sum(name.startswith("第2组") for name in names) == 4
    assert names[-1] == "收尾保持"
    assert len(plan["keys"]) == 14, "右手不进步骤表，也要按实测位置保持"
    assert {side for side, _ in plan["keys"]} == set(SIDES)

    # Holds plus the fixed approach and every transfer, in seconds.
    expected = 3. + 2. + 3. + 2. + 3. + (0.2 + 3. + 0.2 + 3.) + (1. + 3. + 1. + 3.) + 6. + 3. + 2. + 3.
    assert plan["duration"] == pytest.approx(expected, abs=1e-6)
    assert request["drop_probe"]["delays_s"] == [0.2, 1.0]
    assert request["drop_probe"]["sweep_mm"] == PROBE["sweep_mm"]
    assert request["drop_probe"]["floor_mm"] == PROBE["floor_mm"]

    for _, q in plan["trajectory"].points:
        assert all(math.isfinite(v) for v in q)


def test_every_baked_pose_stays_above_the_origin_plane(planner):
    model = WristModel(planner.arms["left"])
    heights = {name: float(model.forward(np.deg2rad(np.asarray(q, dtype=float)))[2]) * 1000.
               for name, q in PROBE["left_deg"].items()}
    origin = heights["origin"]
    assert origin == pytest.approx(PROBE["origin_z_mm"], abs=.05)
    for name, z in heights.items():
        assert z - origin >= -.05, f"{name} 落在原位下方"
    assert heights["sweep"] - origin == pytest.approx(PROBE["sweep_mm"], abs=.05)
    assert heights["floor"] - origin == pytest.approx(PROBE["floor_mm"], abs=.05)
    assert heights["point"] - origin == pytest.approx(PROBE["sweep_mm"], abs=.05)
    assert heights["goal"] - origin == pytest.approx(PROBE["sweep_mm"], abs=.05)


def test_drop_probe_rejects_an_unusable_delay(planner):
    for delays in ([], [0.], [-1.], [31.]):
        with pytest.raises(ValueError):
            planner.prepare_drop_probe(dict(planner.home), holding=None, delays=delays)
