"""Compile fixed-pose piano transfers with V1 IK and sample the joint curves."""
from dataclasses import dataclass
from functools import lru_cache
from math import ceil, radians, sqrt
from threading import Lock

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq

from build_openarm_piano_points import WristModel
from openarm_app.kinematics import OpenArmIK
from openarm_app.kinematics.openarm_ik import IKConvergenceError
from openarm_piano_origin import WristPoint
from openarm_trajectory import Trajectory

US_PER_S = 1_000_000
MIN_MOVE_US = 120_000
MAX_KNOT_MM = 5.


def _progress(u):
    return u**3 * (10 + u * (-15 + 6*u))


def _rate(u):
    return 30 * u**2 * (1-u)**2


def _acceleration(u):
    return 60 * u * (1-u) * (1-2*u)


def held_point(points, side, held):
    """Recognize a calibrated commanded pose, independently of encoder lag."""
    for point in points.values():
        if all(held.get((side, j)) == radians(q) for j, q in enumerate(point.deg, 1)):
            return point
    return None


@dataclass(frozen=True)
class FixedWristCurve:
    side: str
    source: WristPoint
    target: WristPoint
    xyz_start_mm: tuple
    xyz_finish_mm: tuple
    quaternion: tuple
    point_table_sha256: str
    spline: PchipInterpolator
    speed_per_axis: tuple
    acceleration_bound: float
    xyz_error_mm: tuple
    orientation_error_deg: float
    max_knot_step_deg: float
    min_joint_margin_deg: float

    def sample(self, u, span):
        progress = _progress(u)
        return tuple(self.spline(progress)), tuple(self.spline(progress, 1) * (_rate(u)/span))

    def duration_us(self, limits):
        peak_time = max(peak / limit for peak, limit in zip(self.speed_per_axis, limits))
        # Initial timing for the long transfer identified in the hardware log.
        trial_us = 4*US_PER_S if (self.side, self.source.note, self.target.note) == ("right", "C4", "A4") else 0
        return max(MIN_MOVE_US, trial_us, ceil(peak_time * US_PER_S))

    def metadata(self):
        return dict(source=self.source.note, target=self.target.note, frame="arm_origin",
                    source_xyz_mm=self.xyz_start_mm, target_xyz_mm=self.xyz_finish_mm,
                    quaternion_wxyz=self.quaternion, points_sha256=self.point_table_sha256,
                    knots=len(self.spline.x), fk_samples=8*(len(self.spline.x)-1)+1,
                    max_error_xyz_mm=self.xyz_error_mm, max_orientation_error_deg=self.orientation_error_deg,
                    max_knot_step_deg=self.max_knot_step_deg, min_joint_margin_deg=self.min_joint_margin_deg)


def _solve_knots(arm, source, target, quaternion, count, neighbours):
    start = np.deg2rad(source.deg)
    finish = np.deg2rad(target.deg)
    references = sorted((source, *neighbours, target), key=lambda point: point.xyz[1])
    reference_y = [point.xyz[1] for point in references]
    reference_q = np.deg2rad([point.deg for point in references]).T
    knots = [start]
    for i, xyz in enumerate(np.linspace(source.xyz, target.xyz, count+1)[1:-1], 1):
        previous = knots[-1]
        estimated = previous + (finish-previous)/(count-i+1)
        nearby = np.array([np.interp(xyz[1], reference_y, q) for q in reference_q])
        for seed in (estimated, nearby, previous):
            try:
                result = arm.inverse(np.r_[xyz/1000, quaternion], seed, max_iterations=100,
                                     position_tolerance=4e-6, orientation_tolerance=6e-5)
                knots.append(result)
                break
            except IKConvergenceError as exc:
                error = exc
        else:
            raise error
    return PchipInterpolator(np.linspace(0, 1, count+1), [*knots, finish], axis=0)


def _derivative_bounds(spline):
    """Bound each segment on both sides of the spline's acceleration jumps."""
    speed = np.zeros(7)
    acceleration = 0.
    u0 = 0.
    for end, width, (a, b, c, _) in zip(spline.x[1:], np.diff(spline.x), spline.c.transpose(1, 0, 2)):
        u1 = brentq(lambda u: _progress(u) - end, u0, 1.) if end < 1 else 1.
        stationary = np.divide(-b, 3*a, out=np.zeros_like(b), where=a != 0).clip(0, width)
        dq = np.maximum.reduce([abs(c), abs((3*a*width + 2*b)*width + c),
                                abs((3*a*stationary + 2*b)*stationary + c)])
        ddq = np.maximum(abs(2*b), abs(6*a*width + 2*b))
        rate = _rate(min(u1, max(u0, .5)))
        critical = ((3 - sqrt(3))/6, (3 + sqrt(3))/6)
        rate_change = max(abs(_acceleration(u)) for u in
                          (u0, u1, *(u for u in critical if u0 < u < u1)))
        speed = np.maximum(speed, dq * rate)
        acceleration = max(acceleration, float(max(ddq * rate**2 + dq * rate_change)))
        u0 = u1
    return tuple(speed), acceleration


def _compile_curve(arm, wrist, source, target, anchor, neighbours, digest):
    xyz_start = (anchor.xyz[0], source.xyz[1], anchor.xyz[2])
    xyz_finish = (anchor.xyz[0], target.xyz[1], anchor.xyz[2])
    count = ceil(abs(xyz_start[1] - xyz_finish[1])/MAX_KNOT_MM)
    quaternion = wrist.forward(np.deg2rad(anchor.deg))[3:]
    # Use the calibration plane even if the stored waypoint floats differ.
    start = WristPoint(source.key, source.physical_key, source.note, xyz_start, source.deg)
    finish = WristPoint(target.key, target.physical_key, target.note, xyz_finish, target.deg)
    best = None
    for _ in range(4):
        try:
            spline = _solve_knots(arm, start, finish, quaternion, count, neighbours)
        except IKConvergenceError as exc:
            error = str(exc)
        else:
            actual = np.array([wrist.forward(q) for q in spline(np.linspace(0, 1, 8*count+1))])
            xyz_error = np.abs(actual[:, :3]*1000 - np.linspace(xyz_start, xyz_finish, len(actual))).max(axis=0)
            angle_error = float(np.rad2deg(2*np.arccos(np.clip(np.abs(actual[:, 3:] @ quaternion), 0, 1))).max())
            error_ratio = max(max(xyz_error)/.1, angle_error/.05)
            if best is None or error_ratio < best[0]:
                best = error_ratio, spline, tuple(xyz_error), angle_error
            if error_ratio <= 1.:
                break
        count *= 2
    if best is None:
        raise ValueError(f"{arm.side} {source.note}→{target.note} 固定腕姿逆解未能生成：{error}")
    _, spline, xyz_error, angle_error = best
    speed, acceleration = _derivative_bounds(spline)
    knots = spline(spline.x)
    knot_step = float(np.rad2deg(np.abs(np.diff(knots, axis=0)).max()))
    joint_margin = float(np.rad2deg(np.minimum(knots - arm.limits[:, 0], arm.limits[:, 1] - knots).min()))
    return FixedWristCurve(arm.side, source, target, xyz_start, xyz_finish, tuple(quaternion),
                           digest, spline, speed, acceleration, xyz_error, angle_error, knot_step, joint_margin)


class FixedWristCompiler:
    def __init__(self, arms, lock=None):
        self.arms = arms
        self.wrists = {}
        self.lock = lock if lock is not None else Lock()
        self.cached = lru_cache(maxsize=1024)(_compile_curve)

    def __call__(self, side, source, target, points, anchor, digest):
        lo, hi = sorted((source.xyz[1], target.xyz[1]))
        neighbours = tuple(point for _, point in sorted(points.items()) if lo < point.xyz[1] < hi)
        with self.lock:
            arm = self.arms[side]
            if side not in self.wrists:
                self.wrists[side] = WristModel(arm)
            return self.cached(arm, self.wrists[side], source, target, anchor, neighbours, digest)


@lru_cache(maxsize=1)
def _standalone_compiler():
    right = OpenArmIK(side="right")
    return FixedWristCompiler({"right": right, "left": OpenArmIK(side="left", model=right.setup.model)})


def compile_fixed_wrist(side, source, target, points, anchor, digest):
    return _standalone_compiler()(side, source, target, points, anchor, digest)


@dataclass(frozen=True)
class WristTransfer:
    start_us: int
    finish_us: int
    press_us: int | None
    profile: FixedWristCurve
    speed_override: tuple = ()

    @property
    def target(self):
        return self.profile.target

    def metadata(self):
        span = (self.finish_us - self.start_us)/US_PER_S
        return dict(start_s=self.start_us/US_PER_S, finish_s=self.finish_us/US_PER_S,
                    press_s=None if self.press_us is None else self.press_us/US_PER_S, duration_s=span,
                    peak_velocity_bound_rad_s=max(self.profile.speed_per_axis)/span,
                    peak_acceleration_bound_rad_s2=self.profile.acceleration_bound/span**2,
                    **self.profile.metadata())


@dataclass(frozen=True)
class WristPath:
    points: tuple = ()
    transfers: tuple = ()
    preparation: tuple = ()


@dataclass(frozen=True)
class WristTrajectory(Trajectory):
    transfers: dict

    def interpolate(self, start, q0, q1, u, span):
        move = self.transfers.get(round(start*US_PER_S))
        if move is None:
            return super().interpolate(start, q0, q1, u, span)
        return move.profile.sample(u, span)

    def peak_bounds(self, start, q0, q1, span):
        move = self.transfers.get(round(start*US_PER_S))
        if move is None:
            return super().peak_bounds(start, q0, q1, span)
        return max(move.profile.speed_per_axis)/span, move.profile.acceleration_bound/span**2

    def speeds_at(self, elapsed):
        for move in self.transfers.values():
            if move.speed_override and move.start_us <= elapsed*US_PER_S <= move.press_us:
                return dict(zip(self.keys, move.speed_override))
        return {}
