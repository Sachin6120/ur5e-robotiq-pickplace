#!/usr/bin/env python3
"""CS1/CS2 quintic action-chunk splice, separate from frozen CS0.3 code."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicHermiteSpline

import cs03_common as C

CONDITIONS = ("M0", "M1", "M2", "M3", "M4")
DESCRIPTIONS = {
    "M0": "uninterrupted nominal trajectory",
    "M1": "raw position-disagreement chunks",
    "M2": "quintic-smoothed position-disagreement chunks",
    "M3": "raw position-and-velocity-disagreement chunks",
    "M4": "quintic-smoothed position-and-velocity-disagreement chunks",
}
SPLICE_S = 0.25
N_CHUNKS = 5  # k=0..4; the final even chunk ends at the common nominal target
VALIDATION_STEP_S = 0.001
MAX_PLAN_BUILD_S_PER_CHUNK = 0.050


def _vector(values, name: str) -> np.ndarray:
    x = np.asarray(values, dtype=float)
    if x.shape != (len(C.ARM_JOINTS),) or not np.isfinite(x).all():
        raise ValueError(f"{name} must contain six finite joint values")
    return x


@dataclass(frozen=True)
class QuinticSplice:
    duration_s: float
    coefficients: np.ndarray  # ascending powers of tau, shape (6, 6)

    def sample(self, t_s: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if not math.isfinite(t_s) or not 0.0 <= t_s <= self.duration_s:
            raise ValueError("splice sample time outside duration")
        u = t_s / self.duration_s
        c = self.coefficients
        p = c[:, 0] + u*(c[:, 1] + u*(c[:, 2] + u*(c[:, 3] + u*(c[:, 4] + u*c[:, 5]))))
        v = (c[:, 1] + u*(2*c[:, 2] + u*(3*c[:, 3] + u*(4*c[:, 4] + u*5*c[:, 5])))) / self.duration_s
        a = (2*c[:, 2] + u*(6*c[:, 3] + u*(12*c[:, 4] + u*20*c[:, 5]))) / self.duration_s**2
        return p, v, a


def quintic_splice(p0, v0, a0, p1, v1, a1, duration_s: float) -> QuinticSplice:
    """Match position, velocity and acceleration at both ends, per joint."""
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError("splice duration must be finite and positive")
    p0, v0, a0, p1, v1, a1 = (
        _vector(x, name) for x, name in zip(
            (p0, v0, a0, p1, v1, a1),
            ("p0", "v0", "a0", "p1", "v1", "a1")))
    d = duration_s
    c0, c1, c2 = p0, v0*d, 0.5*a0*d*d
    e0 = p1 - (c0 + c1 + c2)
    e1 = v1*d - (c1 + 2*c2)
    e2 = a1*d*d - 2*c2
    coefficients = np.stack((c0, c1, c2,
                             10*e0 - 4*e1 + 0.5*e2,
                             -15*e0 + 7*e1 - e2,
                             6*e0 - 3*e1 + 0.5*e2), axis=1)
    return QuinticSplice(d, coefficients)


def _point(chunk: C.Chunk, t_s: float) -> C.ChunkPoint:
    return next(p for p in chunk.points
                if abs(p.time_from_start_s - t_s) < 1e-9)


def _cubic_acc(left: C.ChunkPoint, right: C.ChunkPoint, at_s: float) -> np.ndarray:
    t = [left.time_from_start_s, right.time_from_start_s]
    curve = CubicHermiteSpline(t,
        np.stack((left.positions, right.positions)),
        np.stack((left.velocities, right.velocities)), axis=0)
    return np.asarray(curve(at_s, 2), dtype=float)


def _copy_chunk(chunk: C.Chunk, condition: str) -> C.Chunk:
    return C.Chunk(chunk.index, condition, chunk.nominal_offset_s,
                   [C.ChunkPoint(p.time_from_start_s, list(p.positions),
                                 list(p.velocities)) for p in chunk.points],
                   list(chunk.pos_offset_applied), list(chunk.vel_offset_applied))


def build_raw_plan(condition: str, p0: list[float]) -> list[C.Chunk]:
    if condition not in CONDITIONS:
        raise ValueError(f"unknown condition {condition}")
    _vector(p0, "p0")
    if condition == "M0":
        return [_copy_chunk(C.build_chunk("A0", 0, p0), condition)]
    original = "A2" if condition in ("M1", "M2") else "A4"
    return [_copy_chunk(C.build_chunk(original, k, p0), condition)
            for k in range(N_CHUNKS)]


def build_plan(condition: str, p0: list[float]) -> tuple[list[C.Chunk], list[C.Chunk], list[dict]]:
    """Return executed plan, untouched raw-policy plan, and build metadata.

    Both paired conditions use identical raw chunks. The splice replaces only
    points 0.05..0.25 s of each incoming chunk k>=1. Subsequent points,
    publication times, terminal zero and the 6 s nominal target are unchanged.
    """
    raw = build_raw_plan(condition, p0)
    plan = [_copy_chunk(ch, condition) for ch in raw]
    metadata: list[dict] = []
    for k, ch in enumerate(plan):
        start = time.perf_counter()
        if condition in ("M2", "M4") and k:
            prev, incoming = raw[k-1], raw[k]
            left_prev = _point(prev, C.CHUNK_PERIOD_S - C.CHUNK_SAMPLE_DT_S)
            at_start = _point(prev, C.CHUNK_PERIOD_S)
            at_end = _point(incoming, SPLICE_S)
            right_next = _point(incoming, SPLICE_S + C.CHUNK_SAMPLE_DT_S)
            a0 = _cubic_acc(left_prev, at_start, C.CHUNK_PERIOD_S)
            a1 = _cubic_acc(at_end, right_next, SPLICE_S)
            curve = quintic_splice(at_start.positions, at_start.velocities, a0,
                                   at_end.positions, at_end.velocities, a1,
                                   SPLICE_S)
            validate_quintic_curve(curve, C.envelope_bounds(p0))
            for pt in ch.points:
                if pt.time_from_start_s <= SPLICE_S + 1e-9:
                    q, v, _ = curve.sample(pt.time_from_start_s)
                    pt.positions, pt.velocities = q.tolist(), v.tolist()
            metadata.append(dict(chunk_index=k, splice_duration_s=SPLICE_S,
                start=dict(p=at_start.positions, v=at_start.velocities, a=a0.tolist()),
                end=dict(p=at_end.positions, v=at_end.velocities, a=a1.tolist()),
                coefficients=curve.coefficients.tolist(),
                build_wall_s=time.perf_counter()-start))
        else:
            metadata.append(dict(chunk_index=k, splice_duration_s=0.0,
                                 build_wall_s=time.perf_counter()-start))
    validate_plan(plan, p0)
    if any(m["build_wall_s"] > MAX_PLAN_BUILD_S_PER_CHUNK for m in metadata):
        raise RuntimeError("plan preparation exceeded the predeclared per-chunk bound")
    return plan, raw, metadata


def validate_cubic_segment(left: C.ChunkPoint, right: C.ChunkPoint,
                           bounds: list[tuple[float, float]]) -> None:
    """Check the actual p/v Hermite curve between waypoints, including extrema."""
    t0, t1 = left.time_from_start_s, right.time_from_start_s
    if not (math.isfinite(t0) and math.isfinite(t1) and t1 > t0):
        raise ValueError("waypoint times must increase")
    q = np.stack((_vector(left.positions, "left positions"),
                  _vector(right.positions, "right positions")))
    v = np.stack((_vector(left.velocities, "left velocities"),
                  _vector(right.velocities, "right velocities")))
    spline = CubicHermiteSpline([t0, t1], q, v, axis=0)
    grid = np.linspace(t0, t1, max(2, math.ceil((t1-t0)/VALIDATION_STEP_S)+1))
    positions, velocities = spline(grid), spline(grid, 1)
    for j, (lo, hi) in enumerate(bounds):
        if (not np.isfinite(positions[:, j]).all() or
            not np.isfinite(velocities[:, j]).all() or
            np.min(positions[:, j]) < lo - 1e-9 or
            np.max(positions[:, j]) > hi + 1e-9 or
            np.max(np.abs(positions[:, j])) > C.LIMIT_POS_RAD + 1e-9 or
            np.max(np.abs(velocities[:, j])) > C.LIMIT_VEL_RAD_S + 1e-9):
            raise ValueError(f"interpolated command limit on {C.ARM_JOINTS[j]}")


def validate_quintic_curve(curve: QuinticSplice,
                           bounds: list[tuple[float, float]]) -> None:
    """Check the planned splice at 1 ms, as well as controller segments."""
    for t in np.linspace(0.0, curve.duration_s,
                         math.ceil(curve.duration_s/VALIDATION_STEP_S)+1):
        q, v, _ = curve.sample(float(t))
        for j, (lo, hi) in enumerate(bounds):
            if (not math.isfinite(q[j]) or not math.isfinite(v[j]) or
                q[j] < lo-1e-9 or q[j] > hi+1e-9 or
                abs(q[j]) > C.LIMIT_POS_RAD+1e-9 or
                abs(v[j]) > C.LIMIT_VEL_RAD_S+1e-9):
                raise ValueError(f"quintic splice limit on {C.ARM_JOINTS[j]}")


def validate_plan(plan: list[C.Chunk], p0: list[float]) -> None:
    """Validate waypoints and controller cubic segments before publication."""
    bounds = C.envelope_bounds(p0)
    C.assert_plan_within_envelope(plan, p0)
    for k, chunk in enumerate(plan):
        if not chunk.points or chunk.index != k:
            raise ValueError("invalid chunk index or empty chunk")
        if k == 0:
            start_pos, start_vel = p0, [0.0]*len(p0)
        else:
            prev = plan[k-1]
            p = _point(prev, C.CHUNK_PERIOD_S)
            start_pos, start_vel = p.positions, p.velocities
        before = C.ChunkPoint(0.0, list(start_pos), list(start_vel))
        for pt in chunk.points:
            validate_cubic_segment(before, pt, bounds)
            before = pt
        if any(abs(v) > 1e-12 for v in chunk.points[-1].velocities):
            raise ValueError("controller requires terminal zero velocity")


def plan_dict(plan: list[C.Chunk]) -> list[dict]:
    return [dict(index=c.index, condition=c.condition, nominal_offset_s=c.nominal_offset_s,
                 pos_offset_applied=c.pos_offset_applied,
                 vel_offset_applied=c.vel_offset_applied,
                 points=[dict(time_from_start_s=p.time_from_start_s,
                              positions=p.positions, velocities=p.velocities)
                         for p in c.points]) for c in plan]
