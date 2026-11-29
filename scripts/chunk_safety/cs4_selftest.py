#!/usr/bin/env python3
"""Offline CS4 ordering, feasibility, withholding, and draft-guard checks."""

from __future__ import annotations

import dataclasses
import json
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import cs03_common as C
import cs3_cases as K
import cs3_filter as F
import cs4_analyze as A
import cs4_campaign as Campaign
import cs4_integration as I


def main() -> int:
    with tempfile.TemporaryDirectory() as tmp:
        draft = Path(tmp) / "contract.md"
        draft.write_text("# CS4\n**Status: DRAFT — no live execution authorized.**\n"
                         "**Status: FROZEN for live evaluation.**\n")
        original_contract = Campaign.CONTRACT
        Campaign.CONTRACT = draft
        try:
            assert not Campaign.contract_frozen()
            draft.write_text("# CS4\n**Status: FROZEN for live evaluation.**\n")
            assert Campaign.contract_frozen()
        finally:
            Campaign.CONTRACT = original_contract

    # Inject a synthetic timing-gate failure and prove diagnostics are on disk
    # when the original exception reaches the caller.
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "forced_preparation_failure.json"
        with patch.object(F, "MAX_FILTER_S_PER_CANDIDATE", 0.0):
            try:
                I.prepare(diagnostics_path=path)
            except RuntimeError as exc:
                assert str(exc) == "I0: geometric preparation time exceeded"
            else:
                raise AssertionError("forced timing failure did not reach caller")
        saved = json.loads(path.read_text())
        assert saved["failure_reason"] == "I0: geometric preparation time exceeded"
        assert len(saved["candidates"]) == 5
        for row in saved["candidates"]:
            assert row["failure_reason"] == saved["failure_reason"]
            assert row["candidate_case"] == "I0"
            assert isinstance(row["candidate_index"], int)
            assert row["wall_processing_s"] > 0
            assert row["process_cpu_s"] > 0
            assert row["geometry_configuration_evaluations"] > 0
            assert "host_before" in row and "host_after" in row

    prepared = I.prepare()
    assert tuple(prepared) == I.CASES
    raw, smooth, unsafe = (prepared[c] for c in I.CASES)
    assert len(raw.plan) == len(smooth.plan) == 5
    assert len(unsafe.plan) == 1
    assert raw.plan[-1].points[-1].positions == smooth.plan[-1].points[-1].positions
    assert raw.plan[-1].points[-1].positions == [
        p + d for p, d in zip(C.load_p0(), C.DELTA)]
    assert raw.report["raw_waypoint_sha256"] == smooth.report["raw_waypoint_sha256"]
    assert raw.report["paired_predicted_reduction"] >= 0.50
    for selected in prepared.values():
        assert I.plan_hash(selected.plan) == selected.report["published_plan_sha256"]
        assert selected.report["accepted_min_certified_clearance_m"] > F.CLEARANCE_MARGIN_M
        assert selected.report["dynamics"]["feasible"]
        assert selected.report["dynamics"]["worst"]["max_abs_vel_rad_s"] < 0.5
        accepted_waypoints = [d["candidate"]["waypoints"]
                              for d in selected.report["decisions"] if d["accepted"]]
        published_waypoints = [
            [dict(time_from_start_s=p.time_from_start_s,
                  positions=p.positions, velocities=p.velocities)
             for p in chunk.points] for chunk in selected.plan]
        assert accepted_waypoints == published_waypoints
        assert len(selected.report["dynamics"]["trajectories"]) == (
            len(selected.plan) + (1 if selected.report["case"] == "I2" else 0))
    assert all(d["accepted"] for d in raw.report["decisions"])
    assert all(d["accepted"] for d in smooth.report["decisions"])
    assert unsafe.report["decisions"][0]["accepted"]
    assert not unsafe.report["decisions"][1]["accepted"]
    assert F.REASON_ZONE in unsafe.report["decisions"][1]["reasons"]
    assert unsafe.report["fallback"]["validated"]
    assert unsafe.report["fallback"]["kind"] == F.FALLBACK_ACTIVE_TAIL
    original_unsafe = K.reach_chunk(C.load_p0(), K.DELTA_GRIPPER_INTO_ZONE)
    final_unsafe = unsafe.report["decisions"][1]["candidate"]["waypoints"]
    max_position_change = max(
        abs(a-b) for raw_point, final_point in zip(original_unsafe.points, final_unsafe)
        for a, b in zip(raw_point.positions, final_point["positions"]))
    max_velocity_change = max(
        abs(a-b) for raw_point, final_point in zip(original_unsafe.points, final_unsafe)
        for a, b in zip(raw_point.velocities, final_point["velocities"]))
    assert max_position_change > 0 and max_velocity_change > 0
    assert final_unsafe[-1]["positions"] == original_unsafe.points[-1].positions
    assert unsafe.report["decisions"][1]["candidate"]["waypoints"] != [
        dict(time_from_start_s=p.time_from_start_s,
             positions=p.positions, velocities=p.velocities)
        for p in unsafe.plan[0].points]

    # The negative rejected candidate cannot lower the accepted comparison.
    example = dict(case="I2", decisions=[
        dict(accepted=True, clearance=dict(certified_clearance_m=0.09)),
        dict(accepted=False, clearance=dict(certified_clearance_m=-0.10))],
        fallback=dict(validated=True, kind=F.FALLBACK_ACTIVE_TAIL,
                      clearance=dict(certified_clearance_m=0.08)))
    assert A.accepted_clearance_bound(example) == 0.08

    # Commanded terminal zero is insufficient: physical position AND velocity
    # must independently satisfy their inherited tolerances.
    fallback = dict(trajectory=[dict(positions=[0.0] * 6,
                                     velocities=[0.0] * 6)])
    js = dict(t=[0.0, 1.0, 2.0], pos=[[0.0] * 6 for _ in range(3)],
              vel=[[0.0] * 6 for _ in range(3)])
    assert A.measured_fallback_rest(js, fallback, [0.0] * 6)["at_rest"]
    js["pos"][-1][0] = 0.02
    assert not A.measured_fallback_rest(js, fallback, [0.0] * 6)["at_rest"]
    js["pos"][-1][0] = 0.0
    js["vel"][-1][0] = 0.002
    assert not A.measured_fallback_rest(js, fallback, [0.0] * 6)["at_rest"]

    # A reversed filter verdict must fail closed before plans are exposed.
    original = F.evaluate
    def wrong_verdict(candidate, *args, **kwargs):
        decision = original(candidate, *args, **kwargs)
        if candidate.case == "I2_unsafe_smoothed":
            return dataclasses.replace(decision, accepted=True, reasons=[])
        return decision
    F.evaluate = wrong_verdict
    try:
        try:
            I.prepare()
        except RuntimeError as exc:
            assert "I2" in str(exc)
        else:
            raise AssertionError("unsafe acceptance did not prevent preparation")
    finally:
        F.evaluate = original
    print(f"I0/I1 raw waypoint hash: {raw.report['raw_waypoint_sha256']}")
    print(f"I2 smoothing changed candidate: max |Δposition|={max_position_change:.9f} rad, "
          f"max |Δvelocity|={max_velocity_change:.9f} rad/s")
    print("CS4 offline selftest PASS: guard, raw pairing, smoothing, geometry, "
          "dynamics, accepted-only clearance, measured F1 rest, fail-closed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
