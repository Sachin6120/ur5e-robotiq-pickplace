#!/usr/bin/env python3
"""CS3 live campaign entry point. Refuses to run before the manual freeze.

NAMING. **CS3** (virtual keep-out zones), not the historical **CS0.3**
(`cs03_*`), whose simulator bringup, preflight and runner this reuses
unchanged.

ORDER OF OPERATIONS, and why
    1. `cs3_selftest.py` must pass. A failing offline suite means the filter
       is not the filter the contract froze, so nothing is launched.
    2. EVERY case is filtered OFFLINE and checked against its predeclared
       expectation, and Z5's fallback must come back validated. If any
       expectation fails, or no validated fallback exists, the campaign
       aborts BEFORE the simulator starts and reports the limitation. This is
       the "prevent experimental execution" rule, enforced in code.
    3. Only then is Gazebo launched, and only ACCEPTED or validated-FALLBACK
       trajectories are ever published. The unsafe candidates Z1/Z2/Z3 and
       Z5's rejected replacement are never published in any form.
    4. Teardown, the 244-entry production regression, then the analyzer.

Nothing in `cs03_*` or `cs12_*` is modified. The measured-state clearance,
penetration counts and tracking metrics are derived afterwards by
`cs3_analyze.py` from the raw CSVs the unchanged CS0.3 runner already writes.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import cs03_campaign as B
import cs03_common as C
import cs3_cases as K
import cs3_filter as F
import cs3_geometry as G

CONTRACT = C.REPO / "docs/chunk_safety/CS03_ZONES_CONTRACT.md"
REPETITIONS = 3

#: What each case must do. Checked offline before anything is launched; a
#: mismatch aborts the campaign instead of being reported as a result.
EXPECTED = {
    "Z0": "all_accepted",
    "Z1": "all_rejected",
    "Z2": "all_rejected",
    "Z3": "all_rejected",
    "Z4": "all_accepted",
    "Z5": "first_accepted_rest_rejected",
}


def frozen() -> bool:
    banner = "\n".join(CONTRACT.read_text().splitlines()[:6])
    return "**Status: FROZEN" in banner and "NOT FROZEN" not in banner


def offline_gate(model: G.RobotModel, p0) -> dict:
    """Filter every case offline and enforce its predeclared expectation."""
    report: dict = dict(zone=F.CS3_ZONE.as_dict(),
                        margin_required_m=F.CLEARANCE_MARGIN_M,
                        sample_dt_s=F.SAMPLE_DT_S,
                        adoption_jitter_s=F.ADOPTION_JITTER_S,
                        tracking_allowance_rad=F.TRACKING_ALLOWANCE_RAD,
                        robot_model=model.describe(), cases={}, ok=True,
                        failures=[])
    for case in K.CASES:
        built = K.build_case(case, p0)
        decisions = [F.evaluate(candidate, F.CS3_ZONE, model, p0)
                     for candidate in built["candidates"]]
        accepted = [d.accepted for d in decisions]
        rule = EXPECTED[case]
        if rule == "all_accepted":
            satisfied = all(accepted)
        elif rule == "all_rejected":
            satisfied = not any(accepted)
        else:
            satisfied = bool(accepted) and accepted[0] and not any(accepted[1:])
        entry = dict(description=built["description"], expectation=rule,
                     satisfied=satisfied, executed=built["executed"],
                     published_chunks=[d.candidate["index"]
                                       for d in decisions if d.accepted],
                     decisions=[d.as_dict() for d in decisions])
        if built["active"] is not None:
            fallback = F.select_fallback(case, built["active"],
                                         built["rejection_time_s"],
                                         F.CS3_ZONE, model, p0)
            entry["fallback"] = fallback.as_dict()
            entry["rejection_time_s"] = built["rejection_time_s"]
            if not fallback.validated:
                satisfied = False
                entry["satisfied"] = False
                report["failures"].append(
                    f"{case}: no validated fallback; execution prevented")
        latency = max((d.processing_latency_s for d in decisions), default=0.0)
        entry["max_processing_latency_s"] = latency
        if latency > F.MAX_FILTER_S_PER_CANDIDATE:
            satisfied = False
            entry["satisfied"] = False
            report["failures"].append(
                f"{case}: filter latency {latency:.3f} s exceeds the declared "
                f"{F.MAX_FILTER_S_PER_CANDIDATE} s bound")
        if not satisfied:
            report["ok"] = False
            report["failures"].append(f"{case}: expectation {rule!r} not met "
                                      f"(accepted={accepted})")
        report["cases"][case] = entry
    return report


def published_plan(case: str, p0, offline: dict) -> list:
    """The chunks that are actually published: the accepted ones, in order.

    A case whose accepted set is not a prefix of its plan is refused rather
    than silently resequenced -- `cs03_run_condition.run_one` requires
    consecutive chunk indices from zero, and quietly renumbering a plan would
    change what was validated.
    """
    built = K.build_case(case, p0)
    keep = [index for index in offline["cases"][case]["published_chunks"]
            if index >= 0]
    if keep != list(range(len(keep))):
        raise RuntimeError(f"{case}: accepted chunks {keep} are not a prefix of "
                           f"the plan; refusing to resequence a validated plan")
    return [chunk for chunk in built["plan"] if chunk.index in keep]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--evidence", type=Path, default=None)
    parser.add_argument("--offline-only", action="store_true",
                        help="run the offline gate and exit; launches nothing")
    args = parser.parse_args()

    if not args.offline_only and not frozen():
        print("CS03_ZONES_CONTRACT.md is not manually frozen; no simulator "
              "launched", file=sys.stderr)
        return 2

    model = G.load_model()
    p0 = C.load_p0()

    if args.offline_only:
        report = offline_gate(model, p0)
        if args.evidence:
            C.save_json(args.evidence / "cs3_offline_gate.json", report)
        for case, entry in report["cases"].items():
            print(f"{case}: expectation {entry['expectation']} "
                  f"satisfied={entry['satisfied']} "
                  f"published={entry['published_chunks']} "
                  f"max_latency={entry['max_processing_latency_s']:.3f}s")
        for failure in report["failures"]:
            print(f"FAILURE: {failure}", file=sys.stderr)
        return 0 if report["ok"] else 1

    evidence = args.evidence or (C.REPO / "evidence" /
                                 f"cs3_zones_campaign_{time.strftime('%Y%m%d_%H%M%S')}")
    evidence.mkdir(parents=True, exist_ok=False)
    manifest = dict(stage="CS3", contract="docs/chunk_safety/CS03_ZONES_CONTRACT.md",
                    contract_status="FROZEN for live evaluation",
                    git_head=C.git_head(),
                    git_status_porcelain=C.git_status_porcelain(),
                    zone=F.CS3_ZONE.as_dict(), cases=list(K.CASES),
                    executed_cases=list(K.EXECUTED_CASES), reps=REPETITIONS,
                    order="round robin by repetition", evidence_dir=str(evidence),
                    started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    runs=[])
    session = B.Session(evidence)
    rc = 1
    try:
        tests = subprocess.run([sys.executable, str(HERE / "cs3_selftest.py")],
                               cwd=HERE, capture_output=True, text=True,
                               timeout=3600)
        (evidence / "cs3_selftest.log").write_text(tests.stdout + tests.stderr)
        if tests.returncode != 0:
            raise RuntimeError("cs3_selftest.py did not pass; nothing launched")

        offline = offline_gate(model, p0)
        C.save_json(evidence / "cs3_offline_gate.json", offline)
        if not offline["ok"]:
            raise RuntimeError("offline gate failed, so experimental execution "
                               "is prevented: " + "; ".join(offline["failures"]))
        plans = {case: published_plan(case, p0, offline)
                 for case in K.EXECUTED_CASES}
        for case, plan in plans.items():
            if not plan:
                raise RuntimeError(f"{case}: nothing validated to publish")
            C.save_json(evidence / f"cs3_published_plan_{case}.json",
                        C.assert_plan_within_envelope(plan, p0))

        pre = B.strays()
        C.save_json(evidence / "prelaunch_process_census.json", pre)
        if pre:
            raise RuntimeError("pre-existing sim/ROS processes; no launch attempted")
        session.run(["bash", "-c",
                     f"source {C.REPO}/scripts/lib/gz_settle.sh; "
                     "ps() { command ps \"$@\" | awk '$2 !~ /gvfsd/'; }; "
                     "gz_assert_clean_slate"],
                    "clean_slate", timeout=60)
        session.launch("sim", ["ros2", "launch", "ur5e_robotiq_description",
                               "ur5e_robotiq_sim_control.launch.py",
                               "gripper_model:=parallel_jaw", "enable_camera:=false",
                               "gazebo_gui:=false"])
        for controller in (C.ARM_CONTROLLER, C.GRIPPER_CONTROLLER):
            B.wait_controller(session, controller)
        preflight = subprocess.run(
            [sys.executable, str(HERE / "cs03_preflight.py"),
             "--evidence", str(evidence / "preflight"), "--no-build"],
            env=session.env, capture_output=True, text=True, timeout=600)
        (evidence / "preflight_stdout.log").write_text(
            preflight.stdout + preflight.stderr)
        if preflight.returncode:
            raise RuntimeError("CS0.3 preflight did not PASS")

        import rclpy
        import cs03_run_condition as R

        rclpy.init()
        node = R.RunnerNode()
        try:
            node.spin(1.5)
            for rep in range(1, REPETITIONS + 1):
                for case in K.EXECUTED_CASES:
                    out = evidence / "runs" / f"{case}_rep{rep}"
                    out.mkdir(parents=True, exist_ok=False)
                    plan = plans[case]
                    C.save_json(out / "cs3_filter_decisions.json",
                                offline["cases"][case])
                    record = R.run_one(
                        node, case, rep, out, plan_override=plan,
                        condition_description=K.DESCRIPTIONS[case],
                        abort_velocity_rad_s=0.5,
                        require_initial_observability=True)
                    manifest["runs"].append(dict(
                        case=case, repetition=rep, dir=str(out),
                        aborted=record["aborted"],
                        invalid_reasons=record["invalid_reasons"],
                        chunks_published=record.get("chunks_published")))
                    C.save_json(evidence / "campaign_manifest.json", manifest)
                    if record["aborted"]:
                        raise RuntimeError(f"{case} rep{rep} aborted; campaign "
                                           f"stopped")
                    node.spin(1.0)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        rc = 0
    except Exception as exc:
        manifest["error"] = repr(exc)
        print(f"CAMPAIGN ERROR: {exc!r}", file=sys.stderr, flush=True)
    finally:
        manifest["finished_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        C.save_json(evidence / "campaign_manifest.json", manifest)
        clean = session.cleanup()
        print(f"teardown clean={clean}", flush=True)
        if not clean:
            rc = 1

    if rc == 0:
        workspace = C.REPO.parent.parent
        try:
            tests = subprocess.run(["colcon", "test"], cwd=workspace,
                                   env=session.env, capture_output=True,
                                   text=True, timeout=1200)
            (evidence / "production_regression_test.log").write_text(
                tests.stdout + tests.stderr)
            result = subprocess.run(["colcon", "test-result", "--all", "--verbose"],
                                    cwd=workspace, env=session.env,
                                    capture_output=True, text=True, timeout=120)
            (evidence / "production_regression_result.log").write_text(
                result.stdout + result.stderr)
            match = re.search(r"Summary:\s*(\d+) tests,\s*(\d+) errors,\s*"
                              r"(\d+) failures,\s*(\d+) skipped", result.stdout)
            regression = dict(test_returncode=tests.returncode,
                              result_returncode=result.returncode,
                              summary=match.groups() if match else None,
                              passed=bool(match and tests.returncode == 0
                                          and result.returncode == 0
                                          and match.groups() == ("244", "0", "0", "0")))
        except (OSError, subprocess.TimeoutExpired) as exc:
            regression = dict(passed=False, error=repr(exc))
        C.save_json(evidence / "production_regression.json", regression)
        if not regression["passed"]:
            rc = 1

    analysis = subprocess.run([sys.executable, str(HERE / "cs3_analyze.py"),
                               "--campaign", str(evidence)],
                              capture_output=True, text=True, timeout=3600)
    (evidence / "analysis_stdout.log").write_text(analysis.stdout + analysis.stderr)
    print(analysis.stdout, flush=True)
    if analysis.stderr:
        print(analysis.stderr, file=sys.stderr, flush=True)
    return rc or analysis.returncode


if __name__ == "__main__":
    sys.exit(main())
