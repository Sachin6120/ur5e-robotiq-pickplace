#!/usr/bin/env python3
"""CS1/CS2 live campaign entry point. Do not run before contract freeze."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

import cs03_campaign as B
import cs03_common as C
import cs12_smoothing as S


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--evidence", type=Path, default=None)
    ap.add_argument("--recovery", action="store_true",
                    help="CS12R full-campaign telemetry recovery; requires its manual freeze")
    args = ap.parse_args()
    contract_name = ("CS12R_RECOVERY_CONTRACT.md" if args.recovery
                     else "CS12_SMOOTHING_CONTRACT.md")
    contract_path = C.REPO / "docs/chunk_safety" / contract_name
    banner = "\n".join(contract_path.read_text().splitlines()[:5])
    if "**Status: FROZEN" not in banner or "NOT FROZEN" in banner:
        message = (f"{contract_name} is not manually frozen; no simulator launched"
                   if args.recovery else
                   "CS1/CS2 contract is not manually frozen; no simulator launched")
        print(message, file=sys.stderr)
        return 2
    evidence = args.evidence or (C.REPO / "evidence" /
        f"{'cs12r' if args.recovery else 'cs12'}_smoothing_campaign_"
        f"{time.strftime('%Y%m%d_%H%M%S')}")
    evidence.mkdir(parents=True, exist_ok=False)
    manifest = dict(stage="CS12R" if args.recovery else "CS1+CS2",
                    contract=f"docs/chunk_safety/{contract_name}",
                    contract_status=("FROZEN for live evaluation" if args.recovery
                                     else "requires manual freeze before live use"),
                    git_head=C.git_head(), git_status_porcelain=C.git_status_porcelain(),
                    conditions=list(S.CONDITIONS), reps=3,
                    order="round robin by repetition", evidence_dir=str(evidence),
                    started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    runs=[])
    if args.recovery:
        manifest["recovery_of"] = "evidence/cs12_smoothing_campaign_20261129_112442/"
    session = B.Session(evidence)
    rc = 1
    try:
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
        for ctrl in (C.ARM_CONTROLLER, C.GRIPPER_CONTROLLER):
            B.wait_controller(session, ctrl)
        pf_dir = evidence / "preflight"
        pf = subprocess.run([sys.executable, str(Path(__file__).resolve().parent /
                                              "cs03_preflight.py"),
                             "--evidence", str(pf_dir), "--no-build"],
                            env=session.env, capture_output=True, text=True, timeout=600)
        (evidence / "preflight_stdout.log").write_text(pf.stdout + pf.stderr)
        if pf.returncode:
            raise RuntimeError("CS0.3 preflight did not PASS")

        import rclpy
        import cs03_run_condition as R

        rclpy.init()
        node = R.RunnerNode()
        try:
            node.spin(1.5)
            p0 = C.load_p0()
            for rep in range(1, 4):
                for cond in S.CONDITIONS:
                    out = evidence / "runs" / f"{cond}_rep{rep}"
                    out.mkdir(parents=True, exist_ok=False)
                    t_build = time.perf_counter()
                    plan, raw, detail = S.build_plan(cond, p0)
                    prepare_s = time.perf_counter() - t_build
                    C.save_json(out / "raw_policy_commands.json", S.plan_dict(raw))
                    C.save_json(out / "planned_commands.json", S.plan_dict(plan))
                    C.save_json(out / "splice_metadata.json", dict(
                        condition=cond, repetition=rep, prepare_wall_s=prepare_s,
                        per_chunk=detail, interpolation_sent="positions and velocities; "
                        "controller uses cubic Hermite, not the polynomial itself"))
                    rec = R.run_one(node, cond, rep, out, plan_override=plan,
                                    condition_description=S.DESCRIPTIONS[cond],
                                    abort_velocity_rad_s=0.5,
                                    require_initial_observability=args.recovery)
                    manifest["runs"].append(dict(condition=cond, repetition=rep,
                        dir=str(out), aborted=rec["aborted"],
                        invalid_reasons=rec["invalid_reasons"]))
                    C.save_json(evidence / "campaign_manifest.json", manifest)
                    if rec["aborted"]:
                        raise RuntimeError(f"{cond} rep{rep} aborted; campaign stopped")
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
                                   env=session.env, capture_output=True, text=True,
                                   timeout=1200)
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
                              passed=bool(match and tests.returncode == 0 and
                                          result.returncode == 0 and
                                          match.groups() == ("244", "0", "0", "0")))
        except (OSError, subprocess.TimeoutExpired) as exc:
            regression = dict(passed=False, error=repr(exc))
        C.save_json(evidence / "production_regression.json", regression)
        if not regression["passed"]:
            rc = 1

    # Preserve partial evidence and analyse it even after a failed run.
    analysis = subprocess.run([sys.executable, str(Path(__file__).resolve().parent /
                                             "cs12_analyze.py"), "--campaign", str(evidence)],
                              capture_output=True, text=True, timeout=600)
    (evidence / "analysis_stdout.log").write_text(analysis.stdout + analysis.stderr)
    print(analysis.stdout, flush=True)
    if analysis.stderr:
        print(analysis.stderr, file=sys.stderr, flush=True)
    return rc or analysis.returncode


if __name__ == "__main__":
    sys.exit(main())
