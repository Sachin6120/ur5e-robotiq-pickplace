#!/usr/bin/env python3
"""CS4 integrated campaign. Draft guard prevents live execution until freeze."""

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
import cs4_integration as I

CONTRACT = C.REPO / "docs/chunk_safety/CS4_INTEGRATION_CONTRACT.md"
RECOVERY_CONTRACT = C.REPO / "docs/chunk_safety/CS4R_RECOVERY_CONTRACT.md"


def contract_frozen(path: Path | None = None) -> bool:
    """Read the actual status declaration, never a quoted future banner."""
    path = CONTRACT if path is None else path
    if not path.is_file():
        return False
    status = next((line for line in path.read_text().splitlines()
                   if line.startswith("**Status:")), None)
    return status == "**Status: FROZEN for live evaluation.**"


def regression(evidence: Path, env: dict, clean: bool) -> dict:
    if not clean:
        return dict(executed=False, passed=False,
                    reason="teardown not clean; regression result unknown")
    try:
        test = subprocess.run(["colcon", "test"], cwd=C.REPO.parent.parent,
                              env=env, capture_output=True, text=True,
                              timeout=1200)
        (evidence / "production_regression_test.log").write_text(
            test.stdout + test.stderr)
        result = subprocess.run(["colcon", "test-result", "--all", "--verbose"],
                                cwd=C.REPO.parent.parent, env=env,
                                capture_output=True, text=True, timeout=120)
        (evidence / "production_regression_result.log").write_text(
            result.stdout + result.stderr)
        match = re.search(r"Summary:\s*(\d+) tests,\s*(\d+) errors,\s*"
                          r"(\d+) failures,\s*(\d+) skipped", result.stdout)
        summary = match.groups() if match else None
        return dict(executed=True, passed=bool(
            test.returncode == result.returncode == 0 and
            summary == ("244", "0", "0", "0")),
            test_returncode=test.returncode,
            result_returncode=result.returncode, summary=summary)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return dict(executed=True, passed=False, error=repr(exc))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--offline-only", action="store_true")
    parser.add_argument("--recovery", action="store_true")
    parser.add_argument("--evidence", type=Path)
    args = parser.parse_args()
    if not args.offline_only and (not contract_frozen() or
                                  (args.recovery and not contract_frozen(RECOVERY_CONTRACT))):
        print("CS4 or CS4R contract is DRAFT; no simulator launched",
              file=sys.stderr)
        return 2

    evidence = None
    diagnostics = []
    if args.recovery and not args.offline_only:
        evidence = args.evidence or (C.REPO / "evidence" /
            f"cs4r_integrated_campaign_{time.strftime('%Y%m%d_%H%M%S')}")
        evidence.mkdir(parents=True, exist_ok=False)

    # Preparation is the publication gate. The runner receives only the
    # exact accepted plans returned here; the unsafe replacement is absent.
    try:
        prepared = I.prepare(diagnostics=diagnostics,
                             diagnostics_path=(evidence / "preparation_failure.json"
                                               if evidence is not None else None))
    except Exception as exc:
        if evidence is not None:
            C.save_json(evidence / "candidate_diagnostics.json", diagnostics)
        print(f"CS4 offline gate FAILED: {exc}", file=sys.stderr)
        return 1
    if evidence is not None:
        C.save_json(evidence / "candidate_diagnostics.json", diagnostics)
    if args.offline_only:
        for case in I.CASES:
            report = prepared[case].report
            print(f"{case}: accepted clearance "
                  f"{report['accepted_min_certified_clearance_m']:.9f} m, "
                  f"predicted max reference velocity "
                  f"{report['dynamics']['worst']['max_abs_vel_rad_s']:.9f} rad/s, "
                  f"published {len(prepared[case].plan)} chunks")
        print("paired predicted acceleration reduction "
              f"{prepared['I0'].report['paired_predicted_reduction']:.6%}")
        return 0

    if evidence is None:
        evidence = args.evidence or (C.REPO / "evidence" /
            f"cs4_integrated_campaign_{time.strftime('%Y%m%d_%H%M%S')}")
        evidence.mkdir(parents=True, exist_ok=False)
    manifest = dict(stage="CS4R" if args.recovery else "CS4",
                    contract=str((RECOVERY_CONTRACT if args.recovery else CONTRACT).relative_to(C.REPO)),
                    contract_status="FROZEN for live evaluation",
                    git_head=C.git_head(),
                    git_status_porcelain=C.git_status_porcelain(),
                    cases=list(I.CASES), repetitions=I.REPETITIONS,
                    declared_runs=[f"{case}_rep{rep}"
                                   for rep in range(1, I.REPETITIONS+1)
                                   for case in I.CASES],
                    order="round robin by repetition", runs=[],
                    started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    evidence_dir=str(evidence))
    C.save_json(evidence / "cs4_offline_gate.json",
                {case: prepared[case].report for case in I.CASES})
    session = B.Session(evidence)
    rc = 1
    clean = False
    try:
        for suite in ("cs4_selftest.py", "cs12r_selftest.py",
                      "cs3r_selftest.py"):
            host_before = I.DIAG.host_snapshot()
            cpu_start = time.process_time()
            wall_start = time.perf_counter()
            result = subprocess.run([sys.executable, str(HERE / suite)],
                                    cwd=HERE, capture_output=True, text=True,
                                    timeout=3600)
            suite_diagnostic = dict(suite=suite, wall_s=time.perf_counter()-wall_start,
                                    parent_process_cpu_s=time.process_time()-cpu_start,
                                    host_before=host_before,
                                    host_after=I.DIAG.host_snapshot(),
                                    returncode=result.returncode)
            if args.recovery:
                C.save_json(evidence / f"{suite.removesuffix('.py')}_host.json",
                            suite_diagnostic)
            (evidence / f"{suite.removesuffix('.py')}.log").write_text(
                result.stdout + result.stderr)
            if result.returncode:
                raise RuntimeError(f"{suite} failed; no simulator launched")
        strays = B.strays()
        C.save_json(evidence / "prelaunch_process_census.json", strays)
        if strays:
            raise RuntimeError("pre-existing sim/ROS processes; no launch")
        session.run(["bash", "-c",
                     f"source {C.REPO}/scripts/lib/gz_settle.sh; "
                     "ps() { command ps \"$@\" | awk '$2 !~ /gvfsd/'; }; "
                     "gz_assert_clean_slate"], "clean_slate", timeout=60)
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
            raise RuntimeError("CS0.3 live preflight failed")

        import rclpy
        import cs03_run_condition as R
        rclpy.init()
        node = R.RunnerNode()
        try:
            node.spin(1.5)
            for rep in range(1, I.REPETITIONS+1):
                for case in I.CASES:
                    out = evidence / "runs" / f"{case}_rep{rep}"
                    out.mkdir(parents=True, exist_ok=False)
                    selected = prepared[case]
                    if I.plan_hash(selected.plan) != selected.report["published_plan_sha256"]:
                        raise RuntimeError(f"{case}: plan changed after validation")
                    C.save_json(out / "cs4_decisions.json", selected.report)
                    target = selected.plan[-1].points[-1].positions
                    record = R.run_one(
                        node, case, rep, out, plan_override=selected.plan,
                        condition_description="CS4 integrated " + case,
                        abort_velocity_rad_s=0.5,
                        require_initial_observability=True,
                        target_final_override=target)
                    manifest["runs"].append(dict(
                        case=case, repetition=rep, dir=str(out),
                        aborted=record["aborted"],
                        invalid_reasons=record["invalid_reasons"],
                        chunks_published=record.get("chunks_published")))
                    C.save_json(evidence / "campaign_manifest.json", manifest)
                    if record["aborted"] or record["invalid_reasons"]:
                        raise RuntimeError(f"{case} rep{rep} invalid; campaign stopped")
                    node.spin(1.0)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        rc = 0
    except Exception as exc:
        manifest["error"] = repr(exc)
        print(f"CS4 CAMPAIGN ERROR: {exc!r}", file=sys.stderr, flush=True)
    finally:
        manifest["finished_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                   time.gmtime())
        C.save_json(evidence / "campaign_manifest.json", manifest)
        clean = session.cleanup()
    result = regression(evidence, session.env, clean)
    C.save_json(evidence / "production_regression.json", result)
    if not result["passed"]:
        rc = 1
    analysis = subprocess.run(
        [sys.executable, str(HERE / "cs4_analyze.py"), "--campaign", str(evidence)],
        capture_output=True, text=True)
    (evidence / "analysis_stdout.log").write_text(
        analysis.stdout + analysis.stderr)
    return 0 if rc == 0 and analysis.returncode == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
