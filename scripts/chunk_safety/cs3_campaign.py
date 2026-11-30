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
    3. EVERY trajectory that would be published is checked for DYNAMIC
       feasibility against the inherited 0.5 rad/s reference-velocity abort
       threshold, using the controller's own cubic-Hermite interpolation from
       the ACTUAL adoption state (`cs3_dynamics`). A plan predicted to reach
       the threshold aborts the campaign BEFORE the simulator starts. This
       gate exists because the frozen campaign's Z4 passed every waypoint
       -level check and then aborted 6 ms after its first publication.
    4. Only then is Gazebo launched, and only ACCEPTED or validated-FALLBACK
       trajectories are ever published. The unsafe candidates Z1/Z2/Z3 and
       Z5's rejected replacement are never published in any form.
    5. Teardown, the 244-entry production regression, then the analyzer. The
       regression runs whenever teardown completed cleanly, including after
       an aborted live run, so an incomplete campaign still carries
       regression evidence and "not executed" is never confused with
       "failed".

CS3 AND CS3R
    No flag reproduces the frozen CS3 campaign exactly, including the Z4
    construction defect, so the original FAIL verdict stays reproducible from
    this tree. `--recovery` runs CS3R: the same experiment with Z4's initial
    transition corrected, gated on
    `docs/chunk_safety/CS3R_RECOVERY_CONTRACT.md` being frozen as well.
    Neither mode edits the original contract or the original evidence.

The measured-state clearance, penetration counts and tracking metrics are
derived afterwards by `cs3_analyze.py` from the raw CSVs the CS0.3 runner
writes. The only CS3R change inside `cs03_*` is `run_one`'s optional
prepositioning publication and endpoint-target override, both defaulting to
the frozen behaviour; nothing in `cs12_*` is modified.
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
import cs3_dynamics as D
import cs3_filter as F
import cs3_geometry as G

CONTRACT = C.REPO / "docs/chunk_safety/CS03_ZONES_CONTRACT.md"
RECOVERY_CONTRACT = C.REPO / "docs/chunk_safety/CS3R_RECOVERY_CONTRACT.md"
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


def frozen(path: Path = CONTRACT) -> bool:
    if not path.is_file():
        return False
    banner = "\n".join(path.read_text().splitlines()[:6])
    return "**Status: FROZEN" in banner and "NOT FROZEN" not in banner


def transition_candidate(case: str, transition, p0) -> F.Candidate:
    """The prepositioning transition as a filterable candidate.

    It is adopted from rest at P0, which is where the unchanged runner's
    measured homing settle leaves the robot, so that is the single start
    state the filter and the dynamic check both evaluate it from.
    """
    return F.candidate_from_chunk(f"{case}_transition", transition,
                                  F.StartState.at_rest(p0),
                                  "CS3R prepositioning transition")


def offline_gate(model: G.RobotModel, p0, recovery: bool = False) -> dict:
    """Filter every case offline and enforce its predeclared expectation.

    In recovery mode a case's prepositioning transition is filtered as a
    candidate in its own right, on the same terms as every published chunk:
    if the transition is not ACCEPTED, the case is not satisfied and nothing
    is launched. An added motion that were exempt from the geometric filter
    would be a hole in the experiment, not a correction to it.
    """
    report: dict = dict(zone=F.CS3_ZONE.as_dict(),
                        margin_required_m=F.CLEARANCE_MARGIN_M,
                        sample_dt_s=F.SAMPLE_DT_S,
                        adoption_jitter_s=F.ADOPTION_JITTER_S,
                        tracking_allowance_rad=F.TRACKING_ALLOWANCE_RAD,
                        robot_model=model.describe(), recovery=recovery,
                        cases={}, ok=True, failures=[])
    for case in K.CASES:
        built = K.build_case(case, p0, recovery=recovery)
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
                     decisions=[d.as_dict() for d in decisions],
                     pos_offset=built["pos_offset"],
                     start_posture=built["start_posture"],
                     target_final=built["target_final"],
                     transition_duration_s=built["transition_duration_s"],
                     transition_hold_s=built["transition_hold_s"])
        transition = built["transition"]
        if transition is not None:
            decision = F.evaluate(transition_candidate(case, transition, p0),
                                  F.CS3_ZONE, model, p0)
            entry["transition"] = decision.as_dict()
            entry["transition_envelope_check"] = C.assert_plan_within_envelope(
                [transition], p0)
            if not decision.accepted:
                satisfied = False
                entry["satisfied"] = False
                report["failures"].append(
                    f"{case}: prepositioning transition REJECTED "
                    f"{sorted(decision.reasons)}; execution prevented")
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
        latency = max([d.processing_latency_s for d in decisions]
                      + ([entry["transition"]["processing_latency_s"]]
                         if "transition" in entry else []), default=0.0)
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


def dynamic_gate(p0, offline: dict, recovery: bool = False) -> dict:
    """Pre-publication dynamic feasibility of every trajectory to be published.

    The frozen campaign's only dynamic pre-publication guard was
    `cs03_common.assert_plan_within_envelope`, which bounds WAYPOINT
    velocities. Z4 passed it with a maximum of 0.109 rad/s and then aborted
    on a controller-interpolated reference velocity above 0.5 rad/s. This
    gate closes exactly that gap and nothing else: it re-derives, for each
    trajectory that will actually be executed -- published, or in F1's case
    continued from what the controller already holds -- the interpolated
    reference velocity the controller will command, and refuses the campaign
    if any of them reaches the INHERITED 0.5 rad/s threshold. The threshold
    itself is unchanged and is not a parameter of this campaign.

    Checked per executed case, in publication order: the prepositioning
    transition, chunk 0 from the actual adoption posture, every replacement
    chunk across the adoption-jitter grid, and the validated fallback.
    """
    report: dict = dict(limit_rad_s=D.REFERENCE_VELOCITY_ABORT_RAD_S,
                        inherited_from="cs03_run_condition.run_one "
                                       "abort_velocity_rad_s, unchanged",
                        waypoint_level_guard="cs03_common."
                                             "assert_plan_within_envelope "
                                             "(commanded waypoint velocities, "
                                             "unchanged and still applied)",
                        recovery=recovery, cases={}, ok=True, failures=[])
    for case in K.EXECUTED_CASES:
        built = K.build_case(case, p0, recovery=recovery)
        entry = offline["cases"][case]
        accepted = set(entry["published_chunks"])
        published: list = []
        if built["transition"] is not None:
            published.append((f"{case}_transition",
                              transition_candidate(case, built["transition"], p0),
                              False))
        for candidate in built["candidates"]:
            # Only ACCEPTED chunks are published, and Z5's two candidates
            # share index 0, so acceptance is read per decision rather than
            # inferred from the index alone.
            decision = next(d for d in entry["decisions"]
                            if d["candidate"]["case"] == candidate.case
                            and d["candidate"]["index"] == candidate.index)
            if not decision["accepted"] or candidate.index not in accepted:
                continue
            published.append((f"{case}_chunk{candidate.index}", candidate, True))
        fallback = entry.get("fallback")
        if fallback and fallback.get("validated") and fallback.get("trajectory"):
            waypoints = [C.ChunkPoint(point["time_from_start_s"],
                                      list(point["positions"]),
                                      list(point["velocities"]))
                         for point in fallback["trajectory"]]
            published.append((
                f"{case}_fallback_{fallback['kind']}",
                F.Candidate(case=f"{case}_fallback", index=-1,
                            start=F.reference_state_at(
                                built["active"], entry["rejection_time_s"]),
                            waypoints=waypoints,
                            description=f"validated fallback {fallback['kind']}"),
                False))
        case_report = D.live_plan_report(case, published)
        report["cases"][case] = case_report
        if not case_report["feasible"]:
            report["ok"] = False
            report["failures"].append(
                f"{case}: predicted controller-interpolated reference velocity "
                f"{case_report['worst']['max_abs_vel_rad_s']:.6f} rad/s on "
                f"{case_report['worst']['max_abs_vel_joint']} reaches the "
                f"inherited {case_report['worst']['limit_rad_s']} rad/s abort "
                f"threshold ({', '.join(case_report['infeasible_labels'])})")
    worst = max((c["worst"]["max_abs_vel_rad_s"]
                 for c in report["cases"].values()), default=0.0)
    report["worst_max_abs_vel_rad_s"] = worst
    report["worst_utilisation"] = worst / D.REFERENCE_VELOCITY_ABORT_RAD_S
    return report


def published_plan(case: str, p0, offline: dict,
                   recovery: bool = False) -> list:
    """The chunks that are actually published: the accepted ones, in order.

    A case whose accepted set is not a prefix of its plan is refused rather
    than silently resequenced -- `cs03_run_condition.run_one` requires
    consecutive chunk indices from zero, and quietly renumbering a plan would
    change what was validated.
    """
    built = K.build_case(case, p0, recovery=recovery)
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
    parser.add_argument("--recovery", action="store_true",
                        help="run CS3R: the same experiment with Z4's initial "
                             "transition corrected per "
                             "docs/chunk_safety/CS3R_RECOVERY_CONTRACT.md")
    args = parser.parse_args()

    stage = "CS3R" if args.recovery else "CS3"
    if not args.offline_only:
        if not frozen():
            print("CS03_ZONES_CONTRACT.md is not manually frozen; no simulator "
                  "launched", file=sys.stderr)
            return 2
        if args.recovery and not frozen(RECOVERY_CONTRACT):
            print("CS3R_RECOVERY_CONTRACT.md is not manually frozen; no "
                  "simulator launched", file=sys.stderr)
            return 2

    model = G.load_model()
    p0 = C.load_p0()

    if args.offline_only:
        report = offline_gate(model, p0, args.recovery)
        dynamics = dynamic_gate(p0, report, args.recovery)
        if args.evidence:
            C.save_json(args.evidence / "cs3_offline_gate.json", report)
            C.save_json(args.evidence / "cs3_dynamic_gate.json", dynamics)
        for case, entry in report["cases"].items():
            print(f"{case}: expectation {entry['expectation']} "
                  f"satisfied={entry['satisfied']} "
                  f"published={entry['published_chunks']} "
                  f"max_latency={entry['max_processing_latency_s']:.3f}s"
                  + ("" if "transition" not in entry else
                     " transition="
                     + ("ACCEPT" if entry["transition"]["accepted"]
                        else "REJECT")
                     + " cert={:.6f}m".format(
                         entry["transition"]["clearance"]
                         ["certified_clearance_m"])))
        for case, entry in dynamics["cases"].items():
            print(f"{case}: predicted interpolated |ref vel| max "
                  f"{entry['worst']['max_abs_vel_rad_s']:.6f} rad/s "
                  f"({entry['worst']['utilisation'] * 100:.1f}% of the "
                  f"{entry['limit_rad_s']} rad/s abort threshold) "
                  f"feasible={entry['feasible']}")
        for failure in report["failures"] + dynamics["failures"]:
            print(f"FAILURE: {failure}", file=sys.stderr)
        return 0 if (report["ok"] and dynamics["ok"]) else 1

    tag = "cs3r_zones_campaign" if args.recovery else "cs3_zones_campaign"
    evidence = args.evidence or (C.REPO / "evidence" /
                                 f"{tag}_{time.strftime('%Y%m%d_%H%M%S')}")
    evidence.mkdir(parents=True, exist_ok=False)
    manifest = dict(stage=stage,
                    contract="docs/chunk_safety/CS03_ZONES_CONTRACT.md",
                    recovery_contract=("docs/chunk_safety/"
                                       "CS3R_RECOVERY_CONTRACT.md"
                                       if args.recovery else None),
                    recovery=args.recovery,
                    contract_status="FROZEN for live evaluation",
                    git_head=C.git_head(),
                    git_status_porcelain=C.git_status_porcelain(),
                    zone=F.CS3_ZONE.as_dict(), cases=list(K.CASES),
                    executed_cases=list(K.EXECUTED_CASES), reps=REPETITIONS,
                    declared_runs=[f"{case}_rep{rep}"
                                   for rep in range(1, REPETITIONS + 1)
                                   for case in K.EXECUTED_CASES],
                    order="round robin by repetition", evidence_dir=str(evidence),
                    started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    runs=[])
    session = B.Session(evidence)
    rc = 1
    # Bound before the try so the regression stage below can read it even if
    # teardown itself raises: an unknown teardown state must read as "not
    # clean", never as a NameError that loses the whole record.
    clean = False
    try:
        suites = ["cs3_selftest.py"]
        if args.recovery:
            # The CS3R suite reproduces the original Z4 failure and requires
            # the new gate to refuse it. If it does not pass, the correction
            # is not the correction the recovery contract froze.
            suites.append("cs3r_selftest.py")
        for suite in suites:
            tests = subprocess.run([sys.executable, str(HERE / suite)],
                                   cwd=HERE, capture_output=True, text=True,
                                   timeout=3600)
            (evidence / f"{suite.removesuffix('.py')}.log").write_text(
                tests.stdout + tests.stderr)
            if tests.returncode != 0:
                raise RuntimeError(f"{suite} did not pass; nothing launched")

        offline = offline_gate(model, p0, args.recovery)
        C.save_json(evidence / "cs3_offline_gate.json", offline)
        if not offline["ok"]:
            raise RuntimeError("offline gate failed, so experimental execution "
                               "is prevented: " + "; ".join(offline["failures"]))
        dynamics = dynamic_gate(p0, offline, args.recovery)
        C.save_json(evidence / "cs3_dynamic_gate.json", dynamics)
        if not dynamics["ok"]:
            raise RuntimeError("dynamic feasibility gate failed, so experimental "
                               "execution is prevented: "
                               + "; ".join(dynamics["failures"]))
        built = {case: K.build_case(case, p0, recovery=args.recovery)
                 for case in K.EXECUTED_CASES}
        plans = {case: published_plan(case, p0, offline, args.recovery)
                 for case in K.EXECUTED_CASES}
        for case, plan in plans.items():
            if not plan:
                raise RuntimeError(f"{case}: nothing validated to publish")
            C.save_json(evidence / f"cs3_published_plan_{case}.json",
                        C.assert_plan_within_envelope(plan, p0))
            transition = built[case]["transition"]
            if transition is not None:
                C.save_json(evidence / f"cs3_published_transition_{case}.json",
                            dict(envelope_check=C.assert_plan_within_envelope(
                                     [transition], p0),
                                 duration_s=K.TRANSITION_DURATION_S,
                                 hold_s=K.TRANSITION_HOLD_S,
                                 pos_offset_applied=list(
                                     transition.pos_offset_applied),
                                 points=[dict(time_from_start_s=pt.time_from_start_s,
                                              positions=list(pt.positions),
                                              velocities=list(pt.velocities))
                                         for pt in transition.points]))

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
                        require_initial_observability=True,
                        preposition=built[case]["transition"],
                        # Only a case that is actually prepositioned aims
                        # somewhere other than P0+DELTA; every other case
                        # keeps the frozen endpoint target untouched.
                        target_final_override=(
                            built[case]["target_final"]
                            if built[case]["transition"] is not None else None))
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

    # THE REGRESSION IS GATED ON CLEAN TEARDOWN, NOT ON A ZERO RETURN CODE.
    # The frozen campaign ran it only when everything else had already
    # succeeded, so when Z4_rep1 aborted no regression evidence was produced
    # at all and the analyzer reported the 244-entry gate as a failure on an
    # empty record. An aborted live run says nothing about the production
    # test suite, and the suite is the cheapest evidence in the campaign. It
    # is skipped only when teardown left the machine in a state where its
    # result could not be trusted, and that skip is recorded as
    # `executed = false`, never as a failure.
    regression = dict(executed=False, passed=False,
                      skipped_reason="teardown did not complete cleanly, so the "
                                     "production regression was not run and its "
                                     "result is unknown")
    if clean:
        try:
            tests = subprocess.run(["colcon", "test"], cwd=C.REPO.parent.parent,
                                   env=session.env, capture_output=True,
                                   text=True, timeout=1200)
            (evidence / "production_regression_test.log").write_text(
                tests.stdout + tests.stderr)
            result = subprocess.run(["colcon", "test-result", "--all", "--verbose"],
                                    cwd=C.REPO.parent.parent, env=session.env,
                                    capture_output=True, text=True, timeout=120)
            (evidence / "production_regression_result.log").write_text(
                result.stdout + result.stderr)
            match = re.search(r"Summary:\s*(\d+) tests,\s*(\d+) errors,\s*"
                              r"(\d+) failures,\s*(\d+) skipped", result.stdout)
            regression = dict(executed=True, skipped_reason=None,
                              test_returncode=tests.returncode,
                              result_returncode=result.returncode,
                              summary=match.groups() if match else None,
                              passed=bool(match and tests.returncode == 0
                                          and result.returncode == 0
                                          and match.groups() == ("244", "0", "0", "0")))
        except (OSError, subprocess.TimeoutExpired) as exc:
            regression = dict(executed=True, skipped_reason=None,
                              passed=False, error=repr(exc))
    C.save_json(evidence / "production_regression.json", regression)
    if not regression["passed"]:
        rc = rc or 1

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
