#!/usr/bin/env python3
"""CS0.4 PRIMARY campaign: launch the sim, run S0-S3, analyse.

The second of the three runtime wrappers CS04_STREAMING_CONTRACT.md section 10
names. It orchestrates 4 conditions x 3 valid repetitions = 12 runs and does
almost nothing itself, because the pieces it needs already exist and are
reviewed:

    clean-slate assert, launch, controller wait, preflight
        cs04_campaign.bring_up()  -- REUSED UNCHANGED, which also means
        cs04_preflight.py is the preflight for the primary matrix exactly as
        contract section 3 requires ("reused unchanged").
    teardown by process group, orphan census
        cs04_campaign.Session.cleanup() / strays()  -- REUSED UNCHANGED.
    one run
        cs04_stream_run_condition.run_one()
    analysis
        cs04_stream_analyze.py

PROCESS HYGIENE IS INHERITED, NOT REINVENTED
    This repository has directly reproduced failures from assumed-but-false
    preconditions, and `pkill -9 -f <launch>.launch.py` is known-insufficient
    here: SIGKILL cannot be caught, so a -9'd `ros2 launch` parent skips its
    child-shutdown handoff and leaves orphans. Session.cleanup() tears down by
    process group and censuses afterwards, every time, not only when something
    looks stuck. Reusing it rather than writing a second teardown is the whole
    point -- two teardowns would drift apart.

REPETITION ORDER IS ROUND ROBIN BY REPETITION
    rep 1: S0, S1, S2, S3; rep 2: S0, S1, S2, S3; ... so any time-dependent
    drift in a long-running simulator spreads evenly across the four
    conditions instead of loading onto whichever ran last. The contract does
    not fix the ordering; this choice is recorded in the manifest and belongs
    in the delivered report.

RUNTIME BUDGET, AND WHY IT MATTERS
    S0/S1/S2 are 10.0 s of motion plus 1.5 s trailing; S3 stops mid-motion at
    5.0 s and then settles. With homing and the settle window that is roughly
    17 s per run, so 12 runs is about 3.5 minutes of motion -- comfortably
    inside the ~30-40 min window after which this simulator is KNOWN to
    degrade (docs/HANDOFF_M3.md: gripper actions that completed in <1 s fresh
    took 60-90 s or hung after heavy testing, with a clean process census).
    Per-run settle time is recorded either way, so degradation is visible
    rather than silent, and --split-reps gives each repetition its own fresh
    launch if the budget is ever exceeded.

AN INVALID RUN IS RECORDED AND REPLACED AT MOST ONCE PER CONDITION, never
silently retried or discarded: the failed attempt stays in the evidence. That
is this repository's rule (gripper_close_and_hold in scripts/lib/gz_settle.sh:
record the stall, do not auto-retry, let the caller decide).

Usage:
    python3 scripts/chunk_safety/cs04_stream_campaign.py
    python3 scripts/chunk_safety/cs04_stream_campaign.py --conditions S0,S3
    python3 scripts/chunk_safety/cs04_stream_campaign.py --split-reps
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs04_campaign as K            # read-only reuse: Session, bring_up, strays
import cs04_common as C
import cs04_stream_adapter as A

HERE = Path(__file__).resolve().parent


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=A.VALID_REPS_REQUIRED)
    ap.add_argument("--conditions", default=",".join(A.CONDITIONS))
    ap.add_argument("--evidence", default=None)
    ap.add_argument("--skip-preflight", action="store_true")
    ap.add_argument("--keep-sim", action="store_true")
    ap.add_argument("--split-reps", action="store_true",
                    help="run each repetition in its own fresh simulator "
                         "launch (the documented fallback if the "
                         "single-launch budget is exceeded)")
    args = ap.parse_args()

    conditions = [c.strip() for c in args.conditions.split(",") if c.strip()]
    for c in conditions:
        if c not in A.CONDITIONS:
            print(f"unknown PRIMARY condition {c!r}; expected a subset of "
                  f"{A.CONDITIONS}. B0-B7 are the SUPPLEMENTARY campaign's "
                  f"labels (cs04_campaign.py) and are not valid here.",
                  file=sys.stderr)
            return 2

    evidence = (Path(args.evidence) if args.evidence
                else C.evidence_root("stream_campaign"))
    evidence.mkdir(parents=True, exist_ok=False)
    print(f"CS0.4 PRIMARY streaming campaign evidence: {evidence}", flush=True)

    # Seams are a CONSEQUENCE of the publication rate over the motion, so the
    # plan states them rather than carrying a hand-maintained count.
    def planned_msgs(name: str) -> int:
        cfg = A.condition(name)
        if not cfg.streamed:
            return 1
        if name == "S3":
            return int(round(A.S3_UPSTREAM_STOPS_AT_S / cfg.t_pub_s)) + 1 + 1
        return int(round(C.MOTION_T_S / cfg.t_pub_s)) + 1

    manifest = dict(
        milestone="CS0.4-primary",
        stage="CS0.4 primary -- Streaming Execution Qualification",
        contract="docs/chunk_safety/CS04_STREAMING_CONTRACT.md",
        started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        git_head=C.git_head(),
        git_status_porcelain=C.git_status_porcelain(),
        conditions=conditions,
        audit_label_map={c: A.AUDIT_LABEL.get(c) for c in conditions},
        reps_requested=args.reps,
        repetition_order=("round robin by repetition, each repetition in its "
                          "own fresh launch" if args.split_reps
                          else "round robin by repetition, single launch"),
        split_reps=args.split_reps,
        planned_runs=len(conditions) * args.reps,
        planned_messages_per_run={c: planned_msgs(c) for c in conditions},
        condition_contracts={c: A.contract_snapshot(A.condition(c))
                             for c in conditions},
        preflight_skipped=args.skip_preflight,
        preflight_passed=None,
        teardown_clean=None,
        evidence_dir=str(evidence),
        supplementary_campaign_untouched=(
            "cs04_campaign.py, cs04_run_condition.py, cs04_common.py, "
            "cs04_analyze.py and the B0-B7 matrix are imported read-only and "
            "are not modified by this campaign"),
    )
    print(f"  planned: {manifest['planned_runs']} runs; messages/run "
          f"{manifest['planned_messages_per_run']}", flush=True)

    attempts = {c: 0 for c in conditions}
    valid = {c: 0 for c in conditions}
    records: list[dict] = []
    rc = 1

    import rclpy
    import cs04_stream_run_condition as SR

    def one(node, cond: str, rep: int) -> None:
        attempts[cond] += 1
        out_dir = evidence / "runs" / f"{cond}_rep{rep}"
        rec = SR.run_one(node, cond, rep, out_dir)
        records.append(dict(
            condition=cond, repetition=rep, dir=str(out_dir),
            invalid_reasons=rec["invalid_reasons"], aborted=rec["aborted"],
            tripped=rec.get("tripped"), trip_state=rec.get("trip_state"),
            messages_published=rec.get("messages_published"),
            home_settle_elapsed_s=(rec.get("home_settle") or {}).get("elapsed_s"),
        ))
        if not rec["invalid_reasons"]:
            valid[cond] += 1

    def do_runs(session: K.Session, reps: list[int]) -> None:
        rclpy.init()
        node = SR.StreamRunnerNode()
        try:
            node.spin(1.5)
            for rep in reps:
                for cond in conditions:
                    one(node, cond, rep)
                    node.spin(1.0)
            # At most one recorded replacement attempt per short condition.
            for cond in conditions:
                while (valid[cond] < A.VALID_REPS_REQUIRED
                       and attempts[cond] < A.MAX_ATTEMPTS_PER_CONDITION):
                    rep = attempts[cond] + 1
                    print(f"  {cond}: only {valid[cond]} valid run(s); "
                          f"recorded replacement attempt rep{rep}", flush=True)
                    one(node, cond, rep)
                    node.spin(1.0)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    sessions: list[K.Session] = []
    try:
        if args.split_reps:
            for rep in range(1, args.reps + 1):
                s = K.Session(evidence, tag=f"_rep{rep}")
                sessions.append(s)
                print(f"  --- fresh launch for repetition {rep} ---", flush=True)
                K.bring_up(s, evidence, args.skip_preflight)
                manifest["preflight_passed"] = not args.skip_preflight
                do_runs(s, [rep])
                if not args.keep_sim:
                    clean = s.cleanup()
                    manifest["teardown_clean"] = bool(
                        clean if manifest["teardown_clean"] is None
                        else manifest["teardown_clean"] and clean)
                    print(f"  teardown{s.tag} clean={clean}", flush=True)
        else:
            s = K.Session(evidence)
            sessions.append(s)
            K.bring_up(s, evidence, args.skip_preflight)
            manifest["preflight_passed"] = not args.skip_preflight
            do_runs(s, list(range(1, args.reps + 1)))
        manifest.update(attempts=attempts, valid_runs=valid, runs=records,
                        finished_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                   time.gmtime()))
        C.save_json(evidence / "cs04_stream_campaign_manifest.json", manifest)
        rc = 0
    except Exception as exc:
        manifest["error"] = repr(exc)
        manifest.update(attempts=attempts, valid_runs=valid, runs=records)
        C.save_json(evidence / "cs04_stream_campaign_manifest.json", manifest)
        print(f"CAMPAIGN ERROR: {exc!r}", file=sys.stderr, flush=True)
    finally:
        if not args.keep_sim:
            for s in sessions:
                if s.procs:
                    clean = s.cleanup()
                    if manifest.get("teardown_clean") is None:
                        manifest["teardown_clean"] = bool(clean)
                    else:
                        manifest["teardown_clean"] = bool(
                            manifest["teardown_clean"] and clean)
                    print(f"  teardown{s.tag} clean={clean}", flush=True)
        # Rewrite the manifest so the teardown census is in it even when the
        # campaign ended early.
        C.save_json(evidence / "cs04_stream_campaign_manifest.json", manifest)

    # Analysis is offline and runs even if the campaign ended early, so a
    # partial campaign still produces inspectable evidence.
    an = subprocess.run(
        [sys.executable, str(HERE / "cs04_stream_analyze.py"),
         "--campaign", str(evidence)],
        capture_output=True, text=True, timeout=3600)
    (evidence / "analysis_stdout.log").write_text(an.stdout + an.stderr)
    print(an.stdout)
    if an.returncode != 0:
        print(an.stderr, file=sys.stderr)
    return rc or an.returncode


if __name__ == "__main__":
    sys.exit(main())
