#!/usr/bin/env python3
"""CS0.4 campaign: launch the sim, run all nine conditions, analyse.

Process hygiene follows this repository's established rules
(scripts/lib/gz_settle.sh, scripts/test_stage3c_c3.py, cs03_campaign.py):
assert a clean slate instead of assuming one, tear down by process group, and
census for orphans afterwards. Plain `pkill -9 -f <launch>.launch.py` is
known-insufficient here, and SIGKILL cannot be caught, so a -9'd launch
parent skips its child-shutdown handoff -- orphans are checked every time,
not only when something looks stuck.

Repetition order is ROUND ROBIN by repetition (rep 1: B0..B7, rep 2: B0..B7,
...), so any time-dependent drift in a long-running simulator spreads evenly
across the nine conditions rather than loading onto whichever ran last. The
contract does not fix the ordering; this choice is recorded here and belongs
in the delivered report.

SPLITTING ACROSS FRESH LAUNCHES (contract 7.3). 27 runs is ~8 minutes of run
time, inside the ~30-40 min window after which this simulator is known to
degrade (docs/HANDOFF_M3.md). --split-reps runs each repetition in its OWN
fresh simulator launch, which is the documented fallback if the single-launch
budget is ever exceeded. Per-run settle time is recorded either way as a
health signal, so degradation is visible rather than silent.

An invalid run is recorded with its reason and replaced at most once per
condition (contract 7.3). It is never silently retried or discarded.

Usage:
    python3 scripts/chunk_safety/cs04_campaign.py
    python3 scripts/chunk_safety/cs04_campaign.py --reps 3 --conditions B1,B2,B3
    python3 scripts/chunk_safety/cs04_campaign.py --split-reps
"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs04_common as C

HERE = Path(__file__).resolve().parent

STRAY_NAMES = ("gz sim", "gz-sim", "ruby /usr/bin/gz", "move_group", "m3_grasp",
               "dynamic_obstacle_scene_node", "parameter_bridge",
               "robot_state_publisher", "controller_manager/spawner",
               "static_scene_tf", "object_detector", "object_position_world")

# Our own harness processes must never be mistaken for strays.
OWN_MARKERS = ("cs03_", "cs04_")


def process_table() -> dict:
    rows = {}
    for path in Path("/proc").iterdir():
        if not path.name.isdigit():
            continue
        try:
            stat = (path / "stat").read_text().rsplit(")", 1)[1].split()
            argv = (path / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                errors="replace")
            rows[int(path.name)] = dict(state=stat[0], ppid=int(stat[1]),
                                        pgid=int(stat[2]), start=stat[19],
                                        argv=argv)
        except (FileNotFoundError, ProcessLookupError, PermissionError, IndexError):
            continue
    return rows


def strays() -> dict:
    table = process_table()
    excluded = {os.getpid()}
    parent = os.getppid()
    while parent in table and parent not in excluded:
        excluded.add(parent)
        parent = table[parent]["ppid"]
    return {pid: row for pid, row in table.items()
            if pid not in excluded and row["state"] != "Z"
            and any(n in row["argv"] for n in STRAY_NAMES)
            and not any(m in row["argv"] for m in OWN_MARKERS)}


class Session:
    def __init__(self, evidence: Path, tag: str = ""):
        self.evidence = evidence
        self.tag = tag
        self.procs: list[subprocess.Popen] = []
        self.files = []
        self.env = C.ros_env()

    def _name(self, name: str) -> str:
        return f"{name}{self.tag}"

    def run(self, args, name, timeout=120):
        r = subprocess.run(args, env=self.env, capture_output=True, text=True,
                           timeout=timeout)
        (self.evidence / (self._name(name) + ".log")).write_text(r.stdout + r.stderr)
        if r.returncode:
            raise RuntimeError(f"{name}: return code {r.returncode}; "
                               f"see {self._name(name)}.log")
        return r.stdout + r.stderr

    def launch(self, name, args):
        fh = (self.evidence / (self._name(name) + ".log")).open("w")
        self.files.append(fh)
        p = subprocess.Popen(args, env=self.env, stdout=fh,
                             stderr=subprocess.STDOUT, start_new_session=True,
                             cwd=str(C.REPO))
        self.procs.append(p)
        return p

    def cleanup(self) -> bool:
        table = process_table()
        groups = {p.pid for p in self.procs}
        owned = {pid: row for pid, row in table.items() if row["pgid"] in groups}
        C.save_json(self.evidence / f"cleanup_before{self.tag}.json", owned)
        for p in reversed(self.procs):
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except (ProcessLookupError, PermissionError):
                pass
        live: dict = {}
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            for p in self.procs:
                p.poll()
            current = process_table()
            live = {pid: row for pid, row in current.items()
                    if row["state"] != "Z"
                    and (row["pgid"] in groups
                         or (pid in owned and row["start"] == owned[pid]["start"]))}
            if not live:
                break
            time.sleep(0.1)
        for pid, row in live.items():
            cur = process_table().get(pid)
            if cur and cur["start"] == row["start"]:
                try:
                    os.kill(pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
        for p in self.procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
        for fh in self.files:
            fh.close()
        remaining = strays()
        C.save_json(self.evidence / f"cleanup_after{self.tag}.json", remaining)
        return not remaining


def wait_controller(session: Session, name: str, bound_s: float = 60.0) -> str:
    return session.run(["bash", "-c",
                        f"source {C.REPO}/scripts/lib/gz_settle.sh; "
                        f"gz_wait_controller_active_bounded {name} {int(bound_s)}"],
                       f"controller_ready_{name}", timeout=bound_s + 30)


def bring_up(session: Session, evidence: Path, skip_preflight: bool) -> None:
    """Clean-slate assert, launch, wait for controllers, preflight."""
    pre = strays()
    C.save_json(evidence / f"prelaunch_process_census{session.tag}.json", pre)
    if pre:
        raise RuntimeError(f"pre-existing runtime processes, no launch "
                           f"attempted: {list(pre.values())}")
    session.run(["bash", "-c",
                 f"source {C.REPO}/scripts/lib/gz_settle.sh; "
                 "ps() { command ps \"$@\" | awk '$2 !~ /gvfsd/'; }; "
                 "gz_assert_clean_slate"], "clean_slate", timeout=60)

    print("  launching sim (parallel_jaw, headless, no move_group, no m3_grasp)",
          flush=True)
    session.launch("sim", ["ros2", "launch", "ur5e_robotiq_description",
                           "ur5e_robotiq_sim_control.launch.py",
                           "gripper_model:=parallel_jaw",
                           "enable_camera:=false", "gazebo_gui:=false"])
    for ctrl in (C.ARM_CONTROLLER, C.GRIPPER_CONTROLLER):
        out = wait_controller(session, ctrl)
        print("   ", out.strip().splitlines()[-1], flush=True)

    if skip_preflight:
        return
    print("  preflight", flush=True)
    pf = subprocess.run(
        [sys.executable, str(HERE / "cs04_preflight.py"),
         "--evidence", str(evidence / f"preflight{session.tag}"), "--no-build"],
        env=session.env, capture_output=True, text=True, timeout=900)
    (evidence / f"preflight_stdout{session.tag}.log").write_text(pf.stdout + pf.stderr)
    print("    " + "\n    ".join(pf.stdout.strip().splitlines()[-8:]), flush=True)
    if pf.returncode != 0:
        raise RuntimeError(f"preflight did not PASS; see "
                           f"preflight_stdout{session.tag}.log")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=C.VALID_REPS_REQUIRED)
    ap.add_argument("--conditions", default=",".join(C.CONDITIONS))
    ap.add_argument("--evidence", default=None)
    ap.add_argument("--skip-preflight", action="store_true")
    ap.add_argument("--keep-sim", action="store_true")
    ap.add_argument("--split-reps", action="store_true",
                    help="run each repetition in its own fresh simulator "
                         "launch (contract 7.3 fallback)")
    args = ap.parse_args()
    conditions = [c.strip() for c in args.conditions.split(",") if c.strip()]
    for c in conditions:
        if c not in C.CONDITIONS:
            print(f"unknown condition {c!r}; expected a subset of "
                  f"{C.CONDITIONS}", file=sys.stderr)
            return 2

    evidence = Path(args.evidence) if args.evidence else C.evidence_root("campaign")
    evidence.mkdir(parents=True, exist_ok=False)
    print(f"CS0.4 campaign evidence: {evidence}", flush=True)

    planned_seams = sum(C.condition(c).n_seams for c in conditions) * args.reps
    manifest = dict(
        milestone="CS0.4", stage="CS0.4",
        started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        git_head=C.git_head(), git_status_porcelain=C.git_status_porcelain(),
        contract="docs/chunk_safety/CS04_EXPERIMENT_CONTRACT.md",
        conditions=conditions, reps_requested=args.reps,
        repetition_order=("round robin by repetition, each repetition in its "
                          "own fresh launch" if args.split_reps
                          else "round robin by repetition, single launch"),
        split_reps=args.split_reps,
        planned_runs=len(conditions) * args.reps,
        planned_seams=planned_seams,
        condition_contracts={c: C.contract_snapshot(C.condition(c))
                             for c in conditions},
        evidence_dir=str(evidence))
    print(f"  planned: {manifest['planned_runs']} runs, "
          f"{planned_seams} seams", flush=True)

    attempts = {c: 0 for c in conditions}
    valid = {c: 0 for c in conditions}
    records: list[dict] = []
    rc = 1

    import rclpy
    import cs04_run_condition as R

    def do_runs(session: Session, reps: list[int]) -> None:
        rclpy.init()
        node = R.RunnerNode()
        try:
            node.spin(1.5)
            for rep in reps:
                for cond in conditions:
                    attempts[cond] += 1
                    out_dir = evidence / "runs" / f"{cond}_rep{rep}"
                    rec = R.run_one(node, cond, rep, out_dir)
                    records.append(dict(condition=cond, repetition=rep,
                                        dir=str(out_dir),
                                        invalid_reasons=rec["invalid_reasons"],
                                        aborted=rec["aborted"]))
                    if not rec["invalid_reasons"]:
                        valid[cond] += 1
                    node.spin(1.0)
            # One recorded replacement attempt per short condition. Never a
            # silent retry: the failed attempt stays in the evidence.
            for cond in conditions:
                while (valid[cond] < C.VALID_REPS_REQUIRED
                       and attempts[cond] < C.MAX_ATTEMPTS_PER_CONDITION):
                    attempts[cond] += 1
                    rep = attempts[cond]
                    print(f"  {cond}: only {valid[cond]} valid run(s); "
                          f"recorded replacement attempt rep{rep}", flush=True)
                    out_dir = evidence / "runs" / f"{cond}_rep{rep}"
                    rec = R.run_one(node, cond, rep, out_dir)
                    records.append(dict(condition=cond, repetition=rep,
                                        dir=str(out_dir),
                                        invalid_reasons=rec["invalid_reasons"],
                                        aborted=rec["aborted"]))
                    if not rec["invalid_reasons"]:
                        valid[cond] += 1
                    node.spin(1.0)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    sessions: list[Session] = []
    try:
        if args.split_reps:
            for rep in range(1, args.reps + 1):
                s = Session(evidence, tag=f"_rep{rep}")
                sessions.append(s)
                print(f"  --- fresh launch for repetition {rep} ---", flush=True)
                bring_up(s, evidence, args.skip_preflight)
                do_runs(s, [rep])
                if not args.keep_sim:
                    print(f"  teardown clean="
                          f"{s.cleanup()}", flush=True)
        else:
            s = Session(evidence)
            sessions.append(s)
            bring_up(s, evidence, args.skip_preflight)
            do_runs(s, list(range(1, args.reps + 1)))
        manifest.update(attempts=attempts, valid_runs=valid, runs=records,
                        finished_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                   time.gmtime()))
        C.save_json(evidence / "cs04_campaign_manifest.json", manifest)
        rc = 0
    except Exception as exc:
        manifest["error"] = repr(exc)
        manifest.update(attempts=attempts, valid_runs=valid, runs=records)
        C.save_json(evidence / "cs04_campaign_manifest.json", manifest)
        print(f"CAMPAIGN ERROR: {exc!r}", file=sys.stderr, flush=True)
    finally:
        if not args.keep_sim:
            for s in sessions:
                if s.procs:
                    clean = s.cleanup()
                    print(f"  teardown{s.tag} clean={clean}", flush=True)

    # Analysis is offline and runs even if the campaign ended early, so a
    # partial campaign still produces inspectable evidence.
    an = subprocess.run(
        [sys.executable, str(HERE / "cs04_analyze.py"), "--campaign", str(evidence)],
        capture_output=True, text=True, timeout=3600)
    (evidence / "analysis_stdout.log").write_text(an.stdout + an.stderr)
    print(an.stdout)
    if an.returncode != 0:
        print(an.stderr, file=sys.stderr)
    return rc or an.returncode


if __name__ == "__main__":
    sys.exit(main())
