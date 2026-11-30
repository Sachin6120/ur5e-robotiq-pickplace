#!/usr/bin/env python3
"""CS0.3 campaign: launch the sim once, run all five conditions, analyse.

Process hygiene follows this repository's established rules
(scripts/lib/gz_settle.sh, scripts/test_stage3c_c3.py): assert a clean slate
instead of assuming one, tear down by process group, and census for orphans
afterwards.

Repetition order is ROUND ROBIN by repetition (rep 1: A0..A4, rep 2: A0..A4,
rep 3: A0..A4), so any time-dependent drift in a long-running simulator is
spread evenly across the five conditions rather than loading onto whichever
condition happened to run last. The contract does not fix the ordering; this
choice is recorded here and in the delivered report.

An invalid run is recorded with its reason and is replaced at most once per
condition (contract section 6.3). It is never silently retried or discarded.

Usage:
    python3 scripts/chunk_safety/cs03_campaign.py
    python3 scripts/chunk_safety/cs03_campaign.py --reps 3 --conditions A0,A1,A2,A3,A4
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

import cs03_common as C

STRAY_NAMES = ("gz sim", "gz-sim", "ruby /usr/bin/gz", "move_group", "m3_grasp",
               "dynamic_obstacle_scene_node", "parameter_bridge",
               "robot_state_publisher", "controller_manager/spawner",
               "static_scene_tf", "object_detector", "object_position_world")


def process_table() -> dict:
    rows = {}
    for path in Path("/proc").iterdir():
        if not path.name.isdigit():
            continue
        try:
            stat = (path / "stat").read_text().rsplit(")", 1)[1].split()
            argv = (path / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
            rows[int(path.name)] = dict(state=stat[0], ppid=int(stat[1]),
                                        pgid=int(stat[2]), start=stat[19], argv=argv)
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
            and "cs03_" not in row["argv"]}


class Session:
    def __init__(self, evidence: Path):
        self.evidence = evidence
        self.procs: list[subprocess.Popen] = []
        self.files = []
        self.env = C.ros_env()

    def run(self, args, name, timeout=120):
        r = subprocess.run(args, env=self.env, capture_output=True, text=True, timeout=timeout)
        (self.evidence / (name + ".log")).write_text(r.stdout + r.stderr)
        if r.returncode:
            raise RuntimeError(f"{name}: return code {r.returncode}; see {name}.log")
        return r.stdout + r.stderr

    def launch(self, name, args):
        fh = (self.evidence / (name + ".log")).open("w")
        self.files.append(fh)
        p = subprocess.Popen(args, env=self.env, stdout=fh, stderr=subprocess.STDOUT,
                             start_new_session=True, cwd=str(C.REPO))
        self.procs.append(p)
        return p

    def cleanup(self) -> bool:
        table = process_table()
        groups = {p.pid for p in self.procs}
        owned = {pid: row for pid, row in table.items() if row["pgid"] in groups}
        C.save_json(self.evidence / "cleanup_before.json", owned)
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
                    if row["state"] != "Z" and (row["pgid"] in groups
                                                or (pid in owned
                                                    and row["start"] == owned[pid]["start"]))}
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
        C.save_json(self.evidence / "cleanup_after.json", remaining)
        return not remaining


def wait_controller(session: Session, name: str, bound_s: float = 60.0) -> str:
    return session.run(["bash", "-c",
                        f"source {C.REPO}/scripts/lib/gz_settle.sh; "
                        f"gz_wait_controller_active_bounded {name} {int(bound_s)}"],
                       f"controller_ready_{name}", timeout=bound_s + 30)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=C.VALID_REPS_REQUIRED)
    ap.add_argument("--conditions", default=",".join(C.CONDITIONS))
    ap.add_argument("--evidence", default=None)
    ap.add_argument("--skip-preflight", action="store_true")
    ap.add_argument("--keep-sim", action="store_true")
    args = ap.parse_args()
    conditions = [c.strip() for c in args.conditions.split(",") if c.strip()]
    for c in conditions:
        if c not in C.CONDITIONS:
            print(f"unknown condition {c!r}", file=sys.stderr)
            return 2

    evidence = Path(args.evidence) if args.evidence else C.evidence_root("campaign")
    evidence.mkdir(parents=True, exist_ok=False)
    print(f"CS0.3 campaign evidence: {evidence}", flush=True)

    manifest = dict(
        stage="CS0.3", started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        git_head=C.git_head(), git_status_porcelain=C.git_status_porcelain(),
        conditions=conditions, reps_requested=args.reps,
        repetition_order="round robin by repetition",
        contract="docs/chunk_safety/CS03_EXPERIMENT_CONTRACT.md",
        evidence_dir=str(evidence))

    session = Session(evidence)
    rc = 1
    try:
        pre = strays()
        C.save_json(evidence / "prelaunch_process_census.json", pre)
        if pre:
            raise RuntimeError(f"pre-existing runtime processes, no launch attempted: "
                               f"{list(pre.values())}")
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

        if not args.skip_preflight:
            print("  preflight", flush=True)
            pf_dir = evidence / "preflight"
            pf = subprocess.run(
                [sys.executable, str(Path(__file__).resolve().parent / "cs03_preflight.py"),
                 "--evidence", str(pf_dir), "--no-build"],
                env=session.env, capture_output=True, text=True, timeout=600)
            (evidence / "preflight_stdout.log").write_text(pf.stdout + pf.stderr)
            print("    " + "\n    ".join(pf.stdout.strip().splitlines()[-6:]), flush=True)
            manifest["preflight_returncode"] = pf.returncode
            if pf.returncode != 0:
                raise RuntimeError("preflight did not PASS; see preflight_stdout.log")

        import rclpy
        import cs03_run_condition as R

        rclpy.init()
        node = R.RunnerNode()
        attempts = {c: 0 for c in conditions}
        valid = {c: 0 for c in conditions}
        records = []
        try:
            node.spin(1.5)
            for rep in range(1, args.reps + 1):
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
            # one recorded replacement attempt per condition that is short
            for cond in conditions:
                while (valid[cond] < C.VALID_REPS_REQUIRED
                       and attempts[cond] < C.MAX_ATTEMPTS_PER_CONDITION):
                    attempts[cond] += 1
                    rep = attempts[cond]
                    print(f"  {cond}: only {valid[cond]} valid run(s); recorded "
                          f"replacement attempt rep{rep}", flush=True)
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

        manifest.update(attempts=attempts, valid_runs=valid, runs=records,
                        finished_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
        C.save_json(evidence / "campaign_manifest.json", manifest)
        rc = 0
    except Exception as exc:
        manifest["error"] = repr(exc)
        C.save_json(evidence / "campaign_manifest.json", manifest)
        print(f"CAMPAIGN ERROR: {exc!r}", file=sys.stderr, flush=True)
    finally:
        if not args.keep_sim:
            clean = session.cleanup()
            print(f"  teardown clean={clean}", flush=True)

    # Analysis is offline and runs even if the campaign ended early, so a
    # partial campaign still produces inspectable evidence.
    an = subprocess.run(
        [sys.executable, str(Path(__file__).resolve().parent / "cs03_analyze.py"),
         "--campaign", str(evidence)],
        capture_output=True, text=True, timeout=1800)
    (evidence / "analysis_stdout.log").write_text(an.stdout + an.stderr)
    print(an.stdout)
    if an.returncode != 0:
        print(an.stderr, file=sys.stderr)

    sm = subprocess.run(
        [sys.executable, str(Path(__file__).resolve().parent / "cs03_seam_model.py"),
         "--campaign", str(evidence)],
        capture_output=True, text=True, timeout=1800)
    (evidence / "seam_model_stdout.log").write_text(sm.stdout + sm.stderr)
    print(sm.stdout)
    if sm.returncode != 0:
        print(sm.stderr, file=sys.stderr)
    return rc or an.returncode or sm.returncode


if __name__ == "__main__":
    sys.exit(main())
