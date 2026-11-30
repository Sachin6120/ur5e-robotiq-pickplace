# CS12R — initial-adoption observability recovery contract

**Status: FROZEN for live evaluation.**
Manual freeze and a separate explicit live authorization are required before any
CS12R campaign. `cs12_campaign.py --recovery` refuses this draft banner.

## Authority and preserved failure

The original CS1/CS2 contract is frozen at
`1442375fb5ba150d037cbae71d2fc768211f3b29`. Its primary campaign in
`evidence/cs12_smoothing_campaign_20261129_112442/` remains **FAIL / LIVE**:
15 attempts, 10 valid runs, one formally qualifying pair. Its raw evidence,
`CS12_RESULTS.md`, plots and original analyzer output are retained unchanged.
No original run may be reclassified, excluded or overwritten. CS12R is a new
complete campaign, not a selective retry.

**Observed from original records:** M1 repetitions 1 and 3, M2 repetition 2,
and M3 repetitions 2 and 3 each published and looped back five chunks but
retained only four `reference.time_from_start` resets. In each of those five
runs, the first retained controller row is after chunk-0 publication and
already has `reference.time_from_start=0`; all four subsequent replacement
resets are visible. By contrast, valid runs retain a prior controller state
and then an observable first drop. `cs03_run_condition.py` sets `recording`
before chunk 0, but clears the quiescent buffers and publishes without
requiring a new pre-command controller callback.

| Invalid run | First controller callback after chunk-0 publish (wall ms) | First `reference.time_from_start` (s) | Resets / published / on wire |
| --- | ---: | ---: | --- |
| M1 rep 1 | +2.390 | 0 | 4 / 5 / 5 |
| M1 rep 3 | +1.509 | 0 | 4 / 5 / 5 |
| M2 rep 2 | +2.998 | 0 | 4 / 5 / 5 |
| M3 rep 2 | +2.461 | 0 | 4 / 5 / 5 |
| M3 rep 3 | +2.182 | 0 | 4 / 5 / 5 |

Source: each named run's controller-state CSV and published/loopback JSON in
the original campaign, interpreted with the unchanged `cs12_analyze.py`
reset detector. These are callback timestamps, not controller receipt times.

**Source-and-evidence conclusion:** the initial transition is missing from
those five *retained telemetry streams*. The recording flag began before
publication, so it is inaccurate to say the flag was enabled after adoption.
The evidence supports a late first retained sample, not command loss. A
controller-side adoption time cannot be recovered exactly from the sampled
callbacks. The corrected pre-command gate removes this specific capture
race; whether all 15 future runs will pass still requires live measurement.

## Only permitted runtime correction

Use the CS0.3 runner and CS1/CS2 plans unchanged. For CS12R only, after the
measured P0 settle and the 0.5 s quiescent window, enable continuous
telemetry and wait on an explicit **2.0 s wall-clock readiness deadline**.
Before publishing chunk 0, require a live controller-state publisher, two
fresh controller callbacks with increasing sim stamps and monotonic callback
times, a progressing `/clock`, finite six-joint reference position/velocity,
and positive preceding `reference.time_from_start`. Archive that preceding
reference state and readiness timing in each `run_record.json`. This is an
event-driven bounded gate, not a fixed startup sleep. If it times out,
record the failure, abort and tear down; do not retry automatically.

Retain those pre-command samples in the motion telemetry CSV. After the run,
require a sampled drop in `reference.time_from_start` after chunk-0
publication and before the next publication; otherwise mark the run invalid.
The frozen analyzer's independent reset-count and wall-causality gate still
applies. Do not synthesize a missing reset or infer a receipt timestamp.

The recovery flag is `cs12_campaign.py --recovery`; its default CS1/CS2
path is unchanged. `cs12_observability.py` contains pure readiness/reset
predicates. No smoother, streaming path, controller configuration, production
robot code, launch file, or original evidence is changed.

## Unchanged experiment and gates

| Item | CS12R requirement |
| --- | --- |
| Matrix and order | M0–M4; three repetitions each, round robin; all 15 new attempts |
| Motion | P0 and Δ from the original contract; six-second nominal motion, 1 Hz overlapping trajectory replacement, five chunks/four seams in M1–M4 |
| Disagreement | Odd-chunk +0.010 rad position for M1/M2; additionally +0.050 rad/s velocity for M3/M4 |
| Smoothing | The original local 0.250 s quintic splice; same endpoints, waypoint grid, and terminal zero velocity |
| Pairing | M1ᵣ/M2ᵣ and M3ᵣ/M4ᵣ, six pairs; each worst-seam six-joint controller-reference acceleration reduction ≥50% |
| Validity | All 15 attempts recorded, three valid runs per condition; all 1/5 initial/replacement resets observed and causally attributable; every chunk on wire; ≥95% controller-state coverage, ≤0.010 s sim sample gap, ≤0.050 s publication jitter |
| Motion safety | No unexpected collision; pad clearance ≥0.10 m under the unchanged envelope; tracking ≤0.020 rad; common-target measured endpoint ≤0.010 rad; existing 0.15 rad and 0.5 rad/s aborts |
| Plan and regression | Planned p/v/a boundary residual ≤1e-8; per-chunk build ≤0.050 s; finite/envelope/terminal checks unchanged; production regression 244 tests with zero errors, failures and skips |

The CS12R readiness deadline is a new observability precondition, not a
relaxation or replacement of any numerical acceptance threshold. Any abort
or invalid attempt remains evidence. There are no automatic retries or
post hoc exclusions.

## Metric provenance for the new report

Report three distinct endpoint quantities against P0+Δ:

1. **Planned:** final point of `planned_commands.json` and of the published
   terminal chunk. This was exactly 0 rad in all original runs.
2. **Controller reference:** last `ref_pos_*` row of the controller-state CSV.
   This was exactly 0 rad in all original runs; it is a sampled controller
   reference, not physical feedback.
3. **Actual measured joint:** `run_record.json.final_posture`, sourced from
   `RunnerNode.measured()` and `/joint_states`. It equals the last recorded
   measured joint-state position in the original runs. This produced the
   reported maximum **2.84×10⁻¹² rad** and is the only endpoint error used
   for the unchanged ≤0.010 rad acceptance gate.

The original **0.490898 m** pad clearance is from the live *preflight sweep*
(`preflight/preflight_report.json.clearance_sweep.min_clearance_m`, 656
samples), not a continuous clearance trace during the 15 executions. CS12R
must label the same source precisely; do not claim a measured execution
minimum unless a separately recorded execution clearance measurement exists.
Report predicted cubic acceleration separately from sampled controller
reference acceleration and finite-difference measured joint acceleration.
Also report processing latency, sampled adoption latency, trajectory
deviation, and planned versus executed continuity as in the original
contract, without treating model projections as live measurements.

## Offline qualification and manual freeze

Before freeze, run `cs12r_selftest.py`, `cs12_selftest.py`, and
`cs03_selftest.py` without launching Gazebo. The CS12R test reproduces the
original missing-first-row pattern and verifies that a genuine pre-command
sample exposes the first reset. It also verifies the draft guard refuses to
create an evidence directory.

Manual freeze must review the exact diff, change this banner to
`**Status: FROZEN for live evaluation.**`, and record a new freeze commit.
Neither the original frozen contract nor its historical results are edited.
Only after separate explicit live authorization, execute the complete new
campaign from the frozen tree:

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace
source /home/sachin/ur5e_ws/install/setup.bash
python3 scripts/chunk_safety/cs12_campaign.py --recovery
```

The wrapper creates a new `evidence/cs12r_smoothing_campaign_<timestamp>/`
directory and reuses the original preflight, session, teardown, production
regression, and offline analyzer. It never writes to the original campaign.
