# CS1 + CS2 — action-chunk smoothing experiment contract

**Status: FROZEN for live evaluation.** Freeze this text and the accompanying CS1/CS2 scripts before
running Gazebo. Record the freeze commit in the campaign report. A failed
or incomplete run remains evidence; do not retune this contract after seeing
it. After approval, change the banner to `**Status: FROZEN for live
evaluation.**` as part of the manual freeze; the campaign refuses to launch
while the draft banner remains.

## CS0.4R execution fallback decision

CS0.3 is PASS / LIVE VERIFIED (`CS03_RESULTS.md`); CS0.4 is FAIL / LIVE
VERIFIED (`CS04_RESULTS.md`). CS1/CS2 deliberately use **CS0.3's 1 Hz
trajectory-replacement pathway**, its ROS telemetry node, simulator session,
preflight and measured settle. No 50/100 Hz streaming, watchdog or passive
publisher-loss qualification is claimed. This is the separate CS0.4R
execution fallback for the smoothing and later zone experiments.

## Fixed system and matrix

P0 comes from `config/scene.yaml`; the nominal 6.0 s quintic reference and
six-joint displacement `[+.30, -.20, +.25, -.20, +.15, +.35]` rad are the
frozen CS0.3 definitions. The controller updates at 500 Hz and uses
`header.stamp=0` start-now replacement. Its installed spline interpolator
uses **cubic Hermite** between the position/velocity waypoints sent here;
the mathematical splice is not the controller's executed polynomial.

All chunked conditions publish at nominal motion times 0, 1, 2, 3 and 4 s,
with 2.0 s horizon and 0.05 s waypoint spacing. Replacement remains genuine
overlap. **Five chunks and four seams** are used rather than CS0.3's six:
the final k=4 chunk is unperturbed and ends at the **common intended target**
P0+Δ at motion time 6.0 s. This is declared before the run, applies equally
to raw and smoothed cases, and adds no motion time. Recording continues to
7.5 s as in CS0.3. Exactly three attempts per condition, in round-robin
order by repetition; no automatic replacement attempt.

| Condition | Command |
| --- | --- |
| M0 | One uninterrupted nominal trajectory. |
| M1 | Raw position disagreement: +0.010 rad on every joint of odd chunks k=1,3. |
| M2 | Same raw policy as M1; splice each incoming chunk k=1..4. |
| M3 | Raw position **and** velocity disagreement: +0.010 rad and +0.050 rad/s on every joint of odd chunks k=1,3. |
| M4 | Same raw policy as M3; splice each incoming chunk k=1..4. |

Each repetition homes to P0 using CS0.3's 3.0 s quintic home, then requires
measured position ≤0.001 rad and speed ≤0.001 rad/s continuously for 0.5 s,
and records a 0.5 s quiescent window. Conditions share the same nominal
trajectory, perturbations, start criteria and publication grid. The only
paired change is the local splice. Raw and smoothed plans, actual published
messages and timing are archived separately.

## One smoothing method

For every incoming chunk k≥1, use a **0.250 s local quintic splice**.
At its start, take p/v from the outgoing raw chunk's waypoint at local
time 1.000 s and acceleration from the **left-hand cubic Hermite segment**
0.950→1.000 s. At its end, take p/v from the new raw chunk's waypoint at
0.250 s and acceleration from the **right-hand cubic Hermite segment**
0.250→0.300 s. Solve the unique per-joint degree-five polynomial matching
position, velocity and acceleration at both boundaries. Replace only the
incoming waypoints at 0.050, 0.100, 0.150, 0.200 and 0.250 s with sampled
splice p/v. Points after 0.250 s, publication times and the terminal zero
velocity are unchanged. Chunk k=0 is unchanged. No trajectory is deleted.

The runner sends p/v waypoints, so the controller still interpolates cubic
segments, including its own adoption blend to the first point. The planned
quintic's C2 boundary match is a construction check; **success is determined
from the controller reference and measured joint-state streams**. Planned
quintic and every controller-style cubic segment, including an idealized
incoming adoption blend, are checked at 1 ms spacing against each joint's
CS0.3 position envelope, ±2π position and π rad/s velocity before any
publication. The simulated adoption blend uses the outgoing command at the
nominal seam; live adoption phase remains an experimental uncertainty.

Plan preparation finishes **before** homing/motion, so it adds zero
intentional per-seam processing delay. The per-chunk splice construction
must take ≤0.050 s wall time; the whole preparation time is recorded.
Publication jitter remains bounded by CS0.3's 0.050 s sim-time gate; actual
wall and sim publication/adoption sample times are reported separately.

## Observation and comparison

Reuse CS0.3's `controller_state`, `/joint_states`, command loopback and
quiescent CSV schema. Retain raw policy plans, planned smoothed plans,
published commands, splice coefficients/boundaries, build time, sampled
reference acceleration, reconstructed reference jerk, and finite-difference
measured acceleration/jerk. Measured derivatives are interpreted against
M0's moving artefact floor, as CS0.3 established; no measured jerk limit
is inferred. Report endpoint and tracking error, total plan preparation
time, publication jitter, sampled adoption latency and trajectory deviation
from M0. Plot raw versus smoothed wrist-3 reference acceleration on the same
axes for both pairs.

At the **1 Hz** replacement rate, count `reference.time_from_start` resets
independently of message timestamps, then pair them in order only if count
equals published and loopback counts, the command publisher is exclusive,
and every reset callback's monotonic wall timestamp lies after its paired
publication and before the next publication. A reset is a sampled adoption
marker, not a controller receipt timestamp. No CS0.4 sim-time publication
bracket or high-frequency identity assumption is imported. A failed
association invalidates the run; do not infer a dropped command from it.

For each of the four replacement seams, the reference-acceleration window
is **[observed reset −0.020 s, observed reset +0.300 s]** in controller
simulation time. The post-window includes the full 0.250 s splice and the
following waypoint segment. The per-run statistic is the maximum absolute
`reference.accelerations` over **all six joints and all four windows**.
Pair by repetition: M1ᵣ vs M2ᵣ and M3ᵣ vs M4ᵣ (six comparisons). Each
smoothed peak must be ≤0.50 times its paired raw peak. Report each seam as
well as the per-run maximum; no averaging may hide a failed pair.

## Validity, safety and success gates

1. CS0.3 clean-slate assertion, controller-active wait and live preflight
   PASS; no competing command producer; no unexpected collision and pad
   clearance ≥0.10 m under the unchanged envelope. No object is spawned.
2. All 15 attempts recorded; three valid repetitions per condition; every
   chunk observed on wire; all 1/5 resets attributable under the low-rate
   wall-causality rule above. Controller-state coverage ≥95%, maximum sim
   sample gap ≤0.010 s, publication jitter ≤0.050 s. A run with an
   unobservable seam is invalid, not silently retried.
3. Planned splice p/v/a endpoint residual ≤1e-8 in SI units; finite inputs,
   positive finite duration, 1 ms interpolated command checks and terminal
   zero velocity all hold. Same raw command contents in each pair.
4. **Each** of the six paired worst-seam reference-acceleration reductions
   ≥50%; max controller-reference/feedback position tracking error
   ≤0.020 rad in every run; final measured posture error against common
   P0+Δ ≤0.010 rad in every run. Report any extra latency and deviation.
5. Existing production regression: `colcon test` then `colcon test-result
   --all --verbose` reports **244 tests, 0 errors, 0 failures, 0 skips**.
   No change to production code, launch files, controller configuration or
   validated CS0.3 constants.

Before publication, any nonfinite value, out-of-envelope interpolated path,
velocity above π, malformed timing, nonzero terminal velocity or splice
preparation over 0.050 s refuses the plan. During a run, CS0.3's measured
settle and 0.15 rad tracking abort remain active; this campaign adds a
0.5 rad/s abort on controller-reference or measured joint velocity, and
stops the campaign after any abort. A missing clock or wall deadline also
aborts. Record the failure and teardown by process group with an orphan
census. No automatic retries, threshold changes or post hoc exclusions.

## Reproduction after manual freeze and explicit live authorization

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace
python3 scripts/chunk_safety/cs12_selftest.py
python3 scripts/chunk_safety/cs03_selftest.py
source /home/sachin/ur5e_ws/install/setup.bash
python3 scripts/chunk_safety/cs12_campaign.py
# Offline reanalysis of preserved output:
python3 scripts/chunk_safety/cs12_analyze.py --campaign evidence/cs12_smoothing_campaign_<timestamp>
```

The campaign wrapper reuses `cs03_campaign.Session`, `strays`,
`wait_controller`, `cs03_preflight.py` and `cs03_run_condition.RunnerNode`.
The only CS0.3 script extension is an optional external plan and 0.5 rad/s
velocity abort in `run_one`; calls without these options retain the frozen
CS0.3 behavior. This contract has no live results yet.
