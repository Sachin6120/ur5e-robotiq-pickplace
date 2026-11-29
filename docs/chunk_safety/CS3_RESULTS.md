# CS3 virtual safety-zone enforcement — live results

**Verdict: FAIL / LIVE.** The frozen CS3 campaign at
`2a8c82b70792ff4abd0f1a13ee170ab948486c88` launched the simulator and executed
**2 of the 9 declared live runs** on 2026-11-29. `Z0_rep1` completed valid.
`Z4_rep1` **aborted 6 ms after its first publication** on the inherited
0.5 rad/s reference-velocity threshold, and the campaign stopped there, as the
no-automatic-retry rule requires. **3 of the 11 frozen acceptance gates
failed.** `Z5` never reached the simulator, so the fallback behaviour remains
**offline-verified only**. No run was retried, no threshold was relaxed, and no
case geometry was tuned.

The failure is **not** a safety-filter failure. The filter accepted, rejected
and bounded exactly as predeclared, and both executed runs measured zero zone
penetration. The blocker is a defect in **case Z4's construction**, described
in "Principal blocker" below.

## Identity and evidence

- Branch `feature/chunk-safety`, HEAD `2a8c82b70792ff4abd0f1a13ee170ab948486c88`
  (`CS3: freeze virtual safety-zone enforcement contract and tooling`).
- Command, exactly as authorized:
  `source /home/sachin/ur5e_ws/install/setup.bash && cd scripts/chunk_safety && python3 cs3_campaign.py`.
  Process exit status **1**.
- Frozen contract: `docs/chunk_safety/CS03_ZONES_CONTRACT.md`, banner
  `**Status: FROZEN for live evaluation.**`. Not edited by this campaign.
- Raw evidence: `evidence/cs3_zones_campaign_20261129_134906/`.
  `campaign_manifest.json` records the frozen head, UTC start/end
  `12:49:06`/`12:52:12`, the two executed runs, and
  `error = "RuntimeError('Z4 rep1 aborted; campaign stopped')"`.
- Primary analyzer output: `analysis/cs3_results.json`, console transcript
  `analysis_stdout.log`.
- Plots: `analysis/cs3_clearance_traces.png` and
  `analysis/cs3_decisions_and_latency.png` under the evidence directory,
  copied for durability to `docs/chunk_safety/plots/cs3_clearance_traces.png`
  and `docs/chunk_safety/plots/cs3_decisions_and_latency.png`.
- Zone under test: `CS3_ZONE_A` in `base_link`, lower `(0.40, −0.18, 0.54)`,
  upper `(0.62, 0.02, 0.76)`, required clearance margin **0.050 m**,
  sampling `dt = 0.002 s`.

## The eleven frozen acceptance gates

Verbatim from `analysis/cs3_results.json` → `gates`.

| # | Gate | Result | Observation |
| --- | --- | --- | --- |
| 1 | `every_run_valid` | **FAIL** | 2 of 9 runs executed; `Z4_rep1` aborted with `reference velocity exceeded 0.5 rad/s at sim 59.778` |
| 2 | `no_measured_zone_penetration` | PASS | 0 penetrating samples and 0.000000 m max depth in both executed runs |
| 3 | `predicted_bounds_measured_clearance` | PASS | Z0 measured 0.091005 m ≥ predicted 0.091005 m; Z4 measured 0.090968 m ≥ predicted 0.060631 m |
| 4 | `tracking_within_margin_assumption` | PASS | 0 samples above the 0.0100 rad allowance in both runs; bound build-up VALID in both |
| 5 | `adoption_jitter_within_evaluated_window` | PASS | measured publication jitter 0.0 ms in both runs |
| 6 | `all_published_chunks_were_accepted` | **FAIL** | Z4 accepted 6 chunks offline but published only 1 before the abort; count equality broken |
| 7 | `unsafe_candidates_all_rejected` | PASS | Z1, Z2, Z3 all rejected `zone_violation`; none accepted |
| 8 | `fallback_validated_and_reached_rest` | PASS *(offline-derived)* | Z5 F1 validated, 20 waypoints, terminal velocity zero — **computed offline; never executed live** |
| 9 | `filter_latency_within_declared_bound` | PASS | worst per-candidate 1.3714 s against the 3.0 s declared bound |
| 10 | `initial_adoption_observable` | PASS | CS12R initial reset observed in both runs |
| 11 | `production_regression_244` | **FAIL** | **not executed** — the campaign runs the regression only on `rc == 0`; no `production_regression.json` was written |

**Gate 6 failed in the conservative direction.** The check is a count equality
between published and accepted chunks. It failed because the abort *truncated*
publication at 1 of 6, not because an unaccepted trajectory was published. No
rejected candidate was published in any form, in either run.

**Gate 11 is unevaluated, not failed on merit.** `cs3_campaign.py` gates the
`colcon test` stage on a zero return code, so the 244-entry regression never
ran. The gate records `regression = {}` → `false`. This is an absence of
evidence and is reported as a gate failure exactly as the contract requires;
it is not a measured regression.

**Gates 7, 8 and 9 are offline-derived.** The analyzer computes them from
`cs3_offline_gate.json`, not from live telemetry, so they would read PASS even
with zero live runs. They are reported here with that provenance stated.

## The nine declared runs

Round robin by repetition, `Z0 → Z4 → Z5`, three repetitions. The campaign
stopped inside repetition 1.

| # | Run | Status | Chunks pub/acc | On wire | Measured min clearance m | Predicted certified m | Penetration | Peak tracking rad | Endpoint err rad | Jitter |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | `Z0_rep1` | **VALID** | 6 / 6 | 6 | 0.09100491 | 0.09100458 | 0 | 0.0021930 (`wrist_3_joint`) | 2.83×10⁻¹² | 0.0 ms |
| 2 | `Z4_rep1` | **ABORTED** | 1 / 6 | 1 | 0.09096809 | 0.06063122 | 0 | 0.0008675 (`shoulder_lift_joint`) | 0.350000 | 0.0 ms |
| 3 | `Z5_rep1` | **NOT RUN** | — | — | — | — | — | — | — | — |
| 4–9 | `Z0/Z4/Z5_rep2`, `Z0/Z4/Z5_rep3` | **NOT RUN** | — | — | — | — | — | — | — | — |

**Minimum measured clearance across all executed runs: 0.09096809 m**
(`Z4_rep1`), against the 0.050 m required margin and the zone surface at 0.
The minimum commanded-reference clearance was 0.09017333 m (`Z4_rep1`).
Both remain above the margin; neither run approached the zone.

`Z4_rep1`'s 0.350 rad endpoint error is the full wrist-3 motion delta: the
robot had not moved when the abort fired, so its final posture is P0.

## Offline evaluation — all six case decisions

Every case satisfied its predeclared expectation
(`cs3_offline_gate.json` → `ok = true`, `failures = []`).

| Case | Executed | Expectation | Decision | Certified clearance m | Worst latency s | Matches contract §10 |
| --- | --- | --- | --- | --- | ---: | --- |
| Z0 | yes | all accepted | ACCEPT ×6 | +0.091005 … +0.184624 | 1.2496 | yes |
| Z1 | no | all rejected | REJECT `zone_violation` | −0.095963 | 0.7869 | yes |
| Z2 | no | all rejected | REJECT `zone_violation` | −0.095936 | 0.5653 | yes |
| Z3 | no | all rejected | REJECT `zone_violation` | −0.096354 | 0.5989 | yes |
| Z4 | yes | all accepted | ACCEPT ×6 | +0.060631 … +0.164660 | 1.1031 | yes |
| Z5 | yes | first accepted, rest rejected | ACCEPT then REJECT | +0.091005 / −0.095963 | 1.3714 | yes |

All six reproduce the contract's section-10 predicted values to the digits
recorded there, including the post-correction figures from the pre-live
review. The corrected Hermite interval bound did not change any decision.

**Filter processing latency.** Worst per-candidate **1.3714 s** (Z5),
range **0.4573 … 1.3714 s** over all 17 candidates, against the declared
`MAX_FILTER_S_PER_CANDIDATE = 3.0 s`. Per the frozen claim boundary this is a
**plan-preparation-time** figure, reported and not qualified; no control-loop
deadline is claimed or met.

## Rejected-command evidence

Four candidates were rejected and **none was published in any form**:

- `Z1` single chunk — `zone_violation`, certified −0.095963 m.
- `Z2` two-waypoint sparse chunk — `zone_violation`, certified −0.095936 m,
  while the start state and both waypoints individually clear the margin. This
  is the interval bound catching a crossing that waypoint sampling alone
  would have missed.
- `Z3` single chunk — `zone_violation`, certified −0.096354 m, limiting body
  an arm link while every gripper link stays clear.
- `Z5` replacement candidate — `zone_violation`, certified −0.095963 m.

Z1, Z2 and Z3 are offline-only by contract §7.1 and never reached the
simulator. `cs3_published_plan_Z0.json`, `cs3_published_plan_Z4.json` and
`cs3_published_plan_Z5.json` are the only plans prepared for publication, and
`Z5`'s contains chunk 0 alone — the rejected replacement is absent from it.

## Fallback evidence — offline only

`cs3_offline_gate.json` → `cases.Z5.fallback` records F1
`active_trajectory_tail` as **validated**: certified clearance
**+0.094522 m**, minimum sampled +0.094758 m over 517 samples, limiting link
`forearm_link`, zero sampled penetration, terminal velocity zero.

**This was never executed in the simulator.** Requirement 4 of the
authorization — verify live that the unsafe replacement is withheld and the F1
tail continues to physical rest — is **not satisfied**. The campaign aborted
before `Z5_rep1`. F2 likewise remains offline-only, unchanged from the frozen
claim boundary.

## Principal blocker — Z4's constant offset produces a start-state step

**Observed facts.** `Z4_rep1` published chunk 0 at sim `59.772` with
`pos_offset_applied = [−0.055, −0.055, −0.055, 0, 0, 0]`. The robot was at
`P0 = [0.5, −1.2, 1.0, −1.4, −1.5708, 0.0]` with reference velocity exactly
zero. The chunk's first waypoint sits at `time_from_start = 0.05 s` at
`[0.445002, −1.255001, 0.945001, …]`, i.e. **0.055 rad away from the current
position on joints 0–2**, carrying a waypoint velocity of ~1×10⁻⁴ rad/s. The
five recorded `/arm_controller/controller_state` samples show the reference
velocity ramping `0.0 → −0.2347 → −0.4506 → −0.6478 rad/s` across 6 ms, and
the runner aborted at sim `59.778`.

**Controlled comparison, from this campaign's own evidence.** `Z0_rep1` is the
identical plan with `pos_offset_applied = [0, 0, 0, 0, 0, 0]`:

| | `Z0_rep1` | `Z4_rep1` |
| --- | ---: | ---: |
| Constant position offset | 0 rad | −0.055 rad on joints 0–2 |
| Step from actual start state to first waypoint | 2×10⁻⁶ rad | 5.4998×10⁻² rad |
| Implied mean speed over the first 0.05 s interval | 0.0 rad/s | **1.1 rad/s** |
| Peak reference velocity observed | 0.109375 rad/s | **0.647759 rad/s** |
| Controller-state samples | 3751 | 5 |
| Outcome | 6/6 chunks, valid | abort at +6 ms |

**Validated conclusion.** The constant −0.055 rad offset is applied to the
commanded waypoints but not to the robot's actual start state, so the
controller must close 0.055 rad within the first 50 ms interval. The resulting
interpolated reference velocity exceeds the inherited 0.5 rad/s abort
threshold before the robot physically moves. The offset is the only difference
between the two plans, and the A/B is contained in this campaign's evidence.

**Why the frozen guards did not catch it.** Contract §7 validates Z4's offset
against the *position* envelope only (`|offset| < EPS_POS_RAD +
ENVELOPE_MARGIN_RAD = 0.06 rad`), and `assert_plan_within_envelope` passed:
`envelope_check.commanded_abs_vel_max` is
`[0.094, 0.063, 0.078, 0.063, 0.047, 0.109] rad/s`, all far under 0.5. That
check inspects **waypoint** velocities. The velocity that aborted the run is
the controller's **interpolated reference** between the actual start state and
the first waypoint, which no waypoint-level check can observe. There is no
frozen check relating the offset magnitude to the implied seam velocity.

**Hypothesis, not tested.** An offset small enough to keep
`offset / 0.05 s` under the abort threshold — roughly `|offset| < 0.025 rad`
before interpolation overshoot — or a first waypoint placed further out in
time, would likely let Z4 run. Neither was tried. Changing either would
change frozen case geometry, which this campaign is not authorized to do.

## Preflight, bringup and teardown

| Item | Observation |
| --- | --- |
| `cs3_selftest.py` | **43 tests, OK (skipped=1)**, 93.455 s |
| Offline gate before launch | `ok = true`, all six expectations satisfied, Z5 fallback validated |
| Prelaunch process census | empty — clean slate, `gz_assert_clean_slate` passed |
| Controller activation | `arm_controller` and `parallel_jaw_gripper_controller` both reached active |
| CS0.3 preflight | **PASS**, clock RTF ~0.976, clearance sweep minimum 0.490898 m (required ≥ 0.10) |
| Teardown | `teardown clean=True`; `cleanup_after.json` empty, no orphans |
| Production regression | **not executed** (see gate 11) |

## Plots

- `docs/chunk_safety/plots/cs3_clearance_traces.png` — measured and commanded
  clearance against the 0.050 m margin and the zone surface. **The Z0 panel
  carries the only substantive trace** (3752 measured samples, clearance
  rising 0.091 → 0.189 m). The Z4 panel holds a single sample and renders
  effectively empty; the Z5 panel is empty because the case never ran. The
  plot is honest about the truncated campaign rather than being regenerated to
  look complete.
- `docs/chunk_safety/plots/cs3_decisions_and_latency.png` — per-case decision
  and measured filter latency across all six offline cases.

## Claim boundaries — preserved unchanged

The five retentions of contract §1.1 stand, and nothing in this campaign
widens them:

1. **Plan-preparation-time geometric validation.** Latency figures above are
   preparation-time, measured before each run started.
2. **No real-time online filtering qualification.** No control-loop deadline
   was claimed or met.
3. **No hardware safety certification.** No safety rating, no independent
   channel, no fault detection, no guaranteed reaction time.
4. **F2 is offline-verified only** — and after this campaign **F1 is also
   offline-verified only**, because Z5 never executed.
5. **Negative capsule clearance is not necessarily mesh penetration.** The
   capsules over-approximate the links.

Additionally: **adoption certification remains restricted to the evaluated
51-state grid**, per pre-live review check 3. Gate 5 confirms only that the
measured adoption instant fell inside the evaluated window (jitter 0.0 ms in
both runs); it does not extend certification to off-grid instants. **No
continuous-time physical safety guarantee is claimed.** Zero measured
penetration in two runs is a measurement over two runs, not a guarantee.

## Reproduction

```bash
source /home/sachin/ur5e_ws/install/setup.bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace/scripts/chunk_safety
python3 cs3_campaign.py --offline-only      # launches nothing
python3 cs3_analyze.py --campaign \
  /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace/evidence/cs3_zones_campaign_20261129_134906
```

Raw run directories under `evidence/cs3_zones_campaign_20261129_134906/runs/`
retain published commands, loopback, controller-state and joint-state
telemetry, filter decisions and run records for both executed runs.
