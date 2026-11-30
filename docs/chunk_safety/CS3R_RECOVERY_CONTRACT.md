# CS3R — virtual safety-zone qualification recovery contract

**Status: FROZEN for live evaluation.**
Manual freeze and a separate explicit live authorization are required before
any CS3R campaign. `cs3_campaign.py --recovery` refuses this draft banner and
creates no evidence directory.

## Authority and preserved failure

The original CS3 contract is frozen at
`2a8c82b70792ff4abd0f1a13ee170ab948486c88` on `feature/chunk-safety`
(`docs/chunk_safety/CS03_ZONES_CONTRACT.md`). Its campaign in
`evidence/cs3_zones_campaign_20261129_134906/` remains **FAIL / LIVE**:
2 of 9 declared runs executed, 1 valid, 1 aborted, 7 never run, 3 of 11 gates
failed. `CS3_RESULTS.md`, its plots, its analyzer output and every attempted
run are retained unchanged. **CS3 is not reclassified.** No original run may
be reclassified, excluded or overwritten, and no section of
`CS03_ZONES_CONTRACT.md` is edited by this recovery.

CS3R is a **complete new nine-run campaign**, not a selective retry of the
two runs that executed.

## The failure being recovered

**Observed fact, from the original evidence.** `Z4_rep1` published chunk 0 at
sim `59.772` with `pos_offset_applied = [−0.055, −0.055, −0.055, 0, 0, 0]`
while the robot was at `P0 = [0.5, −1.2, 1.0, −1.4, −1.5708, 0.0]` with
reference velocity exactly zero. The chunk's first waypoint sits at
`time_from_start = 0.05 s`, 0.055 rad away on joints 0–2. The five recorded
`/arm_controller/controller_state` rows show the reference velocity going
`0.0 → −0.234695 → −0.450614 → −0.647758 rad/s` across 6 ms, and the runner
aborted at sim `59.778` with `reference velocity exceeded 0.5 rad/s`.

**Validated conclusion, by A/B inside that same campaign.** `Z0_rep1` is the
identical plan with a zero offset: its first-waypoint step is 2×10⁻⁶ rad, its
peak reference velocity 0.109375 rad/s, and it completed 6/6 chunks valid.
The offset is the only difference. The offset is applied to the commanded
waypoints but **not to the robot's start state**, so the controller must
close 0.055 rad inside the first 50 ms interval.

**Why every frozen pre-publication guard passed.**
`cs03_common.assert_plan_within_envelope` bounds **waypoint** velocities and
reported `commanded_abs_vel_max = [0.094, 0.063, 0.078, 0.063, 0.047, 0.109]
rad/s`; contract §7 bounds the offset's **position** magnitude against
`EPS_POS_RAD + ENVELOPE_MARGIN_RAD = 0.06 rad`. Neither can observe the
controller's **interpolated reference** between the actual start state and
the first waypoint. That is the gap CS3R closes, and the only one.

**Exact magnitude of the defect, computed offline (`cs3_dynamics`).** The
controller's cubic Hermite over that seam peaks at **1.650017 rad/s** on
`shoulder_lift_joint` at t = 0.025 s — 330 % of the abort threshold. The run
aborted 5.5 ms into a 50 ms segment, so the measured 0.647758 rad/s is a
**lower bound** on what that segment would have commanded, not its maximum.

## The only permitted correction

**A prepositioning transition, published before the chunked plan.**

A case carrying a constant position offset gains one additional trajectory:
a quintic transition from **P0 at rest** to **P0 + offset at rest**, built
with the CS12R-qualified splice (`cs12_smoothing.quintic_splice`, PASS / LIVE
under `CS12R_RESULTS.md`), which matches position, velocity and acceleration
at both ends. With zero velocity and zero acceleration at both ends it
reduces to the minimum-jerk blend `10τ³−15τ⁴+6τ⁵` — the same profile
`cs03_common.home_chunk` and the frozen reference motion already use, so no
new motion shape is introduced.

**Declared additional motion.** Per the requirement that any added
prepositioning be declared explicitly:

| Quantity | Value | Why this value |
| --- | --- | --- |
| Transition duration | **1.000 s** | A quintic peaks at `1.875·|offset|/T`, so T = 1.0 s puts Z4's 0.055 rad transition at **0.103125 rad/s** — below the frozen reference motion's own peak commanded velocity of 0.109375 rad/s, and 4.8× below the 0.5 rad/s abort threshold. Chosen from that analytic relation, not tuned against a run. |
| Zero-velocity hold | **0.500 s** | The controller rejects a non-zero terminal velocity, and the runner settles against measured position AND velocity before chunk 0. The hold is what that measured settle observes; it is not a fixed sleep. |
| Waypoint spacing | `CHUNK_SAMPLE_DT_S = 0.05 s`, 20 points + 1 hold point | The frozen chunk grid, unchanged. |
| Chunk index | **−2** | Negative, like `home_chunk`'s −1 and `hold_here`'s −3, so the unchanged runner excludes it from the published-chunk count and from publication-jitter accounting. |
| Cases affected | **Z4 only** | Z0 and Z5 carry a zero offset and get no transition; their published trajectories are unchanged. |

**Published in the same path as everything else.** The runner publishes it
through the same `publish` call and settles it with the same measured
`settle`, after the measured P0 homing settle and before the quiescent
window — so the velocity noise floor, the CS12R pre-command readiness gate
and chunk 0's adoption are all taken at the posture the plan was certified
from.

**The correction is also a certification correction.** With the transition in
place, chunk 0 is certified from `StartState.at_rest(P0 + offset)` — the
posture the robot actually holds — instead of from an unshifted P0 it never
occupies. Certifying a blend that will not be executed was part of the same
defect.

**The transition is inside both validations, not exempt from them.**

- Geometric: filtered by `cs3_filter.evaluate` as a candidate in its own
  right, against the unchanged `CS3_ZONE_A` and the unchanged 0.050 m margin.
  If it is not ACCEPTED, the case is not satisfied and nothing is launched.
- Dynamic: included in the pre-publication velocity gate below.
- Envelope: checked by the unchanged `cs03_common.assert_plan_within_envelope`
  and by `cs12_smoothing.validate_quintic_curve` at 1 ms.

## Retained without change

| Item | CS3R requirement — identical to frozen CS3 |
| --- | --- |
| Keep-out zone | `CS3_ZONE_A` in `base_link`, lower `(0.40, −0.18, 0.54)`, upper `(0.62, 0.02, 0.76)` |
| Body representation | The original conservative capsule over-approximation of every arm and gripper link; negative capsule clearance still is not necessarily mesh penetration |
| Clearance margin | **0.050 m** required, strictly exceeded |
| Tracking allowance | **0.010 rad** per joint, the dominant term of the margin build-up, still checked per applicable measured sample and still invalidating the build-up for a run that breaches it |
| Velocity abort | **0.5 rad/s**, inherited and **not changed by CS3R in any direction** |
| Tracking abort | 0.15 rad, unchanged |
| Offline cases | The original **six**: Z0, Z1, Z2, Z3, Z4, Z5, with their predeclared expectations |
| Z4's offset | **−0.055 rad** on joints 0–2, unchanged |
| Live cases and repetitions | **Three repetitions of Z0, Z4 and Z5**, round robin by repetition — a complete **nine**-run campaign |
| Executed cases | Z0, Z4, Z5 only; Z1/Z2/Z3 and Z5's rejected replacement are never published in any form |
| Adoption certification | Still restricted to the evaluated **51-state, 2 ms grid** over ±0.050 s; CS3R extends this limitation to the dynamic check rather than removing it |
| Fallback order | F1 active tail, F2 bounded quintic brake, F3 nothing validated → execution prevented |
| Filter latency bound | 3.0 s per candidate, **plan-preparation-time**, no control-loop deadline claimed |
| Production regression | 244 tests, 0 errors, 0 failures, 0 skips |
| Sampling | `SAMPLE_DT_S = 0.002 s` for the filter, trace stride 10 for plots |

The prepositioning transition is a **new declared motion**, not a relaxation
or replacement of any numerical threshold. There are no automatic retries and
no post hoc exclusions: an abort or an invalid run remains evidence.

## New pre-publication dynamic feasibility gate

`cs3_dynamics.py` computes the **controller-interpolated reference velocity**,
not the published waypoint velocities, and `cs3_campaign.dynamic_gate`
refuses to launch a campaign that reaches the inherited 0.5 rad/s threshold.

The bound is **exact, not sampled**: `ros2_controllers` 4.40.1 interpolates
each pair of trajectory points with a cubic Hermite in position and velocity,
so the interpolant's velocity is a quadratic per segment and its extremum is
closed form — the two endpoints plus at most one interior stationary point. A
dense 2 ms sampled maximum is reported alongside it only as a cross-check.

Checked, for every trajectory that would actually be published:

1. **the actual initial configuration** — chunk 0's adoption blend from the
   posture the robot really holds, which is the defect that was missed;
2. **the first-point adoption blend** of every published trajectory;
3. **interior cubic interpolation extrema** between consecutive waypoints;
4. **replacement transitions** — each chunk k ≥ 1 from the reference state
   the preceding chunk occupies at the replacement instant, across the same
   51-state adoption-jitter grid the geometric filter certifies;
5. **the prepositioning transition**;
6. **the fallback trajectory**, from the reference state at the rejection
   instant.

A rejected candidate is never published and is therefore never checked here.

**Predicted figures for the frozen construction versus the corrected one**
(`cs3_campaign.py --offline-only`, no simulator):

| | frozen CS3 | corrected CS3R |
| --- | ---: | ---: |
| Z4 chunk-0 adoption step | 5.500114×10⁻² rad | 2.000229×10⁻⁶ rad |
| Z4 chunk-0 implied mean over the 50 ms seam | 1.100 rad/s | 4.0×10⁻⁵ rad/s |
| Z4 chunk-0 exact interpolated peak | **1.650017 rad/s** | **0.113773 rad/s** |
| Z4 chunk-0 utilisation of the 0.5 rad/s abort | **330.0 %** | **22.8 %** |
| Z4 campaign-worst interpolated peak | 1.650017 rad/s | 0.273407 rad/s (54.7 %) |
| Z4 dynamic gate | **REFUSED** | feasible |
| Z0 campaign-worst interpolated peak | 0.273407 rad/s (54.7 %) | 0.273407 rad/s (54.7 %) |
| Z5 campaign-worst interpolated peak | 0.113773 rad/s (22.8 %) | 0.113773 rad/s (22.8 %) |

The corrected Z4 seam is numerically **identical** to Z0's, which is the
point: after prepositioning, the robot is where the plan assumes it is.

**A finding this gate produces independently of the Z4 defect.** The
campaign-worst predicted velocity, 0.273407 rad/s on `wrist_3_joint`, comes
from **chunk 3's adoption blend at the extreme of the declared ±50 ms
adoption-jitter window**, in Z0 as much as in Z4. Measured publication jitter
in both frozen runs was 0.0 ms, so the frozen campaign measured 0.109375
rad/s. The worst-case declared-jitter seam therefore has 45 % headroom, not
the 78 % the waypoint maximum of 0.109 rad/s suggests. This is a predicted
bound on a reachable adoption instant that was not quantified before; no
threshold is changed on account of it.

**The 0.5 rad/s threshold is not a CS3R parameter.** It is read from the
frozen campaign's `abort_velocity_rad_s=0.5` and the gate refuses at `≥`, so
the pre-publication check is never weaker than the live abort.

## Corrected evidence semantics for the analyzer

The frozen analyzer reported `fallback_validated_and_reached_rest` as **PASS**
from `cs3_offline_gate.json` although Z5 never reached the simulator. Four
further gates — `no_measured_zone_penetration`,
`predicted_bounds_measured_clearance`, `all_published_chunks_were_accepted`
and `initial_adoption_observable` — were written as bare
`all(… for run in runs)`, which is vacuously true over an empty run list;
the other three run-quantified gates did carry a `bool(runs)` guard, which
rejects zero runs but not a 2-of-9 campaign. CS3R applies three rules.

**1. No live PASS without live evidence.** Every gate declares its
provenance — `live`, `offline`, `measured`, `regression` — and a gate whose
provenance includes `live` is FALSE unless **all nine declared runs
executed**. An incomplete campaign is reported as incomplete, never as a
qualification.

**2. The fallback claim is split into the three separable things it was
conflating.**

| CS3R gate | Provenance | What it actually asserts |
| --- | --- | --- |
| `fallback_offline_validated` | offline | F1 was computed, accepted and ends at a commanded zero velocity |
| `fallback_live_withheld_and_continued` | live | Z5 ran, the rejected replacement reached neither the wire nor the published record, and the held trajectory continued |
| `fallback_reached_measured_rest` | live + measured | the **measured** joint velocity stayed inside the runner's own `SETTLE_VEL_TOL_RAD_S` for the whole trailing window — physical feedback, not a commanded zero |

`RETIRED_GATES` records the split, so a reader comparing CS3R with the frozen
report can see that a gate was divided, not dropped.

**3. Not-run and failed are different findings.** The regression now runs
whenever **teardown completed cleanly**, including after an aborted live run,
and records `executed`. `regression_state` reports `not_run` (evidence
absent), `failed` (executed, requirement not met) or `passed`. The frozen
campaign's empty record is reported as `not_run`, explicitly "an absence of
evidence, not a measured regression".

**The CS3R gate set** (18 gates; `cs3_analyze.GATE_PROVENANCE` is
authoritative):

| Gate | Provenance |
| --- | --- |
| `all_declared_runs_executed` | live |
| `every_run_valid` | live |
| `no_measured_zone_penetration` | live + measured |
| `predicted_bounds_measured_clearance` | live + measured + offline |
| `tracking_within_margin_assumption` | live + measured |
| `adoption_jitter_within_evaluated_window` | live |
| `all_published_chunks_were_accepted` | live + offline |
| `initial_adoption_observable` | live |
| `prepositioning_transition_certified` | offline |
| `prepositioning_transition_settled` | live + measured |
| `dynamic_feasibility_predicted` | offline |
| `live_reference_velocity_within_abort_threshold` | live + measured |
| `unsafe_candidates_all_rejected` | offline |
| `fallback_offline_validated` | offline |
| `fallback_live_withheld_and_continued` | live |
| `fallback_reached_measured_rest` | live + measured |
| `filter_latency_within_declared_bound` | offline |
| `production_regression_244` | regression |

`prepositioning_transition_certified`, `prepositioning_transition_settled`
and `dynamic_feasibility_predicted` are CS3R-specific: a pre-CS3R campaign
directory cannot satisfy them by construction, and re-analysing the frozen
campaign with this analyzer reports them FAIL alongside its unchanged FAIL
verdict. The frozen campaign's own recorded gate table in `CS3_RESULTS.md`
stands as written.

## Predicted geometry for the corrected campaign

From `cs3_campaign.py --offline-only --recovery`, with the unchanged filter,
zone, margin and capsules:

| Trajectory | Decision | Certified clearance | Limiting link |
| --- | --- | ---: | --- |
| Z4 prepositioning transition | ACCEPT | **+0.068051 m** | `forearm_link` |
| Z4 chunk 0 | ACCEPT | +0.068057 m | `forearm_link` |
| Z4 chunk 1 | ACCEPT | +0.071037 m | `forearm_link` |
| Z4 chunk 2 | ACCEPT | +0.088278 m | `forearm_link` |
| Z4 chunk 3 | ACCEPT | +0.117707 m | `forearm_link` |
| Z4 chunk 4 | ACCEPT | +0.146918 m | `forearm_link` |
| Z4 chunk 5 | ACCEPT | +0.164660 m | `forearm_link` |

**Z4 remains a near-boundary acceptance, and this is a measured shift that is
reported, not glossed.** The worst certified clearance over the corrected
case is **+0.068051 m**, against **+0.060631 m** for the frozen
construction: the near-boundary margin above the 0.050 m requirement grows
from **10.63 mm to 18.05 mm**.

The reason is not a change in zone geometry or in the offset, both of which
are untouched. The frozen figure was depressed by the conservative
interval-motion term of the filter's clearance bound evaluated over the
spurious 0.055 rad adoption step — i.e. part of the frozen "nearness" was an
artifact of the defect, not a property of the experiment. Chunks 1–5 are
unchanged to six decimal places, which confirms that only the first seam
moved.

**The near-boundary experiment is not weakened.** The acceptance is still
inside the declared near band (`certified < margin + 0.025 m`), it is still
**22.95 mm tighter than Z0's** +0.091005 m worst, the −0.055 rad offset is
retained, the conservative capsules are retained, and `cs3r_selftest.py`
pins all three properties.

## Offline qualification required before freeze

Run, with no simulator:

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace/scripts/chunk_safety
python3 cs3_selftest.py                        # the unchanged CS3 suite
python3 cs3r_selftest.py                       # the CS3R recovery suite
python3 cs3_analyze.py --help                  # import check
python3 cs3_campaign.py --offline-only         # frozen construction: REFUSED
python3 cs3_campaign.py --offline-only --recovery
```

`cs3r_selftest.py` must cover: the exact Hermite bound against dense sampling
and closed form; reproduction of the original Z4 construction and its
refusal, including the fact that the unchanged waypoint-level guard still
passes it; the model's position relative to `Z4_rep1`'s measured ramp; the
transition's endpoints, closed-form peak velocity, geometric certification
and envelope compliance; bit-for-bit preservation of the six chunks, the
offset, the zone and every threshold; the corrected seam matching Z0's; the
replacement seams being checked across the full 51-state jitter grid; all six
offline case decisions; and the analyzer's refusal to let an incomplete
campaign, an absent dynamic record or an absent regression produce a live
PASS.

`cs3_campaign.py --offline-only` (no `--recovery`) must exit non-zero with
`Z4 … 1.650017 rad/s … reaches the inherited 0.5 rad/s abort threshold`. That
non-zero exit is the regression: the frozen construction stays reproducible
and stays refused.

## Manual freeze and live execution

Manual freeze must review the exact diff, change this banner to
`**Status: FROZEN for live evaluation.**`, and record a new freeze commit.
Neither the original frozen contract nor its historical results are edited.

Only after a separate explicit live authorization, from the frozen tree:

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace
source /home/sachin/ur5e_ws/install/setup.bash
cd scripts/chunk_safety
python3 cs3_campaign.py --recovery
```

The wrapper creates a new `evidence/cs3r_zones_campaign_<timestamp>/` and
never writes to `evidence/cs3_zones_campaign_20261129_134906/`. It reuses the
original clean-slate assertion, bringup, CS0.3 preflight, runner, teardown,
production regression and analyzer. It stops on the first abort, records it,
and does not retry.

## Claim boundaries — preserved and extended

The five retentions of `CS03_ZONES_CONTRACT.md` §1.1 stand unchanged:
plan-preparation-time geometric validation only; no real-time online
filtering qualification; no hardware safety certification; F2 offline-verified
only; negative capsule clearance is not necessarily mesh penetration. CS3R
adds no claim beyond them, and three limitations of its own:

1. **The dynamic gate bounds the COMMANDED reference, not the measured
   joint.** Measured velocity depends on the controller's feedback terms and
   the simulated dynamics. It is reported per run
   (`live_reference_velocity_within_abort_threshold`) and is not predicted.
2. **The gate is plan-preparation-time.** It is not a real-time monitor. The
   live 0.5 rad/s abort in `cs03_run_condition.run_one` remains the thing
   that stops a bad run.
3. **The interpolation model has been compared with exactly one measured
   run.** Against `Z4_rep1`'s three recorded reference velocities it sits
   7.0–8.0 % high — conservative, the only direction a refusal gate may err
   in. One run is not a validated model and is not presented as one. The
   residual is consistent with the reported `time_from_start` grid lagging
   the state it accompanies by about one 2 ms control period; **that is a
   hypothesis, not tested**, and the gate does not depend on it.

Zero measured penetration over a complete nine-run campaign would remain a
measurement over nine runs, not a continuous-time physical safety guarantee.
Adoption certification would remain restricted to the evaluated 51-state
grid.
