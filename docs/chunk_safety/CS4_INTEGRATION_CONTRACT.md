# CS4 — integrated physical AI motion validation contract

**Status: FROZEN for live evaluation.**

The final consistency review is complete. Live execution still requires a
separate explicit authorization. This contract does not change the CS12R or
CS3R live verdicts, thresholds, raw evidence, or qualified source files.

## Scope and authority

This is one simulated preparation-time pipeline for synthetic six-joint action
chunks. It reuses the CS12R 0.250 s quintic p/v/a splice, CS3R conservative
capsule filter, `CS3_ZONE_A`, 0.050 m certified clearance margin, 0.010 rad
tracking assumption, 51-state/2 ms adoption grid over ±0.050 s, exact cubic
controller-reference velocity bound, F1 active-tail continuation, and the
qualified CS0.3 launch, preflight, telemetry, and runner. Source authority:
`CS12R_RESULTS.md`, `CS3R_RESULTS.md`, `CS12_SMOOTHING_CONTRACT.md`, and
`CS3R_RECOVERY_CONTRACT.md` in this directory.

No ACT policy, CBF-QP, new zone, real-time optimizer, online filter deadline,
streaming recovery, hardware safety claim, or continuous collision detection
is in scope. The filter and dynamics check are performed on the final
controller-interpolated trajectories at preparation time. The live run uses
the exact accepted waypoint objects and checks their stored hash before each
run; the analyzer compares the published waypoint records against the accepted
decisions. The safety claim is bounded by the existing capsule model and
the declared adoption grid. The 3.0 s per-candidate latency remains a
preparation-time limit. A sampled live reference trace and sampled measured
joint states are distinct from the offline controller model.

## Pipeline and publication invariant

1. Build existing synthetic raw action chunks and, for I1 and I2, apply the
   qualified quintic splice before filtering. I0 retains its raw chunks.
2. Evaluate **final** waypoints and every declared adoption start with
   `cs3_filter.evaluate`. All accepted published trajectories must have
   certified clearance strictly above 0.050 m. The I2 unsafe candidate must
   receive `zone_violation` on its *smoothed* trajectory.
3. Evaluate controller-interpolated reference-velocity extrema for every
   intended published chunk and the F1 continuation with `cs3_dynamics`.
   Every bound must be strictly below 0.5 rad/s. Check the existing command
   envelope and terminal zero velocity before any launch.
4. Expose only the accepted plan to `cs03_run_condition.run_one`. The rejected
   I2 replacement is absent from this plan. A preparation-time decision,
   F1, latency, or dynamic failure prevents simulator launch. A later hash
   mismatch prevents that run's publication and aborts the campaign.
5. During live runs, require the CS12R pre-command readiness and first-reset
   evidence; record the same controller, joint, publication, and loopback
   streams. An invalid or aborted attempt is recorded and stops the campaign;
   no automatic retry or post hoc exclusion is allowed.

The I2 F1 path is independently filtered from the active trajectory's
reference state at the rejection instant. F1 is a continuation of the held
trajectory, not a new publication. Its terminal commanded zero and the
trailing **measured** velocity window are separate acceptance checks. The
measured final joint position must also reach the F1 endpoint within the
runner's existing 0.010 rad goal tolerance; planned terminal position or
velocity alone cannot establish physical rest.

## Frozen candidate design for review

Three repetitions each, round robin by repetition: `I0_rep1`, `I1_rep1`,
`I2_rep1`, then repetitions 2 and 3. Nine attempts total.

| Case | Intended commands | Decision and live purpose |
| --- | --- | --- |
| I0 | Five full-duration CS0.3/CS12R chunks. Existing A2 +0.010 rad position perturbation on chunk 1; unperturbed A1 chunks 0 and 2–4. No splice. | All five accepted; raw discontinuities at the chunk-1 entry and chunk-2 return provide the acceleration reference. |
| I1 | **Identical raw waypoint content** to I0, with CS12R 0.250 s quintic splices on the two affected incoming chunks. Unaffected chunks use the existing A1 points. | All five final smoothed chunks accepted. Pair `I0_repN` with `I1_repN` on worst sampled six-joint controller-reference acceleration in replacement windows. |
| I2 | Existing Z5 safe active chunk 0. Existing Z5 zone-reaching replacement is given the same 0.250 s quintic splice, then filtered. | Publish only active chunk 0; withhold the rejected replacement, validate its F1 active tail separately, and verify continuation to measured rest. |

The original five-chunk CS12R M1 raw plan cannot be used unchanged under the
inherited CS3R dynamic gate: the offline controller model predicts **0.573407
rad/s** at the chunk-3 jitter extreme, above **0.5 rad/s**. The I0/I1 matrix
uses the existing A2 perturbation once and existing A1 resampling thereafter,
preserving the six-second target and all numerical thresholds. This is an
experiment construction choice, not a threshold adjustment. The two paired
raw inputs are checked for waypoint equality after removing condition labels.
There is **one deliberately introduced 0.010 rad perturbation**, on chunk 1.
Its entry and return create two affected replacement seams. CS12R used the
broader alternating odd-chunk perturbation across repeated replacements; CS4
does not claim to repeat that full discontinuity pattern.

## Offline predictions, not live measurements

Source: `python3 scripts/chunk_safety/cs4_campaign.py --offline-only` and
`python3 scripts/chunk_safety/cs4_selftest.py` on this DRAFT tree. Values are
model predictions; repetition-specific controller and measured-state values
must come from the future nine-run evidence directory.

| Case | Accepted minimum certified clearance (m) | Worst modeled reference velocity (rad/s) | Worst modeled replacement-window reference acceleration (rad/s²) |
| --- | ---: | ---: | ---: |
| I0 | 0.091004581 | 0.423439817 | 24.174816 |
| I1 | 0.091004581 | 0.273406519 | 1.157320 |
| I2 accepted active + F1 | 0.091004581 | 0.113772955 | not a paired acceleration case |

The I0→I1 modeled worst-seam reduction is **95.21%** at nominal adoption;
the table's velocity bounds cover the full declared adoption grid. I2's final smoothed
unsafe replacement certifies **−0.095963096 m** and is rejected specifically
for `zone_violation`; the independently validated F1 tail certifies
**+0.094521770 m**. The rejected negative clearance is evidence of rejection
and is **never** included in an accepted-trajectory versus measured-execution
clearance comparison. The unsafe candidate lies outside the narrow accepted
publication envelope by design; only accepted commands receive that envelope
gate. No unsafe trajectory is executed as a raw baseline.

## Live acceptance gates and evidence semantics

The analyzer must return PASS only when all of these hold:

- 9/9 declared runs exist and are valid; all intended accepted publications
  appear on wire with matching waypoints, observable causal resets, at least
  95% controller-state coverage, at most 0.010 s sample gap, and publication
  jitter within the evaluated ±0.050 s window.
- Each of the three same-repetition I0/I1 pairs has at least **50%** reduction
  in the worst replacement-window, six-joint **sampled controller-reference**
  acceleration. For every I0 and I1 run the analyzer uses the same four
  windows, **−0.020 to +0.300 s** relative to each observed replacement
  reset (chunks 1–4). Offline cubic predictions do not substitute for this score.
- Zero detected measured zone-penetration samples; minimum **measured**
  clearance strictly above **0.050 m**; each run's accepted-trajectory
  certified bound no greater than its corresponding measured minimum. I2's
  rejected negative bound is excluded from this comparison.
- Sampled controller-reference velocity strictly below **0.5 rad/s** and
  applicable measured/reference tracking error at most **0.010 rad**.
- Three unsafe I2 replacements withheld from both published-command and
  loopback records; three independently validated F1 continuations reach
  **measured** rest: final measured joint position within the existing
  **0.010 rad** goal tolerance of the F1 endpoint, and measured joint velocity
  within the existing **0.001 rad/s** settle tolerance throughout the
  trailing **1.5 s** window.
- Production regression: **244 tests, zero errors, failures, and skips**.

The analyzer reports incomplete campaigns as FAIL, never as an empty-set
PASS. Reference velocity, tracking, and zone clearance are sampled live
observations. The 0.050 m margin is valid only while the 0.010 rad tracking
assumption holds. Measured penetration detection is sample-limited; it is not
a claim about every instant between samples. F2 remains offline-only and is
not exercised in this matrix.

## Offline review and manual live procedure

Offline qualification commands remain available after freeze:

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace
python3 scripts/chunk_safety/cs4_selftest.py
python3 scripts/chunk_safety/cs4_campaign.py --offline-only
python3 scripts/chunk_safety/cs12r_selftest.py
python3 scripts/chunk_safety/cs3r_selftest.py
colcon test --base-paths /home/sachin/ur5e_ws/src
colcon test-result --all --verbose
```

Manual staging, if approved later, should name only the new CS4 files:

```bash
git add docs/chunk_safety/CS4_INTEGRATION_CONTRACT.md \
  scripts/chunk_safety/cs4_integration.py \
  scripts/chunk_safety/cs4_campaign.py \
  scripts/chunk_safety/cs4_analyze.py \
  scripts/chunk_safety/cs4_selftest.py
```

This review freezes the contract in the working tree. A future, separately
authorized commit can record the frozen source identity. Separate live
authorization is required before the complete campaign. Exact live command
from a frozen tree:

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace
source /home/sachin/ur5e_ws/install/setup.bash
python3 scripts/chunk_safety/cs4_campaign.py
```

The wrapper creates a new gitignored `evidence/cs4_integrated_campaign_*`
directory. Preserve all preceding evidence and verdicts. A future results
report must cite that new directory and distinguish offline predictions from
sampled controller references and measured joint motion.
