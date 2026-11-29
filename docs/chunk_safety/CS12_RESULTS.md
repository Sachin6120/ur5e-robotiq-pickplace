# CS1 + CS2 primary live evaluation — results

**Verdict: FAIL / LIVE.** The frozen 15-attempt M0–M4 campaign ran in Gazebo
Harmonic on 2026-11-29. All attempts and the production regression completed,
but only **10/15 runs** satisfy the frozen validity rules. Five runs have four
observable `reference.time_from_start` resets against five published and
looped-back chunks. Their replacement identity is unverified under the frozen
rule, so **five of the six paired reductions are not evaluable**. No attempt
was retried, no gate or 0.250 s splice was changed, and the failure remains
part of the evidence.

## Identity and evidence

- Branch: `feature/chunk-safety`; frozen campaign commit:
  `1442375fb5ba150d037cbae71d2fc768211f3b29`. The committed
  `CS12_SMOOTHING_CONTRACT.md` begins **“Status: FROZEN for live evaluation.”**
- Primary command: `source /home/sachin/ur5e_ws/install/setup.bash && python3 scripts/chunk_safety/cs12_campaign.py`.
  Manifest start/end: `2026-11-29T10:24:42Z` / `2026-11-29T10:28:53Z`.
- Raw evidence: `evidence/cs12_smoothing_campaign_20261129_112442/`
  (gitignored). It contains the manifest, clean-slate/preflight/teardown logs,
  each run's raw and planned commands, published commands, loopback, controller
  and joint-state CSVs, splice metadata, derived acceleration/jerk CSVs, the
  regression logs, and the original offline analysis. Teardown's orphan census
  is empty. The raw run files and original analysis were not replaced.
- Analysis: `evidence/cs12_smoothing_campaign_20261129_112442/analysis/cs12_results.json`.
  The campaign's `analysis_stdout.log` records the original `FAIL; 10/15 valid
  runs; 1/6 paired reductions pass` result.
- Visual-only first-replacement plots, controller **reference** wrist-3
  acceleration: `analysis/cs12_M1_M2_rep1_first_replacement_reference_acceleration.png`
  and `analysis/cs12_M3_M4_rep1_first_replacement_reference_acceleration.png`
  under that evidence directory. `analysis/plot_supplement.py` and
  `plot_supplement_metadata.json` preserve their construction and source runs.
  The frozen analyzer's own comparison plot is absent because M1 rep 1 is
  invalid. These supplemental plots show an observable replacement in each
  run; they do **not** turn an invalid full run into a valid paired score.
- `analysis/descriptive_four_seam.py` and `descriptive_four_seam.json` preserve
  a separate, nonqualifying calculation for all six pairs. The frozen
  `cs12_results.json` and its validity decisions remain unchanged.

Offline pre-run checks: `cs12_selftest.py` passed 8 tests and
`cs03_selftest.py` passed 170 checks. The self-test's idealized controller-cubic
**predictions** were 24.054 → 1.122 rad/s² for M1/M2 and 28.043 → 6.056
rad/s² for M3/M4. Those are model projections, not measured campaign values.

## Frozen acceptance

| Gate | Observed result | Outcome |
| --- | --- | --- |
| 15 attempts, three per condition | 15 recorded, three per condition, round robin; no abort | PASS |
| Three **valid** repetitions per condition | M0 3, M1 1, M2 2, M3 1, M4 3 | **FAIL** |
| Published, loopback and attributable reset counts | All runs: 1/1 or 5/5 published/on wire. Five runs: only 4/5 observable resets | **FAIL** |
| Six paired worst-seam reference-acceleration reductions ≥50% | 1 evaluable pair passed; five unevaluable | **FAIL** |
| Maximum controller reference/feedback position tracking ≤0.020 rad | 0.005852 rad over all runs | PASS |
| Final measured posture error against common P0+Δ ≤0.010 rad | maximum 2.84×10⁻¹² rad | PASS |
| Planned splice p/v/a boundary residual ≤1e-8 | maximum 1.071×10⁻¹³, from stored coefficients and boundaries | PASS |
| Pad clearance ≥0.10 m | live preflight sweep: minimum 0.490898 m over 656 samples | PASS for preflight; no continuous per-run clearance trace |
| Controller-state coverage ≥95%; maximum sim gap ≤0.010 s | minimum coverage ≥100%; maximum gap 0.005 s | PASS |
| Publication jitter ≤0.050 s | maximum recorded 0.000 s | PASS |
| Per-chunk splice build ≤0.050 s | maximum 0.025618 s; plans built before homing/motion | PASS |
| Production regression | `colcon test` and `colcon test-result --all --verbose`: 244 tests, 0 errors, 0 failures, 0 skipped | PASS |

Preflight reported PASS, no competing command publisher, and a clean slate.
Every run settled at P0 before motion; no runner abort or campaign error was
recorded. The measured 0.490898 m clearance is the preflight sweep result,
not a claim of continuous geometry measurement across all 15 motions.

### All six paired comparisons

The frozen score is each run's maximum absolute controller **reference**
acceleration over all six joints and four windows anchored to observed
replacement resets. An invalid run has no admissible worst-seam score. For
completeness, the table gives the observed four-seam calculation even for
invalid runs; `†` means **descriptive only, not an acceptance result**. In
those cases the chunk-0 reset is missing, so the frozen full-run identity gate
fails despite all four replacement seams being individually observable.

| Pair, repetition | Raw peak (rad/s²) | Smoothed peak (rad/s²) | Four-seam reduction | Frozen gate |
| --- | ---: | ---: | ---: | --- |
| M1/M2, 1 | 21.378† | 1.934 | 90.95%† | N/E — M1 invalid |
| M1/M2, 2 | 21.338 | 1.710† | 91.99%† | N/E — M2 invalid |
| M1/M2, 3 | 21.657† | 1.486 | 93.14%† | N/E — M1 invalid |
| M3/M4, 1 | 24.498 | 6.032 | **75.38%** | PASS |
| M3/M4, 2 | 24.498† | 6.014 | 75.45%† | N/E — M3 invalid |
| M3/M4, 3 | 24.424† | 6.014 | 75.37%† | N/E — M3 invalid |

Thus all six observed four-seam reductions exceed 50% descriptively, but only
one is a qualifying paired result. The original per-seam values for valid
runs are in `analysis/cs12_results.json`; the supplemental values for every
run are in `analysis/descriptive_four_seam.json`.

## Reference, physical motion, and timing

The table separates controller `reference.accelerations` from finite
differences of **measured** `/joint_states` velocity. Both columns are
whole-run peak absolute values across six joints, including invalid runs;
they are descriptive, not substitutes for the reset-anchored acceptance
score. Measured derivatives have a moving artefact floor of 4.004–5.544
rad/s² on M0, so no measured acceleration or jerk limit is inferred.

| Condition | Reference acceleration range (rad/s²) | Measured acceleration estimate range (rad/s²) | Max tracking (rad) | Max reference deviation from paired M0 (rad) |
| --- | ---: | ---: | ---: | ---: |
| M0 | 0.05613–0.05614 | 4.004–5.544 | 0.002008 | 0 |
| M1 | 21.338–21.657 | 14.059–24.357 | 0.005852 | 0.010387 |
| M2 | 1.486–1.934 | 4.253–6.718 | 0.003318 | 0.010345 |
| M3 | 24.424–24.498 | 13.663–23.765 | 0.005774 | 0.010490 |
| M4 | 6.0416 | 10.813–12.286 | 0.004678 | 0.016752 |

All 15 final measured endpoint errors are ≤2.84×10⁻¹² rad against the
common target. Whole-plan preparation took 0.0495–0.1574 s before motion;
the maximum individual splice build took 0.025618 s. The frozen analyzer
attributed 38 sampled adoption events in its 10 valid runs: publication to
reset sample was 1–4 ms in simulation time and 2.12–5.84 ms by monotonic wall
time. These are sample latencies, not exact controller receipt times. The
extra intentional per-seam processing delay was zero; publication jitter was
recorded as zero on the 1 Hz sim-time grid. Trajectory deviation above is a
same-repetition controller-reference comparison with M0 at common motion
time, not physical tracking error.

**Planned versus executed continuity.** The planned quintic splice matches
its p/v/a boundary conditions to at most 1.071×10⁻¹³. The controller executes
cubic interpolation and its own adoption blend. Across the 48 observable
replacement resets in the 12 chunked runs, the largest adjacent controller
reference sample step was 0.000544 rad in position and 0.061646 rad/s in
velocity (sample spacing approximately 1–3 ms). These sampled changes show
that mathematical C1/C2 continuity of the *executed* trajectory is not
established by the planned residual. Missing first markers also prevent
certifying the frozen adoption sequence in five runs.

## Principal blocker and interpretation

**Observed:** M1 reps 1 and 3, M2 rep 2, and M3 reps 2 and 3 each have five
published commands and five loopback messages but only four reset detections.
In each, the first recorded controller-state row is already at
`reference.time_from_start=0` after chunk-0 publication; the four later
replacements have detectable resets with causal wall order. A valid run such
as M1 rep 2 retains a pre-adoption row and detects its chunk-0 reset. The
frozen runner clears the quiescent buffers immediately before its publish
loop (`cs03_run_condition.py`) and does not require a pre-adoption controller
sample in the motion buffer.

**Validated conclusion from preserved data and source audit:** the first
reset marker is unobservable in those five recordings because no pre-reset
row was retained. The data do not establish command loss; on-wire counts
match publication counts. This is an observability failure under the frozen
contract, so the campaign remains **FAIL / LIVE**. No post hoc re-pairing,
rerun, threshold change, or splice tuning was applied.
