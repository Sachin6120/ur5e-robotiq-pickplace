# CS4R final integrated live qualification

**Verdict: PASS / LIVE.** The single authorized recovery command completed at frozen
HEAD `3ddb7e85e1307e5ecd23b8c037b44fedd9a96f10` on
`feature/chunk-safety`. The analyzer reports **10/10 gates PASS**, with nine
valid runs in the declared I0, I1, I2 round-robin order. No automatic retry,
threshold relaxation, or further optimization occurred.

## Identity, sequence, and evidence classification

- Frozen authority: `CS4_INTEGRATION_CONTRACT.md` plus
  `CS4R_RECOVERY_CONTRACT.md` (`FROZEN for live evaluation`). The command was
  `source /home/sachin/ur5e_ws/install/setup.bash && python3
  scripts/chunk_safety/cs4_campaign.py --recovery`.
- **Live measured evidence:** `evidence/cs4r_integrated_campaign_20261129_230043/`
  (local, gitignored). `campaign_manifest.json` records the exact HEAD,
  2026-11-29 22:01:03–22:07:48 UTC, nine ordered run records, and no error.
  Each run has controller-state, joint-state, published-command, and loopback
  evidence. `analysis/cs4_results.json` is the machine-readable gate verdict.
- **Offline preparation evidence from this attempt:** `cs4_offline_gate.json`
  and `candidate_diagnostics.json` in the same directory. These establish
  decisions, model predictions, per-candidate timings, and the accepted plan;
  they are not live measurements. The 13 completed candidate records were
  persisted before live execution. No preparation failure occurred.
- **Forced-failure persistence check:** this attempt's `cs4_selftest.log`
  records a pass; the test in `scripts/chunk_safety/cs4_selftest.py` injects a
  timing-gate failure and asserts that candidate-level diagnostics exist on
  disk before the exception reaches the caller. This validates failure-path
  behavior without inventing a failure in this live attempt.
- **Prior diagnostic evidence:** `CS4R3_OPTIMIZATION_RESULTS.md` and its
  `results/cs4r3_paired_benchmark_20261129_221509.json` are separate offline
  measurements. The original CS4 **FAIL / INCOMPLETE** verdict and all failed
  CS4R.2/CS4R.3 diagnostic invocations remain preserved and unchanged.

All three campaign selftests passed: CS4 (`cs4_selftest.log`), CS12R
(`cs12r_selftest.log`, one declared skip), and CS3R (`cs3r_selftest.log`, 36
tests, one declared skip). The inherited CS3 selftest also passed at the
same frozen HEAD in the pre-live offline record
`results/cs4r3_final_selftests_20261129_221658.json` and its named log; the
live runner's frozen suite list contains the three campaign suites above.
The prelaunch census was empty, clean-slate and controller readiness passed,
and CS0.3 preflight passed. `cleanup_after.json` is `{}`; an independent
post-run process census found no simulator children. The post-teardown
production regression returned **244 tests, 0 errors, 0 failures, 0 skipped**
(`production_regression.json` and both regression logs).

## Frozen acceptance gates and provenance

All ten booleans below are exactly those in `analysis/cs4_results.json`.
The additional preparation and validity gates are drawn from the named
candidate, run, selftest, and manifest records rather than inferred from the
overall verdict.

| Gate | Result | Provenance and decisive observation |
| --- | --- | --- |
| `nine_valid_runs` | **PASS** | Manifest and nine `runs/*/run_record.json`; 9/9 valid, no abort or invalid reason, accepted publication = loopback = causal reset in every run. |
| `three_paired_acceleration_reductions` | **PASS** | Controller reference acceleration in four −0.020 to +0.300 s replacement windows per I0/I1 run; same-repetition reductions **93.995%, 94.289%, 93.563%**, each ≥50%. |
| `no_measured_zone_penetration` | **PASS** | Measured joint samples evaluated with the frozen capsule geometry: **0** detected samples across nine runs. |
| `measured_clearance_above_050_m` | **PASS** | Lowest measured clearance **0.091004910 m** >0.050 m. |
| `accepted_bound_vs_measured_only` | **PASS** | Accepted certified minimum **0.091004581 m** ≤ measured minimum in every run; rejected I2 proposal excluded. |
| `reference_velocity_below_05_rad_s` | **PASS** | Largest sampled controller-reference velocity **0.354184 rad/s** <0.5. |
| `tracking_at_most_0010_rad` | **PASS** | Largest analyzer-paired measured/reference error **0.005001 rad** ≤0.010; zero allowance exceedances. |
| `three_unsafe_replacements_withheld` | **PASS** | I2's offline `zone_violation` rejection plus exactly 1 active publication and 1 matching loopback in each of three I2 runs; no rejected command on either stream. |
| `three_validated_continuations_to_measured_rest` | **PASS** | Offline F1 validation, three matching active-tail publications, and three measured endpoints/rest windows; details below. |
| `production_regression_244` | **PASS** | Clean teardown followed by `colcon test` and `colcon test-result`: 244/244, zero errors, failures, skips. |

**Preparation and run validity:** all 13 candidate wall latencies were ≤3.0 s;
the maximum was **1.285376493 s** (`I0` candidate 4, A1) in
`candidate_diagnostics.json`. Every run had ≥95% controller coverage (minimum
approximately **100.0%** by the analyzer's sample-count estimator), maximum
sim-time sample gap **0.006 s** ≤0.010 s, and publication jitter **0.000 s**
within ±0.050 s. I0/I1 each published five accepted chunks and observed five
causal resets; I2 each published only the accepted active chunk and observed
one causal reset. The exact waypoint identity and chronological loopback
checks are in `cs4_analyze.py` and each run's raw streams.

## Nine-run quantitative results

Source: this attempt's `analysis/cs4_results.json`. Acceleration is the worst
sampled six-joint controller-reference value over four replacement windows;
I2 has no paired replacement-window score. Every measured clearance minimum
is above the same **0.091004581 m** accepted certified minimum. All nine rows
have zero detected measured penetration and valid publication/loopback/reset
identity.

| Run | Published / wire / resets | Peak reference acceleration (rad/s²) | Measured minimum clearance (m) | Peak reference velocity (rad/s) | Peak tracking error (rad) | F1 measured rest |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| I0 rep 1 | 5 / 5 / 5 | 22.965735 | 0.091004910 | 0.354184 | 0.005001 | N/A |
| I1 rep 1 | 5 / 5 / 5 | 1.379057 | 0.091004910 | 0.127307 | 0.002281 | N/A |
| I2 rep 1 | 1 / 1 / 1 | N/A | 0.091004910 | 0.113693 | 0.001839 | PASS |
| I0 rep 2 | 5 / 5 / 5 | 22.203663 | 0.091004910 | 0.321549 | 0.004483 | N/A |
| I1 rep 2 | 5 / 5 / 5 | 1.268062 | 0.091004910 | 0.127307 | 0.002242 | N/A |
| I2 rep 2 | 1 / 1 / 1 | N/A | 0.091004910 | 0.113693 | 0.001838 | PASS |
| I0 rep 3 | 5 / 5 / 5 | 20.880883 | 0.091004910 | 0.335572 | 0.004702 | N/A |
| I1 rep 3 | 5 / 5 / 5 | 1.344140 | 0.091004910 | 0.127307 | 0.002235 | N/A |
| I2 rep 3 | 1 / 1 / 1 | N/A | 0.091004910 | 0.113693 | 0.001838 | PASS |

| Paired repetition | I0 worst acceleration (rad/s²) | I1 worst acceleration (rad/s²) | Measured reduction | Gate |
| --- | ---: | ---: | ---: | --- |
| 1 | 22.965735 | 1.379057 | 93.995% | PASS |
| 2 | 22.203663 | 1.268062 | 94.289% | PASS |
| 3 | 20.880883 | 1.344140 | 93.563% | PASS |

## Unsafe command and F1 continuation

This attempt's `cs4_offline_gate.json` records accepted I2 active certified
clearance **+0.091004581 m**, rejected smoothed replacement **−0.095963096 m**
with reason `zone_violation`, and independently validated F1 active-tail
clearance **+0.094521770 m** with six zero terminal commanded velocities.
The rejected negative bound is a proposal result and is never treated as
executed clearance. Each live I2 run's published-command and loopback files
contain the active chunk only; F1 is its validated remaining tail, which
measured joint telemetry follows to the endpoint. For each of the three
**751-sample trailing 1.5 s** windows, maximum
measured joint velocity was **1.095×10⁻¹³ rad/s** against the 0.001 rad/s
rest tolerance; maximum final measured position error was
**2.545×10⁻¹² rad** against 0.010 rad. These are sampled simulation results.

## Predicted versus measured performance

The frozen contract's values are nominal offline model predictions or
conservative grid bounds. The live ranges below are from the nine-run
analyzer, and the reference-acceleration comparison uses sampled windows.

| Case | Offline predicted worst seam acceleration (rad/s²) | Live worst seam acceleration range (rad/s²) | Offline worst modeled reference velocity (rad/s) | Live peak reference velocity range (rad/s) |
| --- | ---: | ---: | ---: | ---: |
| I0 | 24.174816 | 20.880883–22.965735 | 0.423440 | 0.321549–0.354184 |
| I1 | 1.157320 | 1.268062–1.379057 | 0.273407 | 0.127307 |
| I2 active + F1 | N/A | N/A | 0.113773 | 0.113693 |

The nominal offline I0→I1 reduction was **95.2127%**; the three measured
reductions were **93.563–94.289%**. The offline accepted certified minimum
was **0.091004581 m** in all cases; the live measured minimum was
**0.091004910 m**. The I1 sampled acceleration exceeded its nominal modeled
value, while all measured pair reductions remained above the frozen 50% gate.

## Optimization performance and remaining limits

The preserved *offline* paired benchmark measured I1 original wall-time
median/p95/max **1.560/3.552/4.121 s** (25 samples) and optimized
**0.964/1.267/2.382 s** (25 samples), with **1.538×** median paired speedup.
For the unsafe I2 candidate, original was **1.534/1.821/1.821 s** and
optimized **0.768/0.890/0.890 s** (five samples per variant), with **1.998×**
median paired speedup. These are prior offline A/B data, not measurements
from this simulator campaign. In the live campaign's preparation, I1's five
optimized candidates took **0.594–1.199 s**, the unsafe I2 candidate took
**1.120 s**, and the maximum over all 13 candidates was **1.285 s**. The
3.0 s official gate passed; the approximately 1.0 s engineering target was
exceeded by several live candidates. The historical CS4 5.327 s excursion
and CS4R.2 I1 latency cause remain unconfirmed; no blocker remains for this
declared qualification.

The evidence supports this nine-run Gazebo scenario and sampled telemetry.
Zero detected penetration does not establish continuous-time collision
freedom or hardware safety. No unsupported roll/pitch or multi-object scope
is inferred.

## Plots and reproduction

The figures are generated from this attempt's raw telemetry and JSON using
`results/cs4r_plot_source.py`; the script asserts the plotted acceleration
and clearance extrema against the frozen analyzer. The optimization figure
also reads the separately preserved CS4R.3 paired benchmark.

- [Measured acceleration windows](plots/cs4r_measured_acceleration_windows.png)
- [Three paired reductions](plots/cs4r_paired_reductions.png)
- [Accepted-trajectory measured clearance](plots/cs4r_accepted_trajectory_clearance.png)
- [Unsafe replacement and measured F1 rest](plots/cs4r_unsafe_replacement_and_f1.png)
- [Optimization performance comparison](plots/cs4r_optimization_performance.png)

```bash
python3 docs/chunk_safety/results/cs4r_plot_source.py \
  evidence/cs4r_integrated_campaign_20261129_230043
```

## Manual staging

No file was staged, committed, pushed, or sent remotely. After review, the
explicit manual staging command for this closeout is:

```bash
git add docs/chunk_safety/CS4R_RESULTS.md \
  docs/chunk_safety/PROJECT_STATUS.md \
  docs/chunk_safety/results/cs4r_plot_source.py \
  docs/chunk_safety/plots/cs4r_measured_acceleration_windows.png \
  docs/chunk_safety/plots/cs4r_paired_reductions.png \
  docs/chunk_safety/plots/cs4r_accepted_trajectory_clearance.png \
  docs/chunk_safety/plots/cs4r_unsafe_replacement_and_f1.png \
  docs/chunk_safety/plots/cs4r_optimization_performance.png
```

The local `evidence/` archive, original failed campaigns, earlier reports,
contracts, thresholds, runtime code, and preexisting untracked scripts were
not changed by this closeout.
