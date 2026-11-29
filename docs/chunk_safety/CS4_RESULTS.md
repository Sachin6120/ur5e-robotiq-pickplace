# CS4 integrated motion qualification — preserved prelaunch result

**Verdict: FAIL / INCOMPLETE.** The explicitly authorized frozen campaign at
HEAD `382a2e51946a5c9c629694af0a61a93d2d684bf6` stopped before simulator
launch. No I0, I1, or I2 live run occurred. The preserved analyzer reports
**FAIL, 1/10 gates**: the production regression passed, while all nine gates
requiring live runs or measured motion lack evidence. This is a failed
qualification attempt, not a measured failure of the CS4 motion, smoothing,
zone, or fallback behavior.

## Identity, sequence, and evidence classification

- Branch: `feature/chunk-safety`; frozen contract:
  `docs/chunk_safety/CS4_INTEGRATION_CONTRACT.md`.
- Raw campaign: `evidence/cs4_integrated_campaign_20261129_173657/`
  (local, gitignored). Its `campaign_manifest.json` records start
  `2026-11-29T16:36:57Z`, finish `16:43:02Z`, the frozen HEAD, the nine
  declared runs, `runs=[]`, and the prelaunch error.
- **Observed this attempt:** `cs4_offline_gate.json` was written; the CS4
  selftest passed; the CS12R selftest passed (one declared skip); the CS3R
  selftest failed one of 36 tests (one declared skip); no simulator launch or
  preflight followed. `cleanup_before.json` and `cleanup_after.json` are both
  `{}`. No run-record or live telemetry file exists.
- **Observed regression:** `production_regression.json`,
  `production_regression_test.log`, and `production_regression_result.log`
  record `colcon test` return 0, result return 0, **244 tests, 0 errors,
  0 failures, 0 skipped** after clean teardown.
- **Offline model and decisions:** `cs4_offline_gate.json` is preparation
  evidence, not nine live measurements. The plots below use it and visibly
  mark absent live data.
- **Analyzer:** `analysis/cs4_results.json` records `verdict=FAIL`,
  `complete=false`, three paired reductions `null`, and zero analyzed runs.
  A false live gate here means *unproven because no run occurred*; it does not
  record a penetrating or unstable robot trajectory.

The earlier CS12/CS12R, CS3/CS3R, and CS0.3 results and their failed verdicts
remain unchanged. This attempt neither reclassifies nor reruns them.

## Principal blocker

`cs3r_selftest.log` records one failure in
`OriginalZ4FailureRegressionTests.test_the_campaign_dynamic_gate_refuses_the_frozen_construction`:
the test expected the historical Z0 offline filter gate to pass, but that
gate reported `Z0: filter latency 5.327 s exceeds the declared 3.0 s bound`
and then `expectation 'all_accepted' not met` despite six `accepted=True`
decisions. The 5.327 s is this attempt's observed processing latency. The
reason it exceeded earlier measured values is **unverified**. Per the frozen
no-retry and no-threshold-relaxation rules, the campaign stopped there; no
engineering change, retry, simulator launch, or altered verdict followed.

## Frozen acceptance gates and provenance

Source: `analysis/cs4_results.json` → `gates`, interpreted with the frozen
contract. The per-gate results below preserve the analyzer's exact booleans.

| Gate | Provenance required | Result in this attempt | Evidence |
| --- | --- | --- | --- |
| `nine_valid_runs` | live manifest, run records, publication/loopback and telemetry | **FAIL — unproven** | 0/9 runs; manifest error before launch |
| `three_paired_acceleration_reductions` | live sampled controller-reference acceleration in four common windows per I0/I1 pair | **FAIL — unproven** | 0/3 pairs; all reductions `null` |
| `no_measured_zone_penetration` | measured joint samples plus capsule geometry | **FAIL — unproven** | No measured samples; zero detected penetration cannot be claimed |
| `measured_clearance_above_050_m` | measured joint samples plus capsule geometry | **FAIL — unproven** | No measured clearance |
| `accepted_bound_vs_measured_only` | offline accepted bounds and measured clearance | **FAIL — unproven** | Offline bounds exist; no measured comparison; rejected I2 candidate excluded |
| `reference_velocity_below_05_rad_s` | sampled live controller reference | **FAIL — unproven** | No controller trace |
| `tracking_at_most_0010_rad` | live reference and measured joint positions | **FAIL — unproven** | No tracking samples |
| `three_unsafe_replacements_withheld` | offline rejection plus published-command and loopback records | **FAIL — unproven** | Offline I2 rejection exists; no live publication/loopback record |
| `three_validated_continuations_to_measured_rest` | offline F1 validation, live execution and measured 1.5 s rest window | **FAIL — unproven** | Offline F1 validated; no measured endpoint or rest window |
| `production_regression_244` | production regression | **PASS** | 244/244; zero errors, failures, skips |

The additional frozen validity requirements—matching waypoint publications,
causal resets, at least 95% controller coverage, at most 0.010 s sample gap,
publication jitter within ±0.050 s, and F1 measured endpoint within
0.010 rad plus 1.5 s trailing velocity within 0.001 rad/s—also have no live
evidence. None is silently treated as passed.

## Nine-run quantitative result

The manifest declares round-robin I0, I1, I2 × three repetitions. **Every
row is unexecuted; measured quantities are unavailable**, rather than zero.

| Declared run | Executed / valid | Published / loopback | Peak sampled reference acceleration | Measured minimum clearance | Peak sampled reference velocity | Peak tracking error | F1 measured rest |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `I0_rep1` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I1_rep1` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I2_rep1` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I0_rep2` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I1_rep2` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I2_rep2` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I0_rep3` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I1_rep3` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| `I2_rep3` | no / N/A | N/A | N/A | N/A | N/A | N/A | N/A |

## Offline prediction versus measured performance

Values below are read from this attempt's `cs4_offline_gate.json`; repetition
specific live columns are empty because no run occurred. The nominal I0→I1
worst-seam model reduction is **95.21%**; no paired measured reduction is
available. The 0.050 m and 0.5 rad/s gates are unchanged.

| Case | Predicted accepted minimum certified clearance (m) | Worst modeled reference velocity (rad/s) | Worst modeled replacement-window acceleration (rad/s²) | Live measured result |
| --- | ---: | ---: | ---: | --- |
| I0 | 0.091004581 | 0.423439817 | 24.174816 | unavailable |
| I1 | 0.091004581 | 0.273406519 | 1.157320 | unavailable |
| I2 accepted active + F1 | 0.091004581 | 0.113772955 | not a paired case | unavailable |

**Unsafe replacement and fallback, offline only.** I2's final smoothed
replacement has certified clearance **−0.095963096 m** and is rejected for
`zone_violation`. The accepted active chunk certifies **+0.091004581 m**;
the independently validated F1 tail certifies **+0.094521770 m** and its
terminal commanded velocity is zero on all six joints. The rejected negative
clearance is not part of the accepted-motion clearance bound. There are no
published-command or loopback records proving withholding, and no measured
F1 endpoint or rest window.

## Evidence plots

These are curated **offline-only** figures from this attempt's gate record.
They do not substitute for the missing live plots or scores.

- [Raw versus smoothed acceleration](plots/cs4_raw_vs_smoothed_acceleration.png): four replacement-window model peaks for I0 and I1.
- [Three paired reduction comparison](plots/cs4_three_paired_reductions.png): the frozen 50% threshold, 95.21% offline prediction, and all three missing live pairs.
- [Accepted trajectory clearance](plots/cs4_accepted_trajectory_clearance.png): I0/I1 accepted chunk bounds, I2 active and F1 bounds, and the unchanged 0.050 m margin; no measured trace exists.
- [Unsafe replacement and F1](plots/cs4_unsafe_replacement_and_f1.png): accepted active, rejected smoothed replacement, and offline validated F1 bounds; no live withholding or measured rest is asserted.

## Manual staging

No files were staged, committed, pushed, or sent remotely. If reviewed and
approved for a later manual commit, stage only these new closeout artifacts:

```bash
git add docs/chunk_safety/CS4_RESULTS.md \
  docs/chunk_safety/PROJECT_STATUS.md \
  docs/chunk_safety/plots/cs4_raw_vs_smoothed_acceleration.png \
  docs/chunk_safety/plots/cs4_three_paired_reductions.png \
  docs/chunk_safety/plots/cs4_accepted_trajectory_clearance.png \
  docs/chunk_safety/plots/cs4_unsafe_replacement_and_f1.png
```

Do not stage the gitignored raw evidence directory or change the preserved
CS4 contract, gates, constants, runner, or earlier result files as part of
this failed attempt.
