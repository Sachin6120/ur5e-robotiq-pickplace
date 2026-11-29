# CS12R initial-adoption observability recovery — live results

**Verdict: PASS / LIVE.** The frozen recovery campaign at
`0f99ad726c9b681fdb7c1660b1a95446328b6094` completed all 15 new
attempts on 2026-11-29. All 15 are valid under the unchanged CS1/CS2
analyzer, all six paired worst-seam controller-reference acceleration
reductions exceed 50%, and the production regression passed 244/244. No
attempt was retried. This is a new campaign; the original CS12 result remains
**FAIL / LIVE**, 10/15 valid, in `CS12_RESULTS.md` and its original evidence.

## Identity and evidence

- Branch: `feature/chunk-safety`. Command: `source /home/sachin/ur5e_ws/install/setup.bash && python3 scripts/chunk_safety/cs12_campaign.py --recovery`.
- Frozen contracts: `CS12_SMOOTHING_CONTRACT.md` and `CS12R_RECOVERY_CONTRACT.md`.
  The only recovery change is the bounded pre-command telemetry readiness and
  initial-reset observation. The smoother, matrix, limits and acceptance
  thresholds were unchanged.
- New raw evidence: `evidence/cs12r_smoothing_campaign_20261129_120756/`.
  `campaign_manifest.json` records the frozen head, 15 attempts in round-robin
  order, UTC start/end `11:07:56`/`11:12:07`, and no campaign error. The
  prelaunch census and final `cleanup_after.json` are empty; teardown was clean.
- Primary result: `analysis/cs12_results.json` and `analysis_stdout.log` in
  that directory. The unchanged analyzer labels the underlying experiment
  `CS1/CS2 PASS`; the campaign manifest identifies this run as **CS12R**.
- Comparison plots: `analysis/cs12_raw_vs_smoothed_acceleration.png`
  (first replacement, wrist-3 reference acceleration),
  `analysis/cs12r_six_pair_reference_acceleration.png` (all six frozen scores),
  and `analysis/cs12r_all_seams_reference_acceleration.png` (all 48
  replacement-seam peaks). `analysis/plot_cs12r_pairs.py` regenerates the
  latter two from the frozen analyzer JSON.
- Original evidence remains at
  `evidence/cs12_smoothing_campaign_20261129_112442/`; its original verdict,
  raw telemetry, analysis and supplemental plots were not modified.

## Frozen acceptance table

All figures below come from the new campaign's `analysis/cs12_results.json`,
the 15 `runs/*/run_record.json` files, `preflight/preflight_report.json`,
and `production_regression.json` unless a more specific path is named.

| Criterion | CS12R observation | Result |
| --- | --- | --- |
| Clean slate, active controllers, exclusive command source, live preflight | Empty prelaunch census; controller waits completed; preflight `PASS` with no failed gates and one controller-state publisher per run | PASS |
| Initial command observability | All 15 runs retained two pre-command controller samples, a positive preceding `reference.time_from_start`, and a sampled first drop after chunk-0 publication; all 15 readiness records say `ready=true` | PASS |
| 15 attempts; three valid per M0–M4; no automatic retry | 15 recorded; M0/M1/M2/M3/M4 each 3 valid; no abort or invalid reason | PASS |
| Every command on wire; reset identity and causal order | M0: 1/1 published/on wire/reset in each run. M1–M4: 5/5/5 in all 12 runs; wall-causal order true for all 63 adoption markers | PASS |
| Controller coverage ≥95%, maximum sim-time sample gap ≤0.010 s | Minimum coverage 100.013%; maximum gap 0.005 s | PASS |
| Publication jitter ≤0.050 s | Maximum recorded 0.001 s | PASS |
| Six paired worst-seam reference-acceleration reductions ≥50% | 92.52%, 93.46%, 93.00%, 75.30%, 76.98%, 75.38% | PASS |
| Maximum reference/feedback position tracking ≤0.020 rad | 0.005912 rad | PASS |
| Live 0.5 rad/s reference and measured velocity aborts; 0.15 rad tracking abort | Recorded maxima: 0.404133 rad/s reference velocity, 0.328420 rad/s measured velocity, 0.005912 rad tracking; no abort | PASS |
| Final **measured** joint posture error against P0+Δ ≤0.010 rad | Maximum 2.8331×10⁻¹² rad | PASS |
| Planned splice p/v/a boundary residual ≤1e-8; per-chunk build ≤0.050 s | Maximum residual 1.071×10⁻¹³; maximum build 0.023702 s; plans prepared before motion | PASS |
| Command envelope, finite path, terminal zero velocity, identical paired raw content | Per-run envelope checks recorded; maximum commanded waypoint velocity 0.260725 rad/s; terminal velocity zero; paired raw waypoints identical after removing only condition labels | PASS |
| No unexpected collision; pad clearance ≥0.10 m under frozen envelope | No object spawned or runner abort. Live **preflight sweep**, 656 samples, minimum clearance 0.490898 m | PASS for preflight envelope; no continuous execution-clearance trace |
| Production regression: 244 tests, zero errors/failures/skips | `colcon test` return 0; `colcon test-result --all --verbose` return 0; 244/0/0/0 | PASS |

The 0.490898 m clearance is a **preflight sweep measurement**, not a
continuous minimum over the 15 motions. The campaign records no separate
execution collision-contact stream, so the no-collision observation is bounded
by the preflight, empty scene and absence of a runtime abort.

## All six paired acceleration reductions

Each comma-separated group gives the four observed replacement-seam peaks
(chunks 1–4) in rad/s². The frozen score is the maximum over those four
windows and all six joints, using sampled controller **reference**
acceleration. The percentage is `100 × (1 − smoothed maximum / raw maximum)`;
it is not an average of seams. Source: `analysis/cs12_results.json`.

| Pair | Raw seam peaks 1–4 | Smoothed seam peaks 1–4 | Raw worst | Smoothed worst | Reduction |
| --- | --- | --- | ---: | ---: | ---: |
| M1/M2 r1 | 20.595, 20.133, 21.601, 20.874 | 1.237, 1.268, 1.486, 1.616 | 21.601 | 1.616 | 92.52% |
| M1/M2 r2 | 20.595, 21.563, 22.717, 21.047 | 1.100, 1.268, 1.486, 1.211 | 22.717 | 1.486 | 93.46% |
| M1/M2 r3 | 20.537, 21.238, 20.933, 21.221 | 1.262, 1.268, 1.486, 1.216 | 21.238 | 1.486 | 93.00% |
| M3/M4 r1 | 18.834, 24.424, 19.037, 22.265 | 6.032, 6.025, 6.012, 5.305 | 24.424 | 6.032 | 75.30% |
| M3/M4 r2 | 18.835, 24.130, 19.037, 26.201 | 6.032, 5.563, 6.014, 5.545 | 26.201 | 6.032 | 76.98% |
| M3/M4 r3 | 18.834, 24.424, 19.037, 24.498 | 6.032, 5.563, 6.014, 5.545 | 24.498 | 6.032 | 75.38% |

## Observation, timing and interpretation

**Observed:** Every `run_record.json.initial_observability` records two fresh
pre-command samples, one controller-state publisher, and the preceding
reference sample. The 15 first resets are visible and causally after chunk 0;
all 63 sampled adoption events have publication-to-reset latency of 1–6 ms
in sim time and 1.55–5.13 ms in monotonic wall time. These are **sample**
latencies, not exact controller receipt times. Whole-plan preparation took
0.0473–0.1537 s before motion; added intentional per-seam delay was zero.

| Condition | Whole-run reference acceleration range (rad/s²) | Finite-difference measured acceleration range (rad/s²) | Maximum tracking (rad) | Maximum controller-reference deviation from paired M0 (rad) |
| --- | ---: | ---: | ---: | ---: |
| M0 | 0.05613–0.05614 | 4.129–4.335 | 0.002027 | 0 |
| M1 | 21.238–22.717 | 13.780–24.184 | 0.005912 | 0.010387 |
| M2 | 1.486–1.616 | 4.012–5.158 | 0.003258 | 0.010345 |
| M3 | 24.424–26.201 | 15.427–22.165 | 0.005759 | 0.010460 |
| M4 | 6.0416 | 10.285–20.237 | 0.004718 | 0.016752 |

The measured acceleration values are finite differences of `/joint_states`
velocity; M0's 4.129–4.335 rad/s² moving artefact floor limits their
interpretation. They are not the frozen reference-acceleration scores.
The planned quintic p/v/a boundaries match within 1.071×10⁻¹³, while the
controller uses cubic interpolation. Across the 48 replacement resets, the
largest adjacent sampled reference change was 0.000660 rad in position and
0.061646 rad/s in velocity. Those samples do not establish continuous-time
executed C1/C2 continuity. The maximum same-repetition reference deviation
from M0 was 0.016752 rad; that is trajectory deviation, not tracking error.

**Validated conclusion within this campaign:** the corrected pre-command
capture made the initial reset observable in all 15 new runs and the frozen
acceptance gates passed. This does not reclassify the original five invalid
runs or erase their missing retained telemetry. No principal blocker remains
for this CS12R campaign. The original CS12 observability failure remains a
preserved result, and continuous execution clearance was not measured.

### Comparison with the preserved CS12 campaign

The earlier figures are from `CS12_RESULTS.md` and
`evidence/cs12_smoothing_campaign_20261129_112442/analysis/cs12_results.json`;
the CS12R figures are from the new analyzer JSON. These are separate live
campaigns; the reported differences are observed variation, with no change
to the frozen smoother or thresholds.

| Metric | Original CS12 | CS12R |
| --- | ---: | ---: |
| Valid attempts | 10/15 | 15/15 |
| Qualifying paired reductions | 1/6 | 6/6 |
| M3/M4 repetition 1 reduction (the original qualifying pair) | 75.38% | 75.30% |
| Maximum reference/feedback tracking error | 0.005852 rad | 0.005912 rad |
| Production regression | 244, zero errors/failures/skips | 244, zero errors/failures/skips |

## Regression and reproduction

`production_regression_test.log`, `production_regression_result.log`, and
`production_regression.json` under the new evidence directory record the
244-entry production rerun: **244 tests, 0 errors, 0 failures, 0 skipped**.
The raw run directories retain planned/raw/published commands, loopback,
controller and joint telemetry, splice metadata and readiness records.
Offline reanalysis uses
`python3 scripts/chunk_safety/cs12_analyze.py --campaign evidence/cs12r_smoothing_campaign_20261129_120756`.
