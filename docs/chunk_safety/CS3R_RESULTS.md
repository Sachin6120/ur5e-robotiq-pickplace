# CS3R virtual safety-zone recovery — live qualification results

**Verdict: PASS / LIVE for the frozen CS3R contract and the tested nine-run
matrix.** All 9 declared runs executed and were valid; all 18 CS3R acceptance
gates passed. The recovery adds Z4 prepositioning and a pre-publication dynamic
feasibility gate while retaining the CS3 zone, 0.050 m margin, 0.010 rad
tracking allowance, and 0.5 rad/s live reference-velocity abort. This is a
new qualification, not a reclassification of original **CS3 FAIL / LIVE**.
The original report, plots, and raw campaign remain preserved.

## Identity and evidence

- Branch `feature/chunk-safety`; frozen campaign HEAD
  `5317818c9b40b97efea30cb44fc31b11e909548a`.
- Frozen contract: `CS3R_RECOVERY_CONTRACT.md`. Campaign manifest:
  `evidence/cs3r_zones_campaign_20261129_151955/campaign_manifest.json`;
  UTC start `2026-11-29T14:19:55Z`, finish `14:27:59Z`. The live campaign
  reportedly exited 0; the preserved manifest records nine non-aborted runs.
- Primary analyzer: `evidence/cs3r_zones_campaign_20261129_151955/analysis/cs3_results.json`
  (`verdict=PASS`, `completeness.complete=true`, 18 true gates). The report
  below checks that result against per-run `run_record.json`, controller and
  joint CSVs, published-command and loopback records, offline and dynamic
  gate JSON, and `production_regression.json` in the same evidence directory.
- Preflight verdict `PASS` in `preflight/preflight_report.json`; clean
  post-teardown census `{}` in `cleanup_after.json`. The production regression
  returned 0 for both test and result commands.
- Original CS3 failure: `CS3_RESULTS.md` and
  `evidence/cs3_zones_campaign_20261129_134906/` (**FAIL / LIVE**, 2/9 runs,
  3/11 gates failed). No historical result is changed here.

All paths in this report are relative to the repository root unless otherwise
noted. The raw evidence is local and gitignored; the three final plots below
are the curated visual subset.

## Eighteen acceptance gates

This table transcribes `analysis/cs3_results.json` → `gates` and
`gate_detail`. Provenance is the analyzer's declared provenance, not an
inference from the gate name. Every listed result is **PASS**.

| # | Gate | Provenance | Result | Evidence or scope of check |
| ---: | --- | --- | --- | --- |
| 1 | `all_declared_runs_executed` | live | PASS | 9 declared, 9 executed, 0 missing or aborted |
| 2 | `every_run_valid` | live | PASS | All nine per-run records have `aborted=false` and no invalid reasons |
| 3 | `no_measured_zone_penetration` | live + measured | PASS | 0 penetrating samples, 0.000000 m maximum depth in every run |
| 4 | `predicted_bounds_measured_clearance` | live + measured + offline | PASS | Analyzer compares measured minimum against the per-case minimum over all candidates; for Z5 this includes the rejected replacement, so the accepted-chunk comparison is checked separately below |
| 5 | `tracking_within_margin_assumption` | live + measured | PASS | Maximum tracking error 0.0024153 rad; 0 samples above 0.010 rad allowance |
| 6 | `adoption_jitter_within_evaluated_window` | live | PASS | Maximum recorded publication jitter 0.0 ms across all runs, inside evaluated ±50 ms grid |
| 7 | `all_published_chunks_were_accepted` | live + offline | PASS | Z0/Z4: six accepted chunks published and seen on wire each; Z5: only accepted chunk 0 published and seen |
| 8 | `initial_adoption_observable` | live | PASS | Initial reset observed in all nine runs |
| 9 | `prepositioning_transition_certified` | offline | PASS | Z4 transition accepted with +0.06805087 m certified clearance |
| 10 | `prepositioning_transition_settled` | live + measured | PASS | All three Z4 transitions settled by measured position and velocity before chunk 0 |
| 11 | `dynamic_feasibility_predicted` | offline | PASS | Exact modeled worst 0.27340652 rad/s below inherited 0.5 rad/s abort |
| 12 | `live_reference_velocity_within_abort_threshold` | live + measured | PASS | Largest recorded controller-reference peak 0.11369262 rad/s |
| 13 | `unsafe_candidates_all_rejected` | offline | PASS | Analyzer checks Z1, Z2 and Z3 rejection; Z5 replacement rejection is separately present in its offline decision record |
| 14 | `fallback_offline_validated` | offline | PASS | Z5 F1 active tail accepted, +0.09452177 m certified clearance, commanded rest at end |
| 15 | `fallback_live_withheld_and_continued` | live | PASS | In each Z5 repetition, rejected replacement absent from published commands and loopback; accepted trajectory continued |
| 16 | `fallback_reached_measured_rest` | live + measured | PASS | Each Z5 trailing 1.5 s window has 751 feedback samples within 0.001 rad/s |
| 17 | `filter_latency_within_declared_bound` | offline | PASS | Worst candidate processing 1.462883 s < 3.0 s preparation-time bound |
| 18 | `production_regression_244` | regression | PASS | 244 tests, 0 errors, 0 failures, 0 skipped |

The old CS3 gate `fallback_validated_and_reached_rest` is retired and split
into gates 14–16, as recorded under `retired_gates` in the analyzer. This
prevents an offline F1 check alone from claiming measured rest.

## Nine live runs

The table follows the manifest's round-robin order. `Pub/wire` is accepted
chunks published / chunks observed on the loopback. The reference peak is
from measured controller-state reference samples; the tracking error is
measured joint versus reference. Every row has zero penetration samples and
zero maximum penetration depth. Source: each `runs/<run>/` directory plus
`analysis/cs3_results.json` → `runs`.

| Run | Valid | Pub/wire | Minimum measured clearance (m) | Peak controller-reference velocity (rad/s) | Maximum tracking error (rad) | Penetration samples / max depth (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `Z0_rep1` | yes | 6/6 | 0.09100491 | 0.109375 | 0.0024060 | 0 / 0.000000 |
| `Z4_rep1` | yes | 6/6 | 0.06805751 | 0.109375 | 0.0024050 | 0 / 0.000000 |
| `Z5_rep1` | yes | 1/1 | 0.09100491 | 0.113693 | 0.0020419 | 0 / 0.000000 |
| `Z0_rep2` | yes | 6/6 | 0.09100491 | 0.109375 | 0.0024072 | 0 / 0.000000 |
| `Z4_rep2` | yes | 6/6 | 0.06805751 | 0.112577 | 0.0024153 | 0 / 0.000000 |
| `Z5_rep2` | yes | 1/1 | 0.09100491 | 0.113693 | 0.0020439 | 0 / 0.000000 |
| `Z0_rep3` | yes | 6/6 | 0.09100491 | 0.109375 | 0.0024051 | 0 / 0.000000 |
| `Z4_rep3` | yes | 6/6 | 0.06805751 | 0.109375 | 0.0024119 | 0 / 0.000000 |
| `Z5_rep3` | yes | 1/1 | 0.09100491 | 0.113693 | 0.0020423 | 0 / 0.000000 |

Condition minima from the analyzer's full precision values: **Z0
0.091004910493 m**, **Z4 0.068057507996 m**, **Z5 0.091004910493 m**.
The overall minimum is Z4, 18.0575 mm above the required 50 mm clearance
margin. The overall maximum tracking error is **0.002415265419 rad**
(`Z4_rep2`), below the 0.010 rad allowance. The overall measured
controller-reference peak is **0.113692620797 rad/s** (Z5), below 0.5 rad/s.
The maximum measured *joint* velocity is a different quantity:
**0.120423256 rad/s** (`Z4_rep3`).

**Certified versus measured clearance.** The corrected Z4 chunk-0 certified
bound is +0.06805719 m; its prepositioning transition has the slightly
lower +0.06805087 m certified bound. Both exceed 0.050 m. The original CS3
construction's Z4 chunk-0 bound was +0.06063122 m. This shift reflects the
corrected start-state seam, not a changed zone or margin. For Z5 the
analyzer's per-run `predicted_min_certified_clearance_m` is
**−0.09596310 m because it includes the rejected replacement candidate**.
The accepted and published chunk 0 certifies **+0.09100458 m**, while its
measured minimum is +0.09100491 m. The negative candidate bound is evidence
of rejection, not a bound on executed motion. Thus the analyzer's literal
gate 4 comparison is weaker for Z5 than the separate accepted-chunk
comparison above; both comparisons pass on the preserved values. The
clearance plot separates these three values.

## Recovery mechanism and fallback evidence

**Z4 prepositioning.** `cs3_published_transition_Z4.json` records the
−0.055 rad offset on joints 0–2, a 1.000 s quintic transition plus 0.500 s
zero-velocity hold, and 21 published points. Its commanded waypoint peak is
0.103125 rad/s. `cs3_offline_gate.json` records the transition accepted at
+0.06805087 m certified clearance. The three run records contain measured
settle results, respectively: elapsed **1.557343 / 1.548931 / 1.564981 s**;
maximum position error **2.58704×10⁻¹² rad** in each; maximum absolute
measured velocity **1.05481 / 1.05502 / 1.06700×10⁻¹³ rad/s**. All record
`settled=true`, before the six accepted chunks were published.

**Dynamic gate.** `cs3_dynamic_gate.json` records `ok=true` and a campaign
worst exact cubic-Hermite controller-reference prediction of
**0.273406519 rad/s** at the evaluated adoption-jitter extreme. Corrected
Z4 chunk 0 predicts **0.113772955 rad/s**. The plot recomputes the frozen
CS3 Z4 chunk-0 prediction **offline** as **1.650017 rad/s**, because the
original CS3 campaign predates a dynamic-gate JSON record. This is a model
comparison, clearly separate from the live reference peaks in the table.

**Z5 withholding and physical rest.** Each Z5 raw
`Z5_repN_published_commands.json` contains only accepted chunk 0; each
`Z5_repN_loopback.json` contains one observed command. Each
`cs3_filter_decisions.json` records accepted chunk 0 at +0.09100458 m and
the rejected replacement at −0.09596310 m. The F1 active trajectory tail
was validated offline at +0.09452177 m certified clearance and terminal
commanded zero velocity. The measured trailing windows are each **1.5 s,
751 samples**, with respective maximum absolute velocities
**1.094957 / 1.094992 / 1.094957×10⁻¹³ rad/s**, all below the 0.001 rad/s
settle tolerance. Z5's nonzero error to the *rejected* original final
target is not an error in this fallback outcome; the accepted trajectory
continued to its own measured rest.

## Offline decisions, latency, regression, and limits

`cs3_offline_gate.json` has `ok=true` and no failures. Its six case outcomes
match the frozen recovery contract: Z0 six accepted; Z1, Z2, Z3 rejected;
Z4 six accepted plus its accepted transition; Z5 chunk 0 accepted and its
replacement rejected. The worst per-candidate filter processing latency
is **1.462883116998 s** (Z0 chunk 2), against the **3.0 s** declared bound.
The Z4 transition's processing latency is **0.356852360001 s**. These are
plan-preparation-time measurements, not a control-loop deadline. Source:
`cs3_offline_gate.json` → `cases.*.decisions` and `cases.Z4.transition`.

`production_regression.json` records `executed=true`, `passed=true`, test
return code 0, result return code 0, and summary **244 tests / 0 errors /
0 failures / 0 skipped**. No regression was rerun for this post-processing
closeout.

**Principal blocker: none for the declared CS3R qualification.** The
original CS3 blocker was the unshifted Z4 start-state seam; the added
prepositioning and dynamic gate address that construction, and the nine
measured runs passed. The result remains bounded by the frozen contract:
plan-preparation-time geometry and dynamic checks, conservative capsule
clearance, a 51-state/2 ms adoption grid over ±50 ms rather than continuous
collision detection, and simulation rather than hardware safety. The
dynamic prediction bounds a commanded reference, not measured joint
velocity. F2 remains offline-only; it was not exercised in this campaign.

## Plots and offline reproduction

- `docs/chunk_safety/plots/cs3r_dynamic_feasibility.png` — recomputed
  frozen CS3 versus corrected CS3R seam predictions, offline worst-case
  predictions, and measured run peaks.
- `docs/chunk_safety/plots/cs3r_prepositioning_transition.png` — commanded
  Z4 transition and measured settle summaries.
- `docs/chunk_safety/plots/cs3r_clearance_and_margin.png` — accepted motion,
  rejected Z5 candidate, measured clearance, and Z4 certified shift.

These plots were generated from preserved JSON only, without a simulator:

```bash
python3 scripts/chunk_safety/cs3r_plots.py \
  --campaign evidence/cs3r_zones_campaign_20261129_151955 \
  --out docs/chunk_safety/plots
```
