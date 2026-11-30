# Portfolio reproduction and publication audit

**CS5.2 packaging, 2026-11-29.** Engineering development and qualification are
closed. This document describes what a public clone can inspect and what still
requires the preserved local archive. No simulator, qualification retry,
dependency installation, or production regression was run for this packaging.
The campaign verdicts remain those in [CS12R](CS12R_RESULTS.md),
[CS3R](CS3R_RESULTS.md), and [CS4R](CS4R_RESULTS.md).

## Public evidence inventory

The [compact package](evidence/README.md) and its
[artifact manifest](evidence/MANIFEST.json) publish 22 source-derived
artifacts across three campaigns. Each manifest entry records the source
campaign and path, frozen engineering commit, published path, source and
published SHA-256, transformation, and reproduction requirements. The package
contains sanitized manifests, analyzer results, quantitative CSVs, preflight
and regression records. CS3R uses a compact analyzer summary because the
original full JSON embeds dense trace arrays. CS12R also includes the three
missing figures and the paired-figure plotting source. Source archives remain
unchanged under ignored `evidence/`.

| Campaign | Public records | Local full archive |
| --- | --- | --- |
| CS12R | [analyzer](evidence/cs12r/cs12_results.json), [manifest](evidence/cs12r/campaign_manifest.json), [runs](evidence/cs12r/run_summary.csv), [pairs](evidence/cs12r/paired_reductions.csv), [preflight](evidence/cs12r/preflight_report.json), [regression](evidence/cs12r/production_regression.json) | `evidence/cs12r_smoothing_campaign_20261129_120756/` |
| CS3R | [analyzer summary](evidence/cs3r/analyzer_results.json), [manifest](evidence/cs3r/campaign_manifest.json), [runs](evidence/cs3r/run_summary.csv), [gates](evidence/cs3r/acceptance_gates.csv), [preflight](evidence/cs3r/preflight_report.json), [regression](evidence/cs3r/production_regression.json) | `evidence/cs3r_zones_campaign_20261129_151955/` |
| CS4R | [analyzer](evidence/cs4r/analyzer_results.json), [manifest](evidence/cs4r/campaign_manifest.json), [runs](evidence/cs4r/run_summary.csv), [gates](evidence/cs4r/acceptance_gates.csv), [preflight](evidence/cs4r/preflight_report.json), [regression](evidence/cs4r/production_regression.json) | `evidence/cs4r_integrated_campaign_20261129_230043/` |

CS12R's analyzer provides acceptance thresholds, per-pair pass flags, run
validity and regression status, but no explicit per-gate map. The paired CSV
indexes its six frozen comparisons. CS3R and CS4R gate CSVs index the gate
maps in their analyzer JSONs; the JSONs remain the authority.

## Claim-to-source check

| Portfolio claim | Authority | Qualification |
| --- | --- | --- |
| 15/15 + 9/9 + 9/9 = 33 valid runs | `CS12R_RESULTS.md`, `CS3R_RESULTS.md`, `CS4R_RESULTS.md` | Three separate successful Gazebo campaigns, not a single 33-run experiment. |
| Independent 75.30–93.46% | `CS12R_RESULTS.md`, six-pair table | Worst replacement-window sampled controller-reference acceleration, not physical acceleration. |
| Integrated 93.563–94.289%; mean 93.949% | `CS4R_RESULTS.md`, three-pair table | Arithmetic mean of three rounded percentages; sampled controller reference. |
| 13 modeled links | `scripts/chunk_safety/cs3_geometry.py`, `MODELLED_LINKS` | Conservative capsule enclosures; three gripper links use visual geometry fallback. |
| 68.058 mm CS3R and 91.005 mm CS4R minima | Both recovery reports' run tables | Sampled joint states evaluated with the frozen geometry model; rounded from 0.068057508 and 0.091004910 m. |
| Zero detected penetration | Both recovery reports' live gate tables | Sampled zone evaluations in qualified runs; no continuous-time guarantee. |
| Six unsafe-replacement fallback runs | CS3R Z5 ×3 and CS4R I2 ×3 in their recovery reports | Rejected replacement absent from published/loopback commands; accepted active tail reached measured rest. |
| 38–50% lower median processing latency | `CS4R3_OPTIMIZATION_RESULTS.md`, final paired benchmark | Offline A/B: 1 − 0.964/1.560 ≈ 38.2%; 1 − 0.768/1.534 ≈ 49.9%. |
| 34 candidate and four fallback exact comparisons | `CS4R3_OPTIMIZATION_RESULTS.md` and `results/cs4r3_equivalence_20261129_221337.json` | Complete non-timing clearance records and decisions matched exactly. |
| 1.285377 s maximum preparation latency | `CS4R_RESULTS.md`, candidate diagnostics | Rounded from 1.285376493 s over 13 completed CS4R candidates; not a guaranteed worst-case bound. |
| 244/244 final production regression | `CS4R_RESULTS.md`, [public regression summary](evidence/cs4r/production_regression.json) and local logs | Reported post-teardown run, zero errors/failures/skips. |

## README command audit

- `cd ~/ur5e_ws` uses the actual colcon workspace, with the repository under
  `src/`. Both `/opt/ros/jazzy/setup.bash` and
  `~/ur5e_ws/install/setup.bash` were present during this read-only audit.
- `colcon build --symlink-install` uses the workspace root and matches the
  validated D3 demo layout. It was **not executed** in this documentation task.
- `ros2 launch ur5e_pick_place d3_demo.launch.py` names an existing launch
  file and its embedded runner resolves
  `scripts/perception/run_stage2d_pose_case.py` from the repository. It
  launches a simulator and was **not executed** here. Before a later recording,
  use the project clean-slate and teardown procedures in `AGENTS.md`.
- `colcon test --packages-select ur5e_pick_place` names an existing ROS
  package; `colcon test-result --verbose` reads results from the workspace
  context. Neither command was executed here. The 244/244 value comes from
  the preserved CS4R report, not this audit.
- No live CS12R/CS3R/CS4R campaign command is in the README. The historical
  commands are in the results reports and must not be interpreted as an
  instruction to retry qualification.

## Figure regeneration

| Figure group | Public clone alone? | Input and requirement |
| --- | --- | --- |
| [CS12R six-pair](evidence/cs12r/cs12r_six_pair_reference_acceleration.png) and [all-seam](evidence/cs12r/cs12r_all_seams_reference_acceleration.png) | **Yes; verified offline in a scratch directory** | [Packaged script](evidence/cs12r/plot_cs12r_pairs.py), [packaged analyzer](evidence/cs12r/cs12_results.json), Python 3, NumPy, Matplotlib. |
| [CS12R raw versus smoothed](evidence/cs12r/cs12_raw_vs_smoothed_acceleration.png) | No | Tracked `scripts/chunk_safety/cs12_analyze.py` and local per-run controller telemetry. |
| [CS3R three final zone plots](plots/cs3r_clearance_and_margin.png) | No, for the tracked exact workflow | Tracked `scripts/chunk_safety/cs3r_plots.py` and the local full CS3R analyzer/dynamic-gate JSON. The public CS3R summary omits dense arrays. |
| [CS4R five final figures](plots/cs4r_measured_acceleration_windows.png) | No, for the tracked exact workflow | Tracked `docs/chunk_safety/results/cs4r_plot_source.py`, local analyzer and run telemetry. The optimization panel also uses already-public offline benchmark records. |
| [Robot, enclosure and zone RViz stills](assets/) | Yes, for viewing only | User-supplied 2026-11-30 screenshots, copied byte-for-byte. The [RViz config](safety_visualization.rviz) identifies `base_link` and `/cs3_keepout_zone`; these stills are illustrative, not qualification measurements. |

To regenerate the two CS12R figures without touching curated copies, from
repository root:

```bash
scratch=$(mktemp -d)
cp docs/chunk_safety/evidence/cs12r/plot_cs12r_pairs.py "$scratch/"
cp docs/chunk_safety/evidence/cs12r/cs12_results.json "$scratch/"
python3 "$scratch/plot_cs12r_pairs.py"
# Inspect the two generated PNGs in "$scratch"; remove that scratch directory when finished.
```

The other plot scripts write into the tracked plots directory or require the
original archive. Run them only with a separate output location or copy of
that directory, so existing curated figures are preserved. The published
JSON and CSVs allow result inspection and basic cross-checks; they do not
recreate raw controller, joint-state, loopback, or collision traces. A fresh
campaign would provide **new** runtime evidence, not reproduce the preserved
2026-11-29 run. No fresh campaign is required to inspect the published package.

## Local full reanalysis requirements

The tracked analyzers require a complete campaign directory with run streams:

```bash
python3 scripts/chunk_safety/cs12_analyze.py --campaign evidence/cs12r_smoothing_campaign_20261129_120756
python3 scripts/chunk_safety/cs3_analyze.py --campaign evidence/cs3r_zones_campaign_20261129_151955
python3 scripts/chunk_safety/cs4_analyze.py --campaign evidence/cs4r_integrated_campaign_20261129_230043
```

Those are **local-only** commands and may write analysis files in the archive;
use an archival copy if read-only preservation is required. They were not
executed for CS5.2. Their Python/ROS dependencies are described by the
tracked scripts and frozen contracts; no dependency was installed here.
The prior [README build commands](../../README.md#build-inspect-and-reproduce)
remain for the ROS workspace and D3 demo, not for rerunning these campaigns.

## Privacy, limits and historical results

The publication copies remove personal home paths and unrelated Git status
entries. Preflight copies redact ROS endpoint GIDs. A package scan found no
credentials, tokens, email addresses or retained home-directory paths; the
manifest hashes both source and published forms. Large raw streams, process
logs and controller telemetry are excluded. The original source archives
were not edited.

The 33 valid runs are three separate successful campaigns. Controller-reference
acceleration reduction is a sampled command-stream measurement; clearance and
penetration statements are sampled/model-based and limited to the tested
Gazebo scenario. Earlier [CS12 FAIL / LIVE](CS12_RESULTS.md),
[CS3 FAIL / LIVE](CS3_RESULTS.md), and [CS4 FAIL / INCOMPLETE](CS4_RESULTS.md)
remain separate outcomes. No tracked CS4R motion video exists; a new video
would require a separate recording. Hardware transfer, continuous-time safety,
and hard real-time guarantees remain outside the evidence.

The later CS5 I2 demonstration preparations both failed the unchanged 3.0 s
geometric timing gate before simulator launch. Their diagnostics remain in
ignored local evidence; the modified wrapper has no runtime-verified result.
The [CS5 closeout](CS5_PUBLICATION_CLOSEOUT.md) records both failures and
explains the decision to use the qualified CS4R rejection/F1 plot in place
of new I2 footage. No further I2 demonstration attempts are planned.
