# Portfolio reproduction and publication audit

**Scope:** documentation review of the CS12R, CS3R and CS4R reports and the
root README on 2026-11-29. This review used tracked files and read-only
inspection of the local archive. It did not launch Gazebo, rerun a qualification,
install a dependency, or change an algorithm. The campaign verdicts remain
those in their original reports.

## What a public clone contains

| Material | In Git? | Use |
| --- | --- | --- |
| Frozen contracts and results reports | Yes, under `docs/chunk_safety/` | Read the declared matrices, gates, failures, limitations and result provenance. |
| CS4R's five selected figures and their source script | Yes, `plots/cs4r_*.png` and `results/cs4r_plot_source.py` | Inspect published charts and plotting logic. |
| CS3R's three final figures and plot generator | Yes, `plots/cs3r_*.png` and `scripts/chunk_safety/cs3r_plots.py` | Inspect curated zone figures and plotting logic. |
| CS4R.3 paired benchmark and exact-equivalence JSON | Yes, under `results/cs4r3_*.json` | Recheck offline timing and comparison totals. |
| Stage-2D curated validation table and D3 GIF | Yes, under `docs/evidence/` and `docs/assets/` | Recheck original manipulation summary and view a short demo. |
| CS12R, CS3R, CS4R per-run streams, manifests and analyzer JSON | **No**; `evidence/` is gitignored | Reanalyze runs, reproduce sampled traces, verify wire and rest records. Locally retained by the maintainer. |
| CS12R paired-plot script and its two paired-summary PNGs | **No**; `evidence/cs12r_smoothing_campaign_20261129_120756/analysis/` only | A public clone cannot reproduce or view those independent-smoothing plots. |

The local raw campaign identifiers are
`evidence/cs12r_smoothing_campaign_20261129_120756/`,
`evidence/cs3r_zones_campaign_20261129_151955/`, and
`evidence/cs4r_integrated_campaign_20261129_230043/`.
They are provenance identifiers, not downloadable links. The public
`docs/evidence/README.md` describes the earlier Stage-2D curated bundle;
it does not contain these chunk-campaign streams.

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
| 244/244 final production regression | `CS4R_RESULTS.md`, local `production_regression.json` and logs | Reported post-teardown run, zero errors/failures/skips. |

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

## Reanalysis and figure-generation constraints

Tracked analyzers exist:
`scripts/chunk_safety/cs12_analyze.py`,
`scripts/chunk_safety/cs3_analyze.py`, and
`scripts/chunk_safety/cs4_analyze.py`. Their `--campaign` option requires
a campaign directory with raw run records. The tracked CS4R plot generator
also requires the local CS4R analyzer JSON and streams; it writes directly
to the tracked `docs/chunk_safety/plots/` directory, so executing it would
overwrite curated figures. The CS3R plot generator accepts `--out`, but
still needs local CS3R raw JSON. The CS12R paired-summary generator
(`analysis/plot_cs12r_pairs.py`) is **missing from Git** because it lives
inside the ignored campaign directory; its two output PNGs are missing too.
The first-window raw-versus-smoothed PNG is also local-only, but its generator
is part of the tracked `cs12_analyze.py`. The analyzer alone does not
reproduce the two paired-summary figures.

For publication-grade independent reproduction, curate the CS12R plot
source and selected plots into a tracked, reviewed location, and provide a
documented access route or compact derived dataset for the raw CS12R/CS3R/
CS4R telemetry if redistribution is appropriate. Keep the original raw
archive and failed campaigns intact. No copying or curation was performed
in this task.

## Open publication blockers

1. Public readers can verify the reported numbers in tracked reports, but
   cannot independently regenerate the live analyzer results or most plots
   without the gitignored raw campaign archives.
2. The CS12R paired-figure generator and figures are local-only. This limits
   the public presentation of the independent smoothing experiment.
3. No tracked CS4R simulation recording exists. The storyboard can use
   curated figures and the existing D3 GIF, but Gazebo motion footage for
   chunk execution would require a separate authorized recording session.
4. The D3 release URL is external. It was retained from the existing README
   and was not contacted because this task prohibits remote operations.
5. Hardware transfer, continuous-time collision guarantees, certified safety
   and hard real-time latency remain research gaps, not publication claims.

Earlier CS12, CS3 and CS4 failures remain documented in their original
reports and are not merged into the 33 successful-run total.
