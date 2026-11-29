# CS12R, CS3R and CS4R public evidence

This is a compact publication copy of three qualified 2026-11-29 Gazebo
campaigns. The source archives remain unchanged in ignored `evidence/`.
[MANIFEST.json](MANIFEST.json) records every source path, frozen engineering
commit, source and published SHA-256, transformation, and reproduction
requirement. A source path identifies a local archive; it is not a public link.

| Campaign | Frozen engineering commit | Published records | Result |
| --- | --- | --- | --- |
| [CS12R](cs12r/) | `0f99ad726c9b681fdb7c1660b1a95446328b6094` | Manifest, full analyzer, run and paired-score CSVs, preflight, regression, plot source and three figures | 15/15 valid, PASS |
| [CS3R](cs3r/) | `5317818c9b40b97efea30cb44fc31b11e909548a` | Manifest, compact analyzer summary, run and 18-gate CSVs, preflight, regression | 9/9 valid, PASS |
| [CS4R](cs4r/) | `3ddb7e85e1307e5ecd23b8c037b44fedd9a96f10` | Manifest, full analyzer, run and 10-gate CSVs, preflight, regression | 9/9 valid, PASS |

The CSVs copy selected numeric fields from the analyzer JSON; they are
indexes, not new measurements. CS12R's analyzer stores paired pass flags
and acceptance thresholds rather than a per-gate map. CS3R's original
48.7 MB analyzer embeds dense trajectories and traces. The published summary
omits `runs[*].trace`, `offline.cases[*].decisions`, and
`dynamics.cases[*].trajectories`; all retained gate values, per-run scalar
results and compact decision fields are copied from the frozen analyzer.
The original source hash is in the manifest.

## Privacy and provenance

The publication JSONs replace the absolute repository prefix with relative
paths and remove `git_status_porcelain`, which listed unrelated local files.
The three preflight copies replace one machine-specific ROS endpoint GID each
with a redaction marker. CS12R's plot script and PNGs are byte-identical
copies. The manifest documents each transformation and both hashes. No
credentials, tokens, email addresses, personal home paths, or raw run streams
are included in this package.

## Reproduction

The packaged CS12R [paired plot source](cs12r/plot_cs12r_pairs.py) reads
[`cs12_results.json`](cs12r/cs12_results.json) from its own directory and
writes the [six-pair](cs12r/cs12r_six_pair_reference_acceleration.png) and
[all-seam](cs12r/cs12r_all_seams_reference_acceleration.png) figures there.
Python 3, NumPy and Matplotlib are required. To preserve the curated PNGs,
copy the script and JSON into a scratch directory before running it. This
offline regeneration was verified from those two public files.

The [raw-versus-smoothed CS12R figure](cs12r/cs12_raw_vs_smoothed_acceleration.png)
requires local per-run telemetry and the tracked `cs12_analyze.py`. The
already-published CS3R and CS4R figures also require their local raw archive
for the tracked plotting scripts' exact workflows. A fresh campaign is only
needed to obtain new runtime measurements, not to inspect these preserved
results. See the [reproduction guide](../PORTFOLIO_REPRODUCIBILITY.md) for
commands, limits and the status of every plot group.
