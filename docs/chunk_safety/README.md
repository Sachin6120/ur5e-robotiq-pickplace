# docs/chunk_safety — CS0.3 curated evidence

Curated, committed subset of the CS0.3 (Controller Seam Response
Qualification) evidence. Raw per-run streams live under `evidence/`, which is
gitignored by design (see `.gitignore`, "Raw experiment evidence"); this
directory holds the durable results that the report cites.

| File | What it is |
| --- | --- |
| `CS03_EXPERIMENT_CONTRACT.md` | The experiment, frozen before any run, with dated append-only amendments A1–A6 |
| `CS03_RESULTS.md` | The delivered report: verdict, acceptance table, quantitative results, mechanism, limitations, reproduction |
| `results/cs03_per_run_results.csv` | One row per run (15 rows), every reported metric |
| `results/cs03_per_condition_results.csv` | One row per condition, mean/min/max over valid repetitions |
| `results/cs03_conditions.json` | The same aggregate, machine-readable |
| `results/cs03_seam_model.json` | Offline cubic-blend model vs measurement, all 60 seams |
| `results/cs03_preflight_report.json` | Live preflight: gates, effective controller parameters, field population, clearance sweep |
| `results/cs03_campaign_manifest.json` | Campaign provenance: git head, conditions, attempts, per-run outcomes |
| `plots/cs03_<COND>_detail.png` | Reference and measured velocity/acceleration/jerk over a whole run, chunk boundaries marked |
| `plots/cs03_<COND>_seam_zoom.png` | Reference acceleration at each of the five seams, blend window shaded |
| `plots/cs03_condition_comparison.png` | Seam step, seam peak acceleration and measured peak acceleration across A0–A4 |

Source campaign: `evidence/cs03_campaign_20261127_224929/`.
Standalone preflight: `evidence/cs03_preflight_20261127_223133/`.

Tooling that produced all of it is under `scripts/chunk_safety/`; see
`CS03_RESULTS.md` §9 for exact reproduction commands. Everything in
`results/` can be regenerated offline from preserved raw evidence with
`cs03_analyze.py` and `cs03_seam_model.py` — no simulator needed.
