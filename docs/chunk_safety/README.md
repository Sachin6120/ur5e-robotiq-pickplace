# docs/chunk_safety — chunk-safety contracts and curated evidence

## Current recovery campaign evidence

The later CS12R, CS3R and CS4R recovery campaigns are qualified on separate
live runs; earlier CS12, CS3 and CS4 failures remain separate verdicts. Start
with [PROJECT_STATUS.md](PROJECT_STATUS.md) for current branch-specific
status, the [CS5 publication closeout](CS5_PUBLICATION_CLOSEOUT.md) for the
failed demonstration preparations and evidence-only presentation decision,
and the [reproduction guide](PORTFOLIO_REPRODUCIBILITY.md) for the
public-versus-local boundary. The [compact public evidence package](evidence/README.md)
contains sanitized manifests, analyzer results or a compact summary,
quantitative CSVs, gate and regression records, plus the missing CS12R
figures and paired-plot source. Its [manifest](evidence/MANIFEST.json)
records original paths, frozen commits, hashes and transformations.
The three [RViz stills](assets/) and
[saved visualization configuration](safety_visualization.rviz) are
illustrative assets, not new qualification evidence.

| Qualified recovery | Report | Public evidence |
| --- | --- | --- |
| CS12R, 15/15 valid | [Results](CS12R_RESULTS.md) | [Records and plots](evidence/cs12r/) |
| CS3R, 9/9 valid | [Results](CS3R_RESULTS.md) | [Records](evidence/cs3r/) |
| CS4R, 9/9 valid | [Results](CS4R_RESULTS.md) | [Records](evidence/cs4r/) |

The CS0.4 primary and supplementary contracts discussed below refer to two
different, still-draft matrices; they do not describe the later CS4 integrated
campaign.

---

**Start at [`PROJECT_STATUS.md`](PROJECT_STATUS.md)** — the local
current-authority record for this CS0.x work: baseline and branch identity,
what each milestone's state actually is, the active experimental contract with
all of its numerical thresholds, and the next authorized milestone. It does
not supersede `PROJECT_STATE.md` or `HANDOFF.md`, which remain the
project-level authority.

## Contents

| Milestone | State | Documents |
| --- | --- | --- |
| **CS0.1** environment audit | **not recorded in this repository** — see `PROJECT_STATUS.md` §2 for what environment evidence does exist | — |
| **CS0.2** regression | **not recorded under that name** — see `PROJECT_STATUS.md` §3 for the regression authority that does exist | — |
| **CS0.3** Controller Seam Response Qualification | **PASS**, LIVE evidence | `CS03_EXPERIMENT_CONTRACT.md`, `CS03_RESULTS.md`, `results/`, `plots/` |
| **CS0.4 primary** Streaming Execution Qualification (S0–S3) | **contract DRAFT — not frozen, no runs, no results.** Implementation, including all three runtime wrappers, is **complete and offline-verified** | `CS04_STREAMING_CONTRACT.md`, `PROJECT_STATUS.md` |
| **CS0.4 supplementary** Controller Seam-Response Characterisation (B0–B7) | **contract DRAFT — not frozen, no runs, no results. NOT a prerequisite.** | `CS04_EXPERIMENT_CONTRACT.md` |

CS0.3's verdict is PASS on all nine acceptance criteria. One criterion inside
its contract was not met — §6.3's repeatability target, which that contract
defines as *"reported, not a gate"*: condition A1 showed a 75.0 % seam-step
spread against a 25 % target. See `CS03_RESULTS.md` §5.4 and §11.

**CS0.4 has produced no data, primary or supplementary.** No simulator has
been started for either. Both contracts are drafts written before any run, in
the same way `516d10e` froze CS0.3's contract before any CS0.3 run. Every
quantitative figure in them is either carried over from CS0.3 with a citation,
or an advance prediction explicitly labelled as one. Neither CS0.4 contract matrix has a result report or measured data.
`CS04_RESULTS.md` records the later, distinct CS4 integrated attempt; nothing
in either draft CS0.4 contract may be cited as a measurement.

### The two CS0.4 campaigns answer different questions

|  | **primary** S0–S3 | **supplementary** B0–B7 |
| --- | --- | --- |
| Question | Does this streaming architecture execute safely? | How does the controller respond to a commanded disagreement? |
| Classification | Architecture qualification | Controller characterisation |
| Varies | publication rate; upstream health | blend window Δt; seam rate P; disagreement ε_p |
| Injected disagreement | **none** | 0.002–0.010 rad |
| Upstream command source | yes, with a watchdog | none — a frozen plan, replayed |
| Prerequisite for the other | **no** | **no** |

A **2026-11-29 scope correction** reclassified the nine-condition B0–B7
campaign as supplementary and added the primary S0–S3 matrix. Nothing in the
supplementary campaign was changed apart from a status banner on its
contract: all nine conditions, every constant, and all of its tooling are
preserved exactly. See `CS04_STREAMING_CONTRACT.md` §0 and §8.

**One correction worth knowing if you read the older contract first.** In the
supplementary campaign each chunk's first point sits exactly one sample
spacing ahead, so the blend window equals the waypoint spacing. In a rolling
adapter the blend window is the **lookahead** and the two are independent.
Seam acceleration scales as 1/window², so carrying the older sentence into a
streaming design mispredicts the seam by 100×.

### Offline tests — no simulator, no ROS runtime

```bash
# CS0.4 primary: the three runtime wrappers, end-to-end analysis, gate mutations
python3 scripts/chunk_safety/cs04_stream_wrapper_selftest.py   #  208 checks

# CS0.4 primary: adapter, watchdog, guards, inequalities, rate rule
python3 scripts/chunk_safety/cs04_stream_selftest.py           #  224 checks

# CS0.4 supplementary
python3 scripts/chunk_safety/cs04_selftest.py                  # 1374 checks
python3 scripts/chunk_safety/cs04_pipeline_test.py             #   75 checks, end-to-end

# CS0.3
python3 scripts/chunk_safety/cs03_selftest.py                  #  170 checks
```

All five pass as of 2026-11-29 — **2051 checks, 0 failures.**

`cs04_stream_adapter.py` contains **no ROS**: an injected clock and publish
sink are what make the safety-critical logic — the watchdog trip condition,
the bounded stop, and every pre-publication guard — testable without a
simulator.

The three live runtime wrappers now **exist** and are offline-verified
(`cs04_stream_run_condition.py`, `cs04_stream_campaign.py`,
`cs04_stream_analyze.py`), closing the gap `CS04_STREAMING_CONTRACT.md` §10
describes. They reuse rather than duplicate: the runner **subclasses**
`cs04_run_condition.RunnerNode`, the campaign reuses `cs04_campaign`'s
`Session` / `bring_up` / `strays`, and the analyser reuses `cs03_analyze`'s
CSV loaders — all asserted by object identity in the offline tests, so two
campaigns cannot sample the controller differently. **No simulator has been
started**; the live campaign still requires contract approval and a manual
freeze.

Two defects were found by performing that verification rather than by reading
the code — a NaN in a non-terminal velocity passed every pre-publication
guard, and reusing CS0.3's seam window at streaming rates returned adoptions
that preceded their own publication. Both are fixed and both are now asserted
by tests; see `PROJECT_STATUS.md` §5.4.

`cs04_pipeline_test.py` and `cs04_stream_wrapper_selftest.py` both generate
synthetic evidence whose answer is known by construction and assert the
analysis recovers it. They validate the **analysis**, not the controller: the
generator is the model, so the model cannot be falsified by it. The same
caveat applies to the adapter suite — it establishes that the adapter behaves
as specified, and nothing about how the controller responds to a rolling
stream. Only a live campaign can establish that, and if a live result
disagrees with a prediction, **the live result wins.**

One consequence worth stating: a perfectly clean synthetic campaign is
analysed as **INCOMPLETE**, not PASS — gate 10 (the 244-entry regression) is
reported **DEFERRED** because it is a `colcon test` result and not the
analyser's to decide. That is asserted by a test, because an analyser that
marks its own out-of-scope gates PASS is worse than one that leaves them
open.

**Passive publisher-loss is not qualified and is not claimed.** S3 stops the
upstream *policy*, so the watchdog trips and the *active* stop executes while
the publisher keeps running. The analyser decides active-versus-passive from
measured data — the controller's own `reference.time_from_start` at the
instant the stop was adopted — and reports
`passive_publisher_loss_qualified: false` unconditionally.

All CS0.4 tooling imports CS0.3's modules read-only and changes none of them.

---

## CS0.3 curated evidence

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
