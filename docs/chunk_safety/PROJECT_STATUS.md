# docs/chunk_safety/PROJECT_STATUS.md — chunk-safety local project authority

**Scope of this file.** This is the current-authority record for the
**chunk-safety (CS0.x) work on `feature/chunk-safety` only.** It does not
supersede, amend or replace `PROJECT_STATE.md` or `HANDOFF.md`, whose
current-authority sections remain the project-level authority and are
untouched by this work. Where this file and those documents describe
different things, both are current: they are about different scopes.

Last updated **2026-11-30**.

---

## 2026-11-30 CS5 publication closeout — CURRENT AUTHORITY

This is the current authority for the chunk-safety publication state. Older
sections retain their campaign verdicts and evidence, but their next-step
instructions do not authorize a new CS5 demonstration.

CS12R, CS3R and CS4R remain the qualified live results recorded below.
The later CS5 I2 demonstration has **no runtime result**. Its original
all-case preparation failed on two I0 candidates above the 3.0 s gate; one
offline check of the uncommitted I2-only wrapper failed on the unsafe
smoothed I2 candidate above the same gate. Both full diagnostics are
preserved in ignored local `evidence/`, with hashes and exact timings in
[CS5_PUBLICATION_CLOSEOUT.md](CS5_PUBLICATION_CLOSEOUT.md). No further I2
demonstration attempts are planned. Use the retained qualified CS4R
rejection/F1 and clearance plots plus illustrative RViz stills for the
publication. The wrapper is not runtime verified and is excluded from the
recommended publication staging set. The separate uncommitted clean-slate
guard edit received only a source-level and mocked-process review; it is
also excluded from the documentation staging set. No threshold or qualified
algorithm changed.

---

## 2026-11-29 CS4R final integrated qualification — PASS / LIVE — CURRENT AUTHORITY

The single explicitly authorized recovery campaign ran at frozen HEAD
`3ddb7e85e1307e5ecd23b8c037b44fedd9a96f10` on
`feature/chunk-safety`, using the sourced ROS overlay and exact
`python3 scripts/chunk_safety/cs4_campaign.py --recovery` command. Its
preserved raw evidence is
`evidence/cs4r_integrated_campaign_20261129_230043/`; the full closeout,
gate provenance, nine-run table, and measured figures are in
`CS4R_RESULTS.md`. The analyzer reports **PASS, 10/10 gates** and **9/9 valid
live runs** in I0/I1/I2 round-robin order, with no abort, invalid run,
automatic retry, threshold relaxation, or further optimization.

All mandatory campaign selftests (CS4, CS12R, CS3R), clean-slate assertion,
controller readiness, and preflight passed. The inherited CS3 selftest passed
in the separately preserved frozen-HEAD offline validation. All 13 live
preparation candidates stayed within the **3.0 s** gate; the maximum was
**1.285376493 s**, with candidate diagnostics persisted before execution.
The CS4 forced-failure selftest verified on-disk candidate diagnostics before
a preparation-time exception escapes. Teardown left an empty simulator
process census. The production regression then passed **244/244, 0 errors,
0 failures, 0 skips**.

The three measured I0→I1 paired worst-window acceleration reductions were
**93.995%, 94.289%, and 93.563%**, each above the frozen 50% minimum.
There were **zero detected measured zone-penetration samples**. Minimum
measured clearance was **0.091004910 m** against the **0.050 m** floor and
**0.091004581 m** accepted certified bound. Maximum sampled
controller-reference velocity was **0.354184 rad/s** against <0.5 rad/s;
maximum analyzer-paired tracking error was **0.005001 rad** against
≤0.010 rad. All three unsafe smoothed I2 replacements were withheld from
publication and loopback, and all three independently validated F1 tails
reached measured position and velocity rest. The nominal offline reduction
was **95.2127%**; the measured reductions above are separate live evidence.

**Principal blocker: none for the declared CS4R nine-run qualification.**
The earlier CS4 prelaunch **FAIL / INCOMPLETE** result below remains the
verdict of its original attempt; CS4R does not rewrite it. The historical
5.327 s latency excursion and CS4R.2 I1 latency cause remain unconfirmed.
The approximately 1.0 s engineering latency target was missed by several
live candidates, while the official 3.0 s gate passed. Claims are limited to
the tested Gazebo scenario and sampled measurements. No files were staged,
committed, or pushed; manual staging commands appear in `CS4R_RESULTS.md`.

---

## 2026-11-29 CS4 integrated motion qualification — FAIL / INCOMPLETE — CURRENT AUTHORITY

The frozen CS4 contract and implementation are at
`382a2e51946a5c9c629694af0a61a93d2d684bf6` on
`feature/chunk-safety`. Explicit final live authorization was received. The
exact `python3 scripts/chunk_safety/cs4_campaign.py` command was run with the
ROS workspace overlay sourced. Its preserved attempt is
`evidence/cs4_integrated_campaign_20261129_173657/`; the full closeout is
`CS4_RESULTS.md` and four clearly offline-only figures are under
`plots/cs4_*.png`.

**Verdict: FAIL / INCOMPLETE, 1/10 frozen analyzer gates.** The CS4 offline
preparation and CS4 selftest passed, and the CS12R selftest passed. The
required CS3R selftest then failed one of 36 tests: its original-Z4
regression expected a Z0 offline filter gate to pass, but the observed Z0
filter latency was **5.327 s** against the frozen **3.0 s** limit. The
campaign recorded the failure, launched no simulator, executed **0/9**
declared I0/I1/I2 live runs, and made no automatic retry. All three paired
measured reductions, measured clearance, zone penetration, reference
velocity, tracking, withholding, and measured F1 rest are **unavailable**, not
zero. The offline I0→I1 prediction remains **95.21%** worst-seam reduction;
it is not a live result. I2's unsafe smoothed candidate was rejected offline
for `zone_violation` at **−0.095963096 m**, and F1 was validated offline at
**+0.094521770 m**; neither live withholding nor measured rest was tested.

Teardown recorded an empty process census. As required, the production
regression then ran and **passed 244/244, 0 errors, 0 failures, 0 skips**.
`analysis/cs4_results.json` is the gate verdict, while
`cs3r_selftest.log`, `campaign_manifest.json`, and
`production_regression.json` in the attempt directory are the primary
failure, execution, and regression records. The cause of the elevated
CS3R selftest latency is **unverified**. No threshold, engineering source,
historical result, or prior failed verdict was changed. The previously
qualified CS3R nine-run result remains PASS / LIVE in its own scope. Manual
staging commands are in `CS4_RESULTS.md`; no staging or publication was done.

---

## 2026-11-29 CS3R safety-zone qualification recovery — PASS / LIVE — CURRENT AUTHORITY

**CS3R is qualified for its frozen nine-run matrix.** The frozen recovery
contract and tooling are at `5317818c9b40b97efea30cb44fc31b11e909548a`
on `feature/chunk-safety`. The complete campaign in
`evidence/cs3r_zones_campaign_20261129_151955/` executed all nine declared
runs, with no aborts or invalid runs. `analysis/cs3_results.json` records
**PASS, 18/18 acceptance gates**; the manifest records the nine run results;
`production_regression.json` records **244 tests, 0 errors, 0 failures,
0 skipped**. The full closeout and provenance are in `CS3R_RESULTS.md`;
three final plots are under `plots/cs3r_*.png`.

The minimum measured clearance was **0.068057508 m** (Z4), exceeding the
unchanged 0.050 m requirement. Maximum measured controller-reference velocity
was **0.113692621 rad/s** (Z5) against the unchanged 0.5 rad/s abort;
maximum tracking error was **0.002415265 rad** against the 0.010 rad
allowance. All runs had **zero measured zone penetration**. Z4's three
prepositioning transitions settled by measured position and velocity before
chunk 0. In all three Z5 runs, the rejected replacement was absent from the
published-command and loopback records, and the accepted active tail reached
measured rest. Worst offline filter processing latency was **1.462883 s**
against the 3.0 s preparation-time bound.

**Principal blocker: none for the declared CS3R qualification.** The original
CS3 campaign stays **FAIL / LIVE** with 2/9 runs and 3/11 gates failed; its
`CS3_RESULTS.md`, plots, and raw evidence remain unchanged. CS3R's PASS does
not retroactively alter that result. The original Z4 start-state seam was
addressed by the declared prepositioning transition and the offline dynamic
gate. The corrected geometry and live scope are bounded in `CS3R_RESULTS.md`;
no continuous-time or hardware-safety claim follows from this campaign.

This entry is a post-processing closeout of preserved evidence. No simulator
or production regression was rerun, and no frozen engineering algorithm,
threshold, or raw evidence was edited. Manual staging and publication remain
separate user actions.

---

## 2026-11-29 CS3R safety-zone qualification recovery — HISTORICAL / SUPERSEDED DRAFT

> This pre-freeze snapshot is retained for chronology. Its present-tense
> statements and next-step instructions are superseded by the PASS / LIVE
> section above.

**This section is the current TASK, not a result.** The current AUTHORITY for
the CS3 verdict is the CS3 section immediately below, which stands unchanged:
**FAIL / LIVE**. CS3 is not reclassified, no original run is excluded, and
`CS03_ZONES_CONTRACT.md`, `CS3_RESULTS.md`, the CS3 plots and
`evidence/cs3_zones_campaign_20261129_134906/` are untouched. No CS3R
campaign has run and no simulator was launched for this work.

The recovery contract is drafted at `docs/chunk_safety/CS3R_RECOVERY_CONTRACT.md`
with the banner `**Status: DRAFT — NOT FROZEN.**`, and
`cs3_campaign.py --recovery` refuses that banner without creating an evidence
directory. Manual freeze and a separate explicit live authorization are both
still outstanding.

**Root cause, validated offline.** CS3's `Z4_rep1` aborted because Z4's
−0.055 rad constant offset is applied to the commanded waypoints but not to
the robot's start state, so the controller had to close 0.055 rad inside the
first 50 ms interval. The new exact cubic-Hermite model
(`scripts/chunk_safety/cs3_dynamics.py`) puts that seam's interpolated
reference velocity at **1.650017 rad/s** on `shoulder_lift_joint`, 330 % of
the inherited 0.5 rad/s abort threshold. The frozen run aborted 5.5 ms into
that 50 ms segment at 0.647758 rad/s, so the measurement is a lower bound on
the segment peak, not its maximum.

**The correction.** Z4 gains a declared quintic prepositioning transition
from P0 at rest to P0+offset at rest — **1.000 s plus a 0.500 s
zero-velocity hold**, built with the CS12R-qualified
`cs12_smoothing.quintic_splice`, peak commanded velocity **0.103125 rad/s**
(below the frozen reference motion's own 0.109375 rad/s) — and chunk 0 is
then certified from the posture the robot actually holds. The six chunks, the
−0.055 rad offset, `CS3_ZONE_A`, the 50 mm margin, the 0.010 rad tracking
allowance and the 0.5 rad/s abort are all bit-for-bit unchanged. The
corrected Z4 seam is numerically identical to Z0's: step 2.000229×10⁻⁶ rad,
interpolated peak **0.113773 rad/s**.

**Measured before/after on the certified geometry, reported not glossed.**
Z4's worst certified clearance moves from **+0.060631 m to +0.068051 m** —
the near-boundary margin above the 50 mm requirement grows from 10.63 mm to
18.05 mm. Chunks 1–5 are unchanged to six decimal places; only the first
seam moved. The frozen figure was depressed by the filter's conservative
interval-motion term evaluated over the spurious 0.055 rad adoption step, so
part of the frozen “nearness” was an artifact of the defect. The acceptance
is still inside the declared near band and still 22.95 mm tighter than Z0's
+0.091005 m, so the near-boundary experiment is retained.

**New gates and corrected evidence semantics.** A pre-publication dynamic
gate checks the controller-interpolated reference velocity — actual initial
configuration, first-point adoption blend, interior cubic extrema,
replacement seams across the full 51-state jitter grid, the transition and
the fallback — and refuses to launch at the inherited threshold; the frozen
construction is now refused with a non-zero exit and that refusal is pinned
as a regression test. The analyzer's `fallback_validated_and_reached_rest`
is split into `fallback_offline_validated` (offline),
`fallback_live_withheld_and_continued` (live) and
`fallback_reached_measured_rest` (live + measured); every gate declares its
provenance; no `live` gate can PASS unless all nine declared runs executed;
and the production regression now runs whenever teardown is clean, with
`not_run` distinguished from `failed`.

**A finding independent of the Z4 defect.** The campaign-worst predicted
interpolated velocity is **0.273407 rad/s** (54.7 % of the abort threshold),
from chunk 3's adoption blend at the extreme of the declared ±50 ms
adoption-jitter window — in Z0 as much as in Z4. Measured jitter in both
frozen runs was 0.0 ms, so the frozen campaign measured 0.109375 rad/s. No
threshold was changed on account of this.

**Required next step.** Manual review and freeze of the recovery contract,
then explicit live authorization for a complete new nine-run campaign
(`cs3_campaign.py --recovery`). Offline qualification results are recorded in
the contract; nothing here is a live result.

---

## 2026-11-29 CS3 virtual safety-zone enforcement live evaluation — FAIL / LIVE — CURRENT AUTHORITY

The frozen CS3 keep-out-zone contract and tooling are at
`2a8c82b70792ff4abd0f1a13ee170ab948486c88` on `feature/chunk-safety`.
Explicit live authorization was received. The campaign passed its selftest
(43 tests, OK, 1 skipped), passed its offline gate on all six cases, reached a
clean slate, launched Gazebo, passed CS0.3 preflight, and then executed
**2 of the 9 declared live runs** before stopping. `CS3_RESULTS.md` is the
full report and `evidence/cs3_zones_campaign_20261129_134906/` is its raw
evidence.

**Verdict: FAIL / LIVE.** `Z0_rep1` is valid: 6/6 chunks published and seen on
wire, measured minimum clearance 0.09100491 m against a predicted certified
0.09100458 m, zero zone penetration, peak tracking 0.0021930 rad over 3752
samples with none above the 0.0100 rad allowance, endpoint error
2.83×10⁻¹² rad. `Z4_rep1` **aborted 6 ms after its first publication** with
`reference velocity exceeded 0.5 rad/s at sim 59.778`, having published 1 of
6 chunks, and the campaign stopped per the no-automatic-retry rule. `Z5` never
reached the simulator.

**Three of the eleven frozen gates failed:** `every_run_valid`,
`all_published_chunks_were_accepted` (count equality broken by the truncating
abort — no unaccepted chunk was ever published) and `production_regression_244`
(**not executed**; the campaign gates the 244-entry regression on a zero
return code, so no regression evidence exists for this campaign). The other
eight passed, with the caveat recorded in `CS3_RESULTS.md` that
`unsafe_candidates_all_rejected`, `fallback_validated_and_reached_rest` and
`filter_latency_within_declared_bound` are derived from the offline gate, not
from live telemetry.

**The filter itself behaved exactly as predeclared.** All six offline case
decisions reproduce contract section 10 including its post-correction values:
Z0 `+0.091005 … +0.184624`, Z1 `−0.095963`, Z2 `−0.095936`, Z3 `−0.096354`,
Z4 `+0.060631 … +0.164660`, Z5 `+0.091005` then `−0.095963` with F1 validated
at `+0.094522`. Both executed runs measured **zero zone penetration**, 0.000000 m
maximum depth, and measured clearance above the predicted certified bound. The
minimum measured clearance across the campaign is **0.09096809 m** (`Z4_rep1`),
well above the 0.050 m margin. Worst per-candidate filter latency was
**1.3714 s** against the declared 3.0 s preparation-time bound.

**Principal blocker — a defect in Z4's case construction, not in the filter.**
Validated by a controlled A/B inside this campaign's own evidence: Z4 applies a
constant −0.055 rad offset to the commanded waypoints but not to the robot's
actual start state, so the first waypoint at `time_from_start = 0.05 s` sits
0.055 rad away from the current position, an implied 1.1 rad/s mean over that
interval. The controller's interpolated reference velocity reached
0.647759 rad/s and tripped the inherited 0.5 rad/s abort. `Z0_rep1` is the same
plan with a zero offset: its first-waypoint step is 2×10⁻⁶ rad and its peak
reference velocity 0.109375 rad/s, and it completed. The frozen envelope guard
could not catch this: it checks *waypoint* velocities
(`commanded_abs_vel_max` maximum 0.109 rad/s) and the offset's *position*
magnitude against 0.06 rad, neither of which observes the interpolated seam
velocity.

**Not established by this campaign:** live withholding of the Z5 replacement
and live F1 continuation to physical rest (Z5 never ran, so F1 is now
offline-verified only, like F2); any repetition statistics (1 repetition of 2
cases, not 3 of 3); and the production regression for this campaign. No
threshold was relaxed, no case geometry was tuned, no run was retried, and no
production, `cs03_*`, `cs04_*` or `cs12_*` file was modified. The CS12R, CS12,
CS0.4 and CS0.3 verdicts are untouched.

---

## 2026-11-29 CS12R recovery live evaluation — PASS / LIVE — CURRENT AUTHORITY

The frozen CS12R observability recovery contract and tooling are at
`0f99ad726c9b681fdb7c1660b1a95446328b6094` on
`feature/chunk-safety`. Explicit live authorization was received. The complete
M0–M4 matrix ran as 15 new attempts, three per condition, with no retry.
`CS12R_RESULTS.md` is the full report and
`evidence/cs12r_smoothing_campaign_20261129_120756/` is its raw evidence.

**Verdict: PASS / LIVE.** All 15 runs are valid. The recovery pre-command
gate retained a positive preceding controller reference and two fresh
samples in each run; all 15 first command resets are observable. Every
published chunk appeared on wire and all 63 adoption markers satisfy the
frozen wall-causality check. The six paired worst-seam six-joint
controller-reference acceleration reductions are **92.52%, 93.46%, 93.00%,
75.30%, 76.98%, 75.38%**, all above the unchanged 50% threshold. Preflight
passed, teardown was clean, and the production regression passed **244 tests,
0 errors, 0 failures, 0 skipped**. The analyzer output is
`analysis/cs12_results.json` under the new evidence directory; the first-seam
and full-pair comparative plots are in `analysis/` there.

The original CS12 campaign remains **FAIL / LIVE**, 10/15 valid and only one
qualifying pair, as recorded in the next section, `CS12_RESULTS.md`, and
`evidence/cs12_smoothing_campaign_20261129_112442/`. CS12R did not edit or
reclassify that result. The measured 0.490898 m clearance is the new live
**preflight sweep** minimum, not a continuous execution minimum. No
continuous execution-clearance trace was captured. No smoother, matrix,
threshold, production or controller code was changed for this live run.

---

## 2026-11-29 CS1+CS2 primary live evaluation — FAIL / LIVE — CURRENT AUTHORITY

The contract's **“Status: FROZEN for live evaluation.”** banner and CS1/CS2
tooling are committed at `1442375fb5ba150d037cbae71d2fc768211f3b29`
on `feature/chunk-safety`. Explicit live authorization was received and the
primary M0–M4 campaign ran with three attempts per condition. The full report
is `CS12_RESULTS.md`; raw evidence is preserved under
`evidence/cs12_smoothing_campaign_20261129_112442/`.

**Verdict: FAIL / LIVE.** All 15 attempts completed, preflight passed,
teardown was clean, and the production regression passed 244/244 (0 errors,
0 failures, 0 skips). Ten runs are valid. Five runs published and looped back
all five chunks but retained only four observable
`reference.time_from_start` resets, missing the first marker. Consequently
only M3/M4 repetition 1 is an evaluable paired worst-seam comparison; it
reduced controller-reference acceleration by 75.38%. The other five pairs
are not evaluable under the frozen contract. The missing marker is an
observability failure in the retained recording, not demonstrated command
loss. No run was retried and no gate or 0.250 s splice was changed.

Other measured gates passed: maximum tracking 0.005852 rad, maximum common
target endpoint error 2.84×10⁻¹² rad, maximum planned p/v/a boundary residual
1.071×10⁻¹³, live preflight pad clearance 0.490898 m, maximum controller
sample gap 0.005 s, maximum splice build 0.025618 s, and zero recorded
publication jitter. Reference and finite-difference measured acceleration,
sampled adoption latency, trajectory deviation, planned versus executed
continuity, and raw-versus-smoothed plots are reported separately in
`CS12_RESULTS.md`. The earlier CS1+CS2 draft/preparation section below is
preserved as history; its no-live-run statement is superseded by this record.

---

## 2026-11-29 CS1+CS2 smoothing preparation — DRAFT / OFFLINE ONLY — CURRENT TASK

The CS0.4R execution fallback is the validated **CS0.3 low-rate trajectory
replacement pathway**. CS0.4 remains FAIL / LIVE VERIFIED; no 50/100 Hz
streaming or watchdog qualification is claimed. The new
`CS12_SMOOTHING_CONTRACT.md` defines M0–M4 and a local 0.250 s quintic
splice, with three repetitions per condition and a common six-second target.
The contract and implementation are **READY FOR MANUAL REVIEW / FREEZE**:
`cs12_selftest.py` passes 8 offline tests, `cs03_selftest.py` retains 170
checks with zero failures, syntax and whitespace checks pass, and the draft
contract guard refuses the campaign before simulator launch. Idealized
controller-cubic projections are predictions only; **no CS1/CS2 Gazebo run
has occurred or is authorized by this preparation.** The CS0.4 verdict and
original gates below remain intact.

---

## 2026-11-29 CS0.4 PRIMARY LIVE CAMPAIGN — EXECUTED — VERDICT **FAIL** — CURRENT AUTHORITY

**Post-campaign diagnosis:** `CS04_RESULTS.md` reconciles the original
analyzer's missing-sequence reports with the raw reset counts and wall-clock
order. The original FAIL verdict and gate results below are unchanged;
"missing reset" below means missing from an analyzer publication bracket,
not a demonstrated dropped command. The recommended recovery path is the
validated CS0.3 replacement architecture under a separate CS0.4R contract.

**This section is the current authority for CS0.4 primary state. Every
statement below it describing CS0.4 as "no runs, no data, not authorized" is
superseded as state; its contracts, thresholds and engineering detail are
retained unchanged and remain authoritative as the frozen contract.** It does
not supersede `PROJECT_STATE.md` or `HANDOFF.md`.

| Item | Value |
| --- | --- |
| Classification | **LIVE** — Gazebo Harmonic started, 12 runs executed, 0 aborts |
| Campaign commit | `534689244ec8011bee33163f5d8dd998b3f85e0e`, branch `feature/chunk-safety` |
| Verdict | **FAIL** — 6 PASS, 3 FAIL, 1 undecided, 1 externally supplied, of 11 gates |
| Evidence | `evidence/cs04_stream_campaign_20261129_095938/` (100 MB, gitignored) |
| Selected streaming frequency | **NO SELECTION** — neither 50 Hz nor 100 Hz admissible (no valid data) |
| Runs | S0 3/3 valid; S1, S2, S3 **0/3 valid each**; 12 attempts, all recorded |
| 244-entry regression | **PASS** — 244 tests, 0 errors, 0 failures, 0 skipped |
| Passive publisher-loss | **NOT qualified, not claimed** (unchanged) |

### The two original analyzer blockers (diagnosis in `CS04_RESULTS.md`)

1. **Reported adoption latency fails the frozen §6.3 rule in all 12 runs.** The rule
   requires zero *unattributed* outliers and nothing above the 10.0 ms
   ceiling. Measured unattributed outliers per run: S0 1/1, S1 35–94,
   S2 251–377, S3 31–48. Above the ceiling: S1 7–18, S2 0–1, S3 3–13.
   S0 — the single-message baseline — adopted its one message in
   **26 / 45 / 30 ms**, worse than the CS0.3 14.0 ms precedent the contract
   declared in advance it would reject. Streamed first messages adopt in
   4–6 ms, so this is **not** a generic first-message effect.
   *Hypothesis, not validated:* controller-side acceptance cost scales with
   point count — S0's message carries **991 points**, a streamed message
   **61**. A controlled A/B would settle it; none was run.
2. **The analyzer associated no `reference.time_from_start` reset with
   1–6 % of published messages**, so every streamed run is invalid under
   the original analysis:
   S1 5–8 of ~500, S2 52–61 of ~990, S3 2–3 of ~270. Missing sequence
   numbers cluster in consecutive runs. This alone fails gate 3 and cascades
   into gates 2, 4 and 7. Wire counts equal published counts in all 12 runs.
   A later raw reset count found 5,299 resets against 5,300 publications,
   with only S2 rep 1 differing by one; the sequence-level absences are
   primarily an analyzer association problem, not demonstrated command loss.

### What did work, measured

- **Watchdog**: tripped `UPSTREAM_STALE` at **0.380 s** after last upstream
  ingest in 3/3 S3 runs, inside the frozen `[0.375, 0.405]` window; exactly
  **1** stop message; **0** messages after it; no re-arm (3461–3469 adapter
  ticks past the trip, `STOPPED`); brake attributed
  `ACTIVE_WATCHDOG_BRAKING` in 3/3, passive tail never entered.
- **Settling verified from joint-state feedback** in 3/3: 0.486–0.495 s
  against the 1.2 s bound; stop displacement 0.0080–0.0082 rad against the
  0.02 rad bound (worst joint `wrist_3_joint`).
- Tracking error 0.00132–0.00168 rad across all 12 runs (0.15 rad abort,
  0.02 rad admissibility). Jitter p99 0–1 ms, **inside** both gates —
  including S2's 5 ms gate, so the contract's declared S2 jitter risk did
  **not** materialise. Preflight **PASS 14/14**. Teardown clean, orphan
  census empty before and after.

### Reportable outcomes against the frozen predictions

- **Brake exceeded its 1.0 rad/s² budget in 3/3 S3 runs**: peak commanded
  6.084 / 2.969 / 2.370 rad/s², peak measured 3.303 / 2.581 / 1.031 rad/s².
  Rep 1 measured is **1.05× the π rad/s² convention**. Predicted was
  0.485 rad/s² — falsified by ~12.5× on commanded. The measured brake is
  **not** the designed monotone ramp: a dip-and-rebound transient at stop
  adoption precedes the decay (see `plots/cs04_stream_s3_watchdog_stop.png`).
  The budget is a §7 reportable outcome, not a gate. The transient occurs in
  the controller's adoption blend before the generated brake ramp.
- **S3 rep 1 only**: peak measured |q̇| rose after the trip
  (0.070397 → 0.070629 rad/s, +0.33 %), failing a gate-7 sub-criterion; and
  the adapter invariant `no_message_built_from_stale_upstream` did not hold —
  message seq 269 drew on upstream data **0.380 s** old against the 0.375 s
  timeout, published immediately before the watchdog trip at its nominal
  tick boundary. Reps 2 and 3 held both.
- Seam |acceleration| 0.77–2.97 rad/s², below the 4.08 rad/s² selected
  threshold in every run. Peak measured |acceleration| 4.57–7.94 rad/s² in
  streamed runs against **2.62–2.68 rad/s² on the S0 baseline** — measurable
  acceleration content above baseline (§7 outcome 2).

### Not done, and not to be assumed

No threshold was relaxed, no run was retried, no failed evidence was
corrected, and no supplementary characterisation was run. Every attempt is
preserved. The contract document still carries its **pre-freeze banner**
("Status: DRAFT, NOT FROZEN", §9 "NOT YET AUTHORIZED", §11 "not yet frozen")
although commit `5346892` froze it and the campaign has now run — a
documentation discrepancy to reconcile, not a technical one.

### Exact next step

The diagnosis and recovery decision are in `CS04_RESULTS.md`. Do not rerun
the campaign as frozen or treat its failed gates as qualified.

Reproduction:

```bash
python3 scripts/chunk_safety/cs04_stream_analyze.py \
    --campaign evidence/cs04_stream_campaign_20261129_095938
python3 scripts/chunk_safety/cs04_stream_plots.py \
    --campaign evidence/cs04_stream_campaign_20261129_095938
```

`cs04_stream_plots.py` was added **after** the freeze as reporting tooling
only: it reads preserved evidence, writes PNGs, computes no acceptance
decision and defines no threshold.

---

## 0. One-line state

CS0.3 is **PASS / LIVE VERIFIED**. CS0.4 primary has a **complete,
offline-verified implementation including all three runtime wrappers**, and
**no live data at all** — its contract is a **DRAFT awaiting approval and
manual freeze**, and no simulator has been started for it.

---

## 1. Identity: baseline, branch, head

| Item | Value | How it was established |
| --- | --- | --- |
| Active branch | `feature/chunk-safety` | `git branch --show-current`, 2026-11-29 |
| Baseline commit | `98401083ff5f6176f2193e3782bef050771516b8` | `cs04_preflight.BASELINE`; confirmed an ancestor of HEAD by `git merge-base --is-ancestor` |
| Baseline identity | `9840108` "Merge pull request #14 from Sachin6120/stage3c-c3-publication-closeout" | `git log --oneline -1 <baseline>` |
| HEAD at this writing | `97d0ed98e280ae95db813400787e8fd10296059b` | `git rev-parse HEAD` |
| HEAD identity | `97d0ed9` "CS0.3: record the campaign commit hash in the results report" | `git log -1` |
| Commits on the branch since baseline | 3 — `516d10e` (contract freeze), `12f849e` (campaign + results + PASS), `97d0ed9` (commit hash recorded) | `git log --oneline` |
| Nothing pushed; `main` untouched | — | the branch has not been pushed and no PR exists for it |

The baseline is the **published Stage-3C closeout merge**, which is where
`PROJECT_STATE.md`'s current authority says any future phase must start. So
the chunk-safety branch starts exactly where the project-level authority
requires.

---

## 2. CS0.1 — environment audit

> **NOT RECORDED IN THIS REPOSITORY.** This is an observed absence, not a
> summary of a missing document.

Searched on 2026-11-29 and found nothing:

```bash
grep -rln "CS0\.1\|CS0_1\|cs01_" --include=*.md --include=*.py --include=*.json .
ls evidence/ | grep -i cs0        # only cs03_campaign_* and cs03_preflight_*
git log --oneline --all | grep -i "CS0\."   # only the three CS0.3 commits
```

There is **no** CS0.1 document, no `cs01_*` script, no `evidence/cs01_*`
directory, and no commit mentioning CS0.1. Nothing in `docs/chunk_safety/`
references it. **No numbers for CS0.1 are recorded here, because inventing
them would be worse than recording the gap.** If a CS0.1 audit was performed,
its evidence is outside this repository.

**What environment evidence the repository does hold**, as a live measurement
and fully traceable — recorded under CS0.3's preflight, and *not* labelled
CS0.1 by any artifact:

Authority: `docs/chunk_safety/results/cs03_preflight_report.json`, verdict
`PASS`, `failed_gates: []`.

| Observed | Value |
| --- | --- |
| `joint_trajectory_controller` version | **4.40.1** |
| Installed `ros2_control` / `controller_manager` | 4.45.2-1noble |
| `arm_controller` update rate | **500 Hz** (`update_rate = 500`) |
| `open_loop_control` | **true** |
| `interpolation_method` | `splines` |
| `interpolate_from_desired_state` | false |
| `allow_nonzero_velocity_at_trajectory_end` | **false** |
| `set_last_command_interface_value_as_state_on_activation` | true |
| Per-joint trajectory constraint / goal constraint | 0.20 rad / 0.01 rad |
| Controller gains | all P/D/I zero (`gains_all_zero_p_d_i = true`) |
| Command producers on `/arm_controller/joint_trajectory` before the harness | **0** |
| Competing `move_group` / `m3_grasp` / MoveIt execution processes | **0** |
| `/clock` progressing | yes |
| Minimum gripper-pad clearance over the commanded envelope | **0.4909 m** against a 0.10 m floor, 657 samples |

Stack target per `AGENTS.md`: ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2,
ros2_control, **native Ubuntu Linux only** — the WSL2 era is historical and
none of its workarounds apply.

### 2.1 CS0.1 / CS0.2 — USER-SUPPLIED TERMINAL EVIDENCE (2026-11-29)

> **Classification: user-supplied terminal evidence. NOT independently
> reproduced repository evidence.** CS0.1 and CS0.2 were performed manually,
> outside this repository, in an earlier ChatGPT session. The figures below
> were reported by the user from that session's terminal output. They are
> recorded here so the gap documented in §2 and §3 has a stated provenance —
> **they do not become repository evidence by being written down**, and
> nothing in CS0.4 may cite them as a measurement this repository made.

| Reported | Value |
| --- | --- |
| Baseline commit | `98401083ff5f6176f2193e3782bef050771516b8` |
| OS | Ubuntu 24.04.4 |
| ROS | ROS 2 Jazzy |
| Gazebo | 8.11.0 |
| `joint_trajectory_controller` | 4.40.1 |
| GPU | RTX 4070 Laptop GPU, 8188 MiB |
| Python files | 85 |
| C++ source files | 28 |
| C++ headers | 13 |
| Stage-3C ancestry | verified |
| CTest | 244 tests — 0 failures, 0 errors, 0 skips |
| CTest executables | 12 / 12 passed |
| Test execution time | 5.94 s |

**What of this was corroborated live, 2026-11-29, and how.** Recorded
separately because corroborating a figure is not the same as reproducing the
audit that produced it:

| Reported figure | Live check | Result |
| --- | --- | --- |
| Baseline `9840108` | `git log -1 --format='%H %s' 98401083…` | **matches** — "Merge pull request #14 from Sachin6120/stage3c-c3-publication-closeout" |
| Stage-3C ancestry | `git merge-base --is-ancestor <baseline> HEAD` | **ancestor confirmed**, exit 0 |
| 85 Python / 28 C++ / 13 headers | `git ls-tree -r --name-only <baseline>` counted by extension | **all three match exactly** at the baseline (at HEAD: 92 / 28 / 13 — the +7 are this branch's `cs03_*` scripts) |
| Ubuntu 24.04.4 | `/etc/os-release` | **matches** — `24.04.4 LTS (Noble Numbat)` |
| ROS 2 Jazzy | `$ROS_DISTRO` | **matches** |
| JTC 4.40.1 | `docs/chunk_safety/results/cs03_preflight_report.json` → `controller_install.jtc_version` | **matches** a committed CS0.3 live measurement |

**Not reproduced this session, and therefore still user-supplied only:**
Gazebo 8.11.0; the RTX 4070 / 8188 MiB GPU identity; and the whole test
result — 244 tests, 12/12 CTest executables, 5.94 s, zero
failures/errors/skips. No `colcon test` was run in this session. The 244-entry
count is independently corroborated *as a number* by `PROJECT_STATE.md`'s
current-authority section and by `CS03_RESULTS.md` §10, but **that is a prior
recorded result, not a re-run**, and CS0.4 acceptance criterion 10 still
requires it to be executed and recorded rather than assumed.

---

## 3. CS0.2 — regression results

> **NOT RECORDED AS "CS0.2" IN THIS REPOSITORY.** Same observed absence as
> CS0.1: no document, no script, no evidence directory, no commit mentions
> CS0.2.

**What regression authority the repository does hold**, and where it comes
from:

| Item | Value | Authority |
| --- | --- | --- |
| Recorded test authority | **244 CTest / 232 true gtests / 12 binaries / 0 failures / 0 errors / 0 skips** | `PROJECT_STATE.md` current-authority section (2026-09-09 Stage-3C C3 post-merge closeout) |
| Re-confirmed on this branch | `colcon build` → 4 packages, rc 0; `colcon test` → **244 tests, 0 errors, 0 failures, 0 skipped** | `CS03_RESULTS.md` §10, acceptance criterion 9 |
| Production code unchanged vs baseline | **PASS**, computed live from `git diff --name-only <baseline> HEAD` ∪ working-tree changes; nothing outside `docs/chunk_safety/` and `scripts/chunk_safety/` | `cs04_preflight.py` gate `production_code_unchanged_vs_baseline`; `cs03_preflight_report.json` |
| Historical untracked scripts | all **8** present and still untracked | two preflight gates: `historical_untracked_scripts_present`, `..._still_untracked` |

CS0.3 and CS0.4 add **no** CTest entry; their self-tests are standalone
scripts, matching how `scripts/test_c3c_event_parser.py` and
`scripts/test_c3c_phase2_causal_order.py` are run in this repository. So the
244-entry count is expected to be unchanged by this branch, and criterion 10
of the CS0.4 contract requires it to be re-run and recorded, not assumed.

---

## 4. CS0.3 — Controller Seam Response Qualification: **PASS / LIVE VERIFIED**

| Item | Value |
| --- | --- |
| Verdict | **PASS** — all nine acceptance criteria |
| Evidence classification | **LIVE** — Gazebo Harmonic, live `joint_trajectory_controller` 4.40.1 at 500 Hz. Nothing replayed or carried over |
| Contract | `CS03_EXPERIMENT_CONTRACT.md`, frozen before any run (`516d10e`), amendments A1–A6 appended with reasons |
| Report | `CS03_RESULTS.md` |
| Conditions | 5 (A0–A4) |
| Attempts / valid runs | 15 / **15** — 3 valid repetitions per condition, **zero** replacement attempts |
| Aborted runs | **0** |
| Seams observed | **60** |
| Missing samples | **0** across all 15 runs |
| Raw campaign evidence | `evidence/cs03_campaign_20261127_224929/` (gitignored by design) |
| Standalone preflight | `evidence/cs03_preflight_20261127_223133/` |
| Curated evidence | `docs/chunk_safety/results/`, `docs/chunk_safety/plots/` |

### Load-bearing measurements CS0.4 builds on

| Measurement | Value | Where CS0.4 uses it |
| --- | --- | --- |
| Controller update interval | 2.0 ms (500 Hz) | bounds every timing resolution |
| Measured artefact floor (A0, uninterrupted) | **4.08 rad/s²** | the numeric value of the rate rule's seam-acceleration threshold — whose **role** in CS0.4 is a selected threshold, not this measurement (§6.2.1) |
| Worst tracking error, all 15 runs | **0.0058 rad** = 3.9 % of the 0.15 rad abort | the basis of Prediction 6 and the 0.02 rad rate-rule threshold |
| Median adoption latency over 60 seams | 2.0 ms; 59/60 within 2 control periods; **1 outlier at 14.0 ms whose cause CS0.3 did not determine** (`CS03_RESULTS.md` §4, §8 item 3 — "attributable" there means the seam was unambiguously matched to its message, **not** that the latency was explained) | the adoption-latency bound, and the declared precedent for CS0.4's 10.0 ms ceiling (§6.2.3) |
| Minimum pad clearance | 0.4909 m (floor 0.10 m) | re-measured, not assumed, in CS0.4 preflight |
| Peak commanded velocity | 0.159 rad/s = 5.1 % of the π rad/s limit | — |

### The one criterion inside the contract that was NOT met

**A1 repeatability: 75.0 % seam-step spread against a 25 % target.**

- It is **non-gating by the contract's own words**: CS0.3's §6.3 defines the
  repeatability target as *"reported, not a gate"*. The PASS verdict is
  therefore correct and is not a waiver.
- It is a **measured property of the system, not a defect in the
  experiment**: with fully consistent chunks the seam magnitude is set
  entirely by sub-control-period adoption phase (`CS03_RESULTS.md` §7). A1
  has no deterministic term to swamp the timing term, so timing *is* the
  signal. A2, which has a deterministic ~22 rad/s² term, varies by 3.2 %.
- Recorded in `CS03_RESULTS.md` §5.4 and §11, and in `README.md`.
- **No threshold was relaxed and no condition was retuned** in response.

### One correction made during CS0.3, recorded rather than hidden

The originally frozen seam detector could not locate a seam that produced no
discontinuity — which would have invalidated exactly the outcome the contract
said must be reportable. It was fixed by recording a **better marker**
(`reference.time_from_start`, which resets on every replacement whether or
not a discontinuity results), not by relaxing a threshold. Amendment A1.

---

## 5. CS0.4 — current state

### 5.1 Two campaigns, neither with any data

| Milestone | State |
| --- | --- |
| **CS0.4 primary** — Streaming Execution Qualification (S0–S3) | contract **DRAFT, NOT FROZEN**. Implementation **complete and offline-verified**. **No runs, no results, no simulator started.** |
| **CS0.4 supplementary** — Controller Seam-Response Characterisation (B0–B7) | contract **DRAFT, NOT FROZEN**. **No runs, no results.** **NOT a prerequisite** for the primary matrix. |

**Nothing in either CS0.4 contract may be cited as a measurement.** Every
quantitative figure in them is either carried over from CS0.3 with a
citation, or an advance prediction explicitly labelled as one. There is no
`CS04_RESULTS.md` and no `results/` entry for CS0.4.

### 5.2 What exists, as of 2026-11-29

| Component | File | State |
| --- | --- | --- |
| Rolling streaming adapter + watchdog + bounded stop (no ROS) | `scripts/chunk_safety/cs04_stream_adapter.py` | complete, offline-verified |
| **Runtime wrapper 1 — the ROS node** | `scripts/chunk_safety/cs04_stream_run_condition.py` | **complete** (new, 2026-11-29) |
| **Runtime wrapper 2 — campaign orchestration** | `scripts/chunk_safety/cs04_stream_campaign.py` | **complete** (new, 2026-11-29) |
| **Runtime wrapper 3 — offline analysis** | `scripts/chunk_safety/cs04_stream_analyze.py` | **complete** (new, 2026-11-29) |
| Offline tests for the three wrappers | `scripts/chunk_safety/cs04_stream_wrapper_selftest.py` | **complete** (new, 2026-11-29) |
| Preflight | `scripts/chunk_safety/cs04_preflight.py` | **reused unchanged** |
| Supplementary campaign (B0–B7) and all its tooling | `cs04_common.py`, `cs04_run_condition.py`, `cs04_campaign.py`, `cs04_analyze.py`, `cs04_synthetic.py`, `cs04_selftest.py`, `cs04_pipeline_test.py` | **preserved, imported read-only, unmodified** |

The three wrappers **reuse rather than duplicate**, and the offline tests
assert the reuse by object identity:

- `StreamRunnerNode` **subclasses** `cs04_run_condition.RunnerNode`, so the
  subscriptions, QoS, queue depth, callbacks, CSV row shape, loopback
  capture, `measured()`, `settle()` and `spin()` are the reviewed CS0.3/CS0.4
  ones. Two campaigns cannot sample the controller differently.
- `cs04_stream_campaign` reuses `cs04_campaign.Session`, `bring_up` and
  `strays` — the same clean-slate assert, process-group teardown and orphan
  census. Two teardowns would drift apart.
- `cs04_stream_analyze` reuses `cs03_analyze.load_cs` / `load_js` / `column`.

### 5.3 Offline test results — **all passing, 2026-11-29**

No simulator, no Gazebo, no ROS runtime.

```bash
python3 scripts/chunk_safety/cs04_stream_wrapper_selftest.py   #  208 checks
python3 scripts/chunk_safety/cs04_stream_selftest.py           #  224 checks
python3 scripts/chunk_safety/cs04_selftest.py                  # 1374 checks
python3 scripts/chunk_safety/cs04_pipeline_test.py             #   75 checks
python3 scripts/chunk_safety/cs03_selftest.py                  #  170 checks
```

**2051 checks, 0 failures.**

### 5.4 Two defects found and fixed while implementing the wrappers

Both were found by *doing* the verification the task asked for, not by
reading the code. Recorded here as observed facts.

**(a) `validate_message()` did not catch a NaN in a non-terminal velocity.**
Every bound in that guard is an inequality, and an inequality against NaN is
False, so a NaN **satisfied** a bounds check instead of failing it. Four of
the five nonfinite cases happened to be caught anyway — a NaN position by the
envelope check (`lo <= nan <= hi` is False), any `inf` by the limit
comparisons, and a nonfinite *terminal* velocity by the `!= 0.0` check — but
a NaN in a mid-message velocity passed every guard, because
`abs(nan) > π` is False and so is the brake's monotonicity comparison
`abs(v[i]) > abs(v[i-1]) + 1e-9`.

Fixed by an **explicit finiteness check that runs first** and is independent
of every bound, plus an independent second check at the wire boundary in
`cs04_stream_run_condition.nonfinite_violations()`. Relying on a side effect
of an envelope comparison to catch a NaN is coverage that stops holding the
moment an envelope is widened. A malformed point (wrong array length) also
made the guard raise `IndexError` rather than return a refusal; a guard that
crashes reports nothing, so it now returns the refusal. All five cases plus
the malformed case are asserted in `cs04_stream_wrapper_selftest.py` §2, and
the adapter's own 224-check suite still passes unchanged.

**(b) Reusing CS0.3's seam window would have misattributed every seam.**
`cs04_analyze.seam_samples()` searches `[-0.020, +0.080] s` around a
publication (`cs03_common.SEAM_WINDOW_*`). That is correct for the
supplementary campaign, whose chunk period is ≥ 0.25 s. At the primary
matrix's publication intervals — 0.020 s at S1, 0.010 s at S2 — the window
opens two publications *before* the message being analysed, so the first
reset it meets belongs to a message published ~0.018 s earlier. **Measured
symptom: an adoption that precedes its own publication**, i.e. a negative
adoption latency of −18.1 ms on 8 of 8 probe messages. `cs04_stream_analyze`
therefore brackets each message's search by the *next* message's publication
and asserts the brackets are disjoint and one-to-one. The loaders are reused;
the windowing is not. Asserted in `cs04_stream_wrapper_selftest.py` §4.

### 5.5 Two measurement definitions tightened

- **The blend-window mean excludes STOP messages.** A stop's first point sits
  at `stop_lookahead` (0.020 s), not `lookahead` (0.100 s) — deliberately, by
  inequality I12. Averaging the kinds together gave 0.1017 s at S3 instead of
  0.1020 s, which would read as a small unexplained discrepancy in the one
  quantity the contract's §0 exists to keep straight.
- **Adoptions and seams are counted separately.** Every published message is
  adopted, so S1 has 501 adoptions; the first replaces the *home*
  trajectory, not another streamed message, so it is not an inter-message
  seam. S1 has 501 adoptions and 500 seams. Reporting one as the other
  overstates the seam total by one per run.

### 5.6 What is still NOT established

- **Nothing has been run against a simulator for CS0.4.** The offline suites
  establish that the adapter and the wrappers behave as specified, and
  **nothing** about how `joint_trajectory_controller` responds to a rolling
  stream. The synthetic evidence in the pipeline tests is generated from the
  same model the analysis is tested against, so the model cannot be falsified
  by it. **If a live result disagrees with any prediction, the live result
  wins.**
- **Passive publisher-loss is NOT qualified and is NOT claimed.** S3 stops
  the upstream **policy**, so the watchdog trips and the **active** stop
  executes while the publisher keeps running. The analyser reports
  `passive_publisher_loss_qualified: false` unconditionally on every run, in
  the per-run record, the stop record and the acceptance record, and it
  decides active-vs-passive from measured data (the controller's own
  `reference.time_from_start` at the instant the stop was adopted) rather
  than from which layer was supposed to act. A **supplementary
  publisher-loss test is permitted if declared before contract freeze**; it
  is **declared here as permitted and NOT YET RUN**, and it is not a
  prerequisite for the primary matrix.
- **Acceptance gates 5, 6, 9 and 10 are not the analyser's to decide.** Gates
  5, 6 and 9 are live preflight gates; gate 10 is a `colcon test` result. The
  analyser marks gate 10 **DEFERRED** and holds the verdict at
  **INCOMPLETE** rather than self-passing. A perfectly clean synthetic
  campaign reads `INCOMPLETE (10 PASS, 0 FAIL, 1 undecided)` — asserted in
  the offline tests, because an analyser that marks its own out-of-scope
  gates PASS is worse than one that leaves them open.

---

## 6. Active experimental contract

**`docs/chunk_safety/CS04_STREAMING_CONTRACT.md` — CS0.4 primary, S0–S3.**
**DRAFT, NOT FROZEN.** Awaiting approval and a manual freeze commit.

The supplementary `CS04_EXPERIMENT_CONTRACT.md` (B0–B7) is also a draft, is
reclassified as supplementary characterisation, and is **not a prerequisite**.

### 6.1 The five intervals, kept apart

| Quantity | Symbol | Value | Kind |
| --- | --- | --- | --- |
| Controller update interval | `t_ctrl` | **2.0 ms** (500 Hz) | carried over, MEASURED |
| Policy sampling interval = waypoint spacing | `t_policy_sample` | **10 ms** (100 Hz) | configured |
| Policy chunk generation interval | `t_chunk` | **250 ms** (4 Hz) | configured |
| Trajectory publication interval | `t_pub` | **20 ms** (50 Hz, S1/S3) · **10 ms** (100 Hz, S2) · none (S0) | configured |
| Trajectory lookahead = **the blend window** | `L` | **100 ms** | configured |

> **The blend window is the LOOKAHEAD, not the waypoint spacing.** Seam
> acceleration scales as 1/window², so confusing the two mispredicts the seam
> by **100×**. Enforced in code (`StreamConfig.blend_window_s` returns the
> lookahead) and asserted in both offline suites.

Derived, each forced by an inequality rather than chosen: track horizon
`H_track` = 400 ms; brake ramp `T_stop` = 200 ms; stop lookahead `L_stop` =
20 ms; **policy chunk horizon `H_chunk` = 1000 ms** (a derived *requirement on
the upstream policy*, by I13); watchdog tick `T_wd` = 10 ms; staleness
timeout `T_stale` = 375 ms; published message duration 700 ms / 61 points.

### 6.2 Complete numerical acceptance thresholds

| Threshold | Value | Placed against |
| --- | --- | --- |
| Rate rule: max \|seam acceleration\| | **4.08 rad/s²** | a **deliberately SELECTED** experimental threshold. The numeric value is carried over from CS0.3's measured A0 artefact floor, but its **role here is a chosen pre-run admissibility threshold, not a measurement and not a limit** — see §6.2.1 |
| Rate rule: max tracking error | **0.02 rad** | 13 % of the 0.15 rad abort; 3.4× CS0.3's measured 0.0058 rad |
| Rate rule: min lookahead | **≥ 4 publication intervals** | I1 |
| Rate rule: publish jitter p99 | **≤ 0.5 · `t_pub`** → **10 ms** at S1/S3, **5 ms** at S2 | S2's gate is 2.5 control periods — the declared primary risk to S2 |
| Sample coverage | **≥ 95 %** of `duration × 500 Hz` | — |
| `controller_state` sim-time gap | **≤ 10 ms** | largest observed recorded |
| Adoption latency | **≤ 2 control periods (4.0 ms)**; above that, decided by the attribution rule in §6.2.2 | 4.0 ms is the resolution floor of this telemetry, not a tolerance. CS0.3 measured a 2.0 ms median |
| Adoption latency: unattributed outliers | **exactly 0** | §6.2.2 |
| Adoption latency: absolute ceiling | **≤ 10.0 ms (5 control periods)**, whatever the attribution | a **deliberately SELECTED** threshold: half of S1's 20 ms publication interval. Not measured |
| Messages on the wire | **= messages published** | loopback |
| Seams carrying a `reference.time_from_start` reset | **= messages published − 1** | the direct replacement marker |
| Publications after a trip (S3) | **exactly 0** | — |
| `error.velocities` | identically zero (asserted, then excluded) | CS0.3 observation, re-checked every run |
| Valid repetitions | **≥ 3** per condition, **≤ 4 attempts** | every attempt recorded, valid or not |

#### 6.2.1 Why 4.08 rad/s² is SELECTED, not measured

CS0.3 **measured** 4.08 rad/s² as the artefact floor of condition A0, its
*uninterrupted* baseline (`CS03_RESULTS.md` §1 finding 6, §5.3) — the
acceleration CS0.3 could not see past even with no seam present. CS0.4 reuses
the **same numeric value for a different purpose**: the admissibility
threshold on seam acceleration in the rate-selection rule. That is a choice
made before any run, and the constant encodes the choice, not the
measurement. `select_streaming_rate()` reports
`threshold_provenance.max_seam_abs_acc_rad_s2.is_measured = false`.

It is **not** a physical or controller limit; it is **not** a CS0.4
measurement (CS0.4's own artefact floor is unmeasured and may differ, because
this campaign samples at a different publication rate); passing it means the
seam is **below this instrument's resolution**, not absent; and a value above
it is a reportable outcome against a chosen threshold, not proof of a defect
and not a reason to move the threshold afterwards.

#### 6.2.2 The adoption-latency acceptance rule — objective and predefined

With `L` the latency and `gap` the **measured** spacing of the two
`controller_state` samples bracketing the reset (per adoption, never assumed
from the nominal rate):

- **Attributed to sampling** iff `L − 2 ms ≤ gap`; **unattributed**
  otherwise.
- `L − gap` is exactly `t[m−1] − S`: how long after publication the last
  sample that still showed **no** reset was taken — the smallest
  controller-side delay the data admits. So the rule reads: *the reset was
  absent one control period after publication and present at the next
  recorded sample.* Beyond that is unobservability, not controller delay.
- **Accept** iff **zero** unattributed outliers **and** no latency above the
  **10.0 ms selected ceiling**, whatever its attribution. A ceiling that
  attribution can lift is not a ceiling.
- A condition with no valid repetitions is **not** accepted. Absence of data
  is not acceptance.
- Every adoption records `adoption_implied_controller_delay_s` against its
  2 ms allowance, because that is the number a live finding needs.

#### 6.2.3 The 10.0 ms ceiling is tighter than CS0.3's worst observed case — deliberately

**Declared before any run, because there is a known precedent that would
fail it.** CS0.3 observed one adoption at **14.0 ms** (A2 repetition 3,
seam 1) out of 60 seams, and `CS03_RESULTS.md` §8 item 3 records that its
**cause was not determined**. A latency of that size would be **rejected**
by CS0.4's 10.0 ms ceiling, whatever its attribution.

That is the intended behaviour, and the reason is a regime change, not a
tightening for its own sake:

| | CS0.3 | CS0.4 primary |
| --- | --- | --- |
| Publication interval | 1.0 s | 20 ms (S1/S3), **10 ms (S2)** |
| A 14 ms adoption is… | 1.4 % of one chunk period — harmless | **longer than S2's entire publication interval** |

At S2, adopting 14 ms after publication means the controller adopted a
message that **had already been superseded by the next one**. For a rolling
stream that is a correctness problem; for CS0.3's 1 Hz chunking it was not.
So the ceiling is set by what this architecture requires, not by what the
previous campaign happened to tolerate.

**Consequence, stated in advance:** if CS0.4 reproduces a CS0.3-style
unexplained >10 ms adoption, gate 3 **FAILS** and that is the finding — the
cause CS0.3 left unchased would then have to be chased. It is **not** a
reason to raise the ceiling after the fact.

> **Correction, 2026-11-29.** The predicate this replaced accepted when
> `adoption_latency_outlier_count == 0 OR adoption_latency_max_s is not
> None`. The second clause holds whenever *any* adoption was recorded, so the
> criterion **could not fail**. Found by auditing gate 3 against its own
> stated text ("within bound or attributed"), which the implementation did
> not enforce. Gate 3 now fails on an unattributed outlier, on a latency above
> the ceiling, and on the exact input the old predicate accepted — all three
> asserted by mutation tests, and the rule tested directly on chosen
> `(L, gap)` pairs.

### 6.3 Abort thresholds

| Abort | Value | Placed against the limits |
| --- | --- | --- |
| **Live velocity abort (primary), MEASURED arm** | **0.5 rad/s** | on `joint_states.velocity`. 7.6× peak reference velocity, **15.9 % of the π rad/s limit** |
| **Live velocity abort (primary), REFERENCE arm** | **0.5 rad/s** | on the controller's own `reference.velocities` — the **commanded** velocity after its spline interpolation. Same threshold, independent reading; either arm alone stops the run — see §6.3.1 |
| Live velocity backstop (both arms) | **2.0 rad/s** | 63.7 % of π; inherited from the supplementary campaign, unchanged |
| Live position-tracking abort | **0.15 rad** | below the controller's own 0.20 rad trajectory constraint |
| Pre-publication blend-velocity refusal | **2.0 rad/s** | static refusal on the predicted adoption transient |

#### 6.3.1 The primary velocity abort has two arms, and both run live

One threshold, two independent readings of joint velocity, both evaluated on
every tick of the run loop. The **reference** arm is not redundant: every
pre-publication guard sees only a message's own waypoints while the
controller resamples *between* them; `open_loop_control = true` is **measured**
on this controller (CS0.3 live preflight), so its reference advances from what
it last commanded rather than from feedback and can run away while the
measured joint lags; and on a compliant or saturated joint the measured
velocity can stay under 0.5 rad/s while the commanded velocity does not —
exactly the fault the primary abort exists to catch.

The thresholds are deliberately equal but are separate named constants
(`ABORT_MEAS_VEL_PRIMARY_RAD_S`, `ABORT_REF_VEL_PRIMARY_RAD_S`) so one cannot
be moved silently with the other. A reference reading is used only when both
arrays are fully populated and finite; one that is not is **counted**
(`reference_vel_unavailable_samples`), never treated as zero. The analyser
re-derives the same conclusion offline from the recorded streams
(`reference_vel_within_primary_abort`, `measured_vel_within_primary_abort`),
so the bound is confirmed from evidence rather than from the run not
aborting.
| Brake deceleration budget | **1.0 rad/s²** | self-imposed; 32 % of the π rad/s² *convention* |
| Commanded point velocity | **≤ π rad/s** | the **verified** limit, from this repo's `joint_limits.yaml` **and** the vendor `ur_description` file |
| Commanded position | inside the frozen envelope, and \|q\| ≤ 2π | unchanged from CS0.3 |
| Pad clearance floor | **0.10 m** above the 0.75 m table | re-measured in preflight |

An abort is a **reportable primary outcome**, never a reason to retune a
condition. The run stops, records, and does **not** retry.

> **π rad/s² is not treated as an acceleration limit.** The vendor UR5e
> description states `has_acceleration_limits: false` and "acceleration
> limits are not publicly available"; this repo's
> `ur5e_robotiq_moveit_config/config/joint_limits.yaml` supplies π rad/s² and
> its own header calls that *"a common convention … not a measured UR5e
> figure"*. The brake is budgeted against a self-imposed **1.0 rad/s²** and
> the ratio to the convention is reported alongside.

### 6.4 Watchdog timeout and trip condition

| Item | Value |
| --- | --- |
| Staleness timeout `T_stale` | **375 ms** |
| Watchdog tick `T_wd` | **10 ms**, fixed and independent of `t_pub` |
| Trip reasons | `UPSTREAM_STALE`, `HORIZON_EXHAUSTED`, `NO_UPSTREAM_EVER` |
| Keyed on | the newest upstream **ingest** time and delivered coverage **only** — never on a publication counter or interval |
| Latching | **yes**; no auto-rearm, no retry. `rearm()` is caller-only |
| Stop messages on trip | **exactly 1**, then nothing further, ever |
| Required trip window (S3) | `[T_stale, T_stale + T_wd + t_pub]` = **[375, 405] ms** after the last upstream chunk |

`T_stale = 375 ms` is pinned from both sides: `> t_chunk` (I3, 125 ms margin);
`T_stale + L_stop + T_stop ≤ H_chunk` (I4, 595 ≤ 1000 ms); `T_stale + L_stop
< L + H_track` (I5, pre-empts the passive tail by 105 ms); `T_stale + L +
H_track < H_chunk` (I13, 875 < 1000 ms). An illegal combination **cannot be
instantiated** — `StreamConfig.__post_init__` refuses it and the refusal
cites the inequality by name.

### 6.5 Maximum permitted stopping time and displacement

| Item | Bound | Predicted |
| --- | --- | --- |
| Active stop complete after last ingest | `T_stale + L_stop + T_stop` = **595 ms** | — |
| Passive brake tail complete after last publication | **700 ms** | — |
| Stop **displacement**, per joint | **≤ 0.02 rad** | 0.0065 rad (10.8 % of the 0.060 rad envelope clearance) |
| Peak brake **deceleration** | ≤ **1.0 rad/s²** budget | 0.485 rad/s² = 48.5 % of budget, 15.4 % of the π rad/s² convention |
| Settling | within **`T_stop` + 1.0 s = 1.2 s** of the stop | — |
| Peak measured \|q̇\| after the trip | **must not rise** above its pre-trip peak | — |
| Publications after the trip | **exactly 0** | — |

The brake uses `g(τ) = τ − τ³ + 0.5τ⁴`, whose boundary conditions give
`g(0)=0`, `g'(0)=1` (no velocity step at adoption), `g''(0)=0` (no
acceleration step), `g'(1)=0` (ends at rest, as the controller requires) and
`g''(1)=0` (no jerk kick). Consequences asserted numerically, not trusted:
stop distance exactly `0.5·v₀·T_stop`; peak deceleration exactly
`1.5·|v₀|/T_stop`; `g' ≥ 0` on `[0,1]` so the brake **never reverses**; and
`|v|` monotonically non-increasing **per joint** — the per-joint qualifier
caught a real defect, since a max-over-joints check cannot see one joint
reversing while another dominates the maximum.

### 6.6 Physical settling criterion

Established by **measurement, never a fixed sleep**, reusing the criterion
every other settle in this repository uses:

> `max_j |q_meas − q_stop_target| ≤ 1.0e-3 rad` **and**
> `max_j |q̇_meas| ≤ 1.0e-3 rad/s`, holding **continuously for 0.5 s**,
> inside a bounded timeout of `T_stop + 1.0 s`.

`q_stop_target` is the stop message's **own final point**, which the adapter
records. Recorded per S3 run as **measured values and sim-time instants, not
booleans**: `t_trip`, `t_stop_published`, the stop's adoption latency,
`t_first_below_velocity_tolerance`, `t_settled`, per-joint stop distance,
peak measured deceleration, peak measured \|q̇\| after the trip, and the
publication count after the trip. **A settle that does not complete inside
the bound is recorded as a failure and is not retried.**

### 6.7 Streaming-rate selection rule — fixed in code before any run

Implemented as `cs04_stream_adapter.select_streaming_rate()` so it is code,
not prose, and cannot be adjusted to suit the answer.

A rate is **admissible** if, over its valid repetitions: publish jitter p99
≤ `0.5·t_pub`; max \|seam acceleration\| ≤ 4.08 rad/s²; max tracking error
≤ 0.02 rad; and lookahead ≥ 4 publication intervals.

**Among admissible rates, select the LOWEST.** Every publication is a
replacement and therefore a seam, so the lowest admissible rate buys the same
tracking with the fewest blends, the most jitter headroom and the most CPU
headroom.

If **no** rate is admissible the rule returns **NO SELECTION**. That is a
reportable outcome, **not** a reason to relax a threshold after the fact.

### 6.8 Exact campaign commands

**Offline — runs now, no simulator, no ROS runtime:**

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace

python3 scripts/chunk_safety/cs04_stream_wrapper_selftest.py   #  208 checks
python3 scripts/chunk_safety/cs04_stream_selftest.py           #  224 checks
python3 scripts/chunk_safety/cs04_selftest.py                  # 1374 checks
python3 scripts/chunk_safety/cs04_pipeline_test.py             #   75 checks
python3 scripts/chunk_safety/cs03_selftest.py                  #  170 checks
python3 scripts/chunk_safety/cs04_stream_adapter.py            # frozen config, as JSON
```

**Live — NOT AUTHORIZED YET. Requires contract approval and manual freeze.**

```bash
source /home/sachin/ur5e_ws/install/setup.bash

# the whole primary matrix: clean-slate assert, launch, preflight, 12 runs,
# teardown, orphan census, offline analysis
python3 scripts/chunk_safety/cs04_stream_campaign.py

# one condition only
python3 scripts/chunk_safety/cs04_stream_campaign.py --conditions S3 --reps 3

# the documented fallback: each repetition in its own fresh simulator launch
python3 scripts/chunk_safety/cs04_stream_campaign.py --split-reps

# one run against an already-running simulator
python3 scripts/chunk_safety/cs04_stream_run_condition.py \
    --condition S3 --rep 1 --out /tmp/cs04_s3

# reanalysis of preserved evidence — offline, no simulator needed
python3 scripts/chunk_safety/cs04_stream_analyze.py \
    --campaign evidence/cs04_stream_campaign_<ts>
```

**Runtime budget:** 12 runs × ≈17 s ≈ **3.5 minutes of motion**, plus
launch, preflight and teardown — comfortably inside the ~30–40 min window
after which this simulator is **known** to degrade (`docs/HANDOFF_M3.md`:
gripper actions that completed in <1 s fresh took 60–90 s or hung after heavy
testing, with a clean process census). Per-run settle time is recorded so
degradation is visible rather than silent, and a fresh instance is used for
anything load-bearing.

**Message counts, confirmed offline against the real adapter:** S0 = 1, S1 =
501, S2 = 1001, S3 = 269 TRACK + exactly 1 stop. Publication spans the 10.0 s
**motion**, not the 11.5 s recording window — the trailing window exists to
record the settle.

---

## 7. Next authorized milestone

**Authorized now — local implementation and offline testing only:**

1. ✅ The three runtime wrappers — **done**, 2026-11-29.
2. ✅ Offline tests for them — **done**, 208 checks; 2051 across all five
   suites, 0 failures.
3. ✅ This file — **done**.
4. **Review and approve `CS04_STREAMING_CONTRACT.md`, then freeze it with a
   manual commit** — the user's decision, not an agent's.

**NOT authorized, and not started:**

- **Any Gazebo execution for CS0.4.** No simulator may be started until the
  contract is approved and manually frozen. No simulator has been started.
- Any `git add`, commit, push, remote modification, author-configuration
  change, AI attribution or co-author trailer.
- Any modification to production code, to `main`, or to historical scripts
  and evidence.
- Any change to `PROJECT_STATE.md`, `HANDOFF.md`, or any historical authority
  section.

**After the freeze**, the next milestone is the **live CS0.4 primary
campaign** (S0–S3, 12 runs) followed by a `CS04_RESULTS.md` written the way
`CS03_RESULTS.md` was: verdict, acceptance table against the §6.2–§6.6
thresholds above, measured results, mechanism, limitations and reproduction,
with every number traceable to an evidence path.

A **supplementary publisher-loss test** is **declared here as permitted
before contract freeze** and is **not yet run**. It would demonstrate the
*passive* brake-tail layer, which S3 does not, and it is **not** a
prerequisite for the primary matrix. The supplementary B0–B7 campaign also
remains available and is likewise not a prerequisite.

---

## 8. Rules this work operated under

- **No production code, no `main`, no historical scripts or evidence
  touched.** All changes are confined to `docs/chunk_safety/` and
  `scripts/chunk_safety/`, which is the same boundary
  `cs04_preflight.py`'s `production_code_unchanged_vs_baseline` gate enforces
  live.
- **Nothing committed, staged or pushed.** The working tree carries the work;
  staging and committing are manual steps for the user.
- **Observed fact, hypothesis and validated conclusion kept separate.**
  Measured values are cited to their evidence path; the CS0.4 contracts'
  predictions are labelled as predictions; the two defects in §5.4 are
  recorded as observed, with the test that observes them named.
- **No simulator was started.** Everything in §5.3 is offline.
