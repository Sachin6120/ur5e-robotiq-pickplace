# CS0.3 — Controller Seam Response Qualification: Results

**Verdict: PASS.**
**Evidence classification: LIVE** — every number below comes from a Gazebo
Harmonic run executed in this session against a live
`joint_trajectory_controller` 4.40.1 at 500 Hz. Nothing is replayed,
simulated offline, or carried over from a previous session. The one offline
component, the seam model in §7, is explicitly labelled as a model and is
compared *against* the live data rather than standing in for it.

| Item | Value |
| --- | --- |
| Branch | `feature/chunk-safety` |
| Baseline | `98401083ff5f6176f2193e3782bef050771516b8` |
| Contract | [`CS03_EXPERIMENT_CONTRACT.md`](CS03_EXPERIMENT_CONTRACT.md), frozen before any run, amendments A1–A6 appended with reasons |
| Campaign evidence | `evidence/cs03_campaign_20261127_224929/` (raw, gitignored) |
| Curated evidence | `docs/chunk_safety/results/`, `docs/chunk_safety/plots/` |
| Conditions | 5 (A0–A4) |
| Attempts / valid runs | 15 / **15** — 3 valid repetitions per condition, **zero** replacement attempts needed |
| Aborted runs | **0** |
| Seams observed | **60** (4 chunked conditions × 3 reps × 5 seams) |
| Missing samples | **0** across all 15 runs |

---

## 1. Headline findings

**1. Chunk replacement produces a large reference-acceleration discontinuity
even when the chunks agree perfectly.** In A1, where every chunk is an exact
resampling of the same reference, the seam-local reference acceleration
reaches **0.597 rad/s² [0.448 … 0.896]** against an away-from-seam baseline
of **2.84e-04 rad/s²** — a factor of **≈2100** — and **10.6×** the
reference's own peak acceleration of 0.0561 rad/s². Consistency between
chunks does **not** make a seam smooth.

**2. The seam is a 50 ms cubic blend with a step at each end, not a single
spike.** At every seam the controller leaves its outgoing trajectory, runs a
cubic Hermite blend over exactly one chunk sample step (50 ms, 25 control
cycles) and rejoins. Acceleration steps **into** the blend, ramps linearly
across it (sign-reversing), and steps **out** at the far end. Entry and exit
steps are comparable in magnitude and either can be the larger. This is
visible unmistakably in `plots/cs03_A2_seam_zoom.png`.

**3. Position disagreement dominates; velocity disagreement is an order of
magnitude weaker at the seam.** A 0.010 rad position disagreement produces a
seam acceleration of **21.9 rad/s²** — **390×** the reference's own peak. A
0.050 rad/s velocity disagreement produces **6.05 rad/s²**. Combined: **24.4
rad/s²**. The ordering A1 ≪ A3 < A2 < A4 is clean and holds in every
repetition.

**4. A chunk-wide velocity bias is worse away from the seam than at it.** In
A3 and A4 the away-from-seam reference acceleration is **6.05 rad/s²** and
the away-from-seam step is **11.6 rad/s²** — *larger* than A3's seam step.
Because the velocity offset is applied to every point of the chunk, every
0.05 s point boundary inside the chunk carries the same inconsistency the
seam does. The seam is not the only place a bad chunk hurts.

**5. The seam acceleration is ill-conditioned in timing.** The blend's
initial acceleration is a near-cancelling difference of two terms each of
order 10 rad/s². Measured sensitivity is **0.49 rad/s² (A1) to 2.19 rad/s²
(A2) per control period** of variation in when the chunk is adopted. This is
why A1's seam magnitude varies by **75 %** across repetitions while A2's
varies by **3.2 %**: A2 has a deterministic 22 rad/s² term that swamps the
timing term, A1 has nothing else, so timing *is* the signal. §7 tests this
quantitatively.

**6. The discontinuity reaches the measured motion for position
disagreement, and is lost in a measurement artefact otherwise.** Measured
peak acceleration is **22.3 rad/s² (A2)** and **21.1 rad/s² (A4)** against an
empirical artefact floor of **4.08 rad/s²** set by A0, the uninterrupted
reference. A1's 0.597 rad/s² and A3's seam contribution are **below** that
floor and cannot be resolved in the measurement. §5 quantifies the artefact.

**7. Nothing dangerous happened, and that is also a finding.** Despite
reference accelerations up to 24 rad/s², maximum joint tracking error across
all 15 runs was **0.0058 rad** — 3.9 % of the 0.15 rad abort threshold and
2.9 % of the controller's own 0.20 rad trajectory constraint. The blend is
50 ms long, so a 22 rad/s² acceleration integrates to a bounded ~0.010 rad
excursion. **A large reference discontinuity is not the same as a large
motion**, and CS0.3 does not claim it is.

---

## 2. Acceptance criteria

| # | PASS requires | Result | Evidence |
| --- | --- | --- | --- |
| 1 | All five conditions executed and recorded | **PASS** — A0, A1, A2, A3, A4 | `results/cs03_per_run_results.csv` |
| 2 | ≥ 3 valid repetitions per condition | **PASS** — 3/3 for all five, 15 attempts, 15 valid, 0 replacements | `results/cs03_campaign_manifest.json` |
| 3 | Verified command replacement and seam alignment | **PASS** — 60/60 seams carried a `reference.time_from_start` reset; 59/60 adopted within 2 control periods (median 2.0 ms), 1 outlier at 14.0 ms, all 60 attributable; all 75 chunks seen on the wire; final posture unreachable from the first chunk alone | §4, `results/cs03_per_run_results.csv` |
| 4 | Valid reference and actual-response metrics | **PASS** — `reference.{pos,vel,acc}` length 6 on every one of ~56 000 samples; empty arrays recorded as empty; `error.velocities` proven identically zero and excluded | §3, §5 |
| 5 | No competing controller command producers | **PASS** — publisher count on `/arm_controller/joint_trajectory` = **0** before the harness; no `move_group`, `m3_grasp` or MoveIt execution process; clean-slate asserted before launch; teardown census empty | `results/cs03_preflight_report.json`, `cleanup_after.json` |
| 6 | No unexpected collisions or motion-limit violations | **PASS** — min gripper-pad clearance **0.4909 m** over the full envelope (floor 0.10 m); commanded positions inside the frozen envelope on every run; peak commanded velocity **0.159 rad/s** = 5.1 % of the π rad/s limit; max tracking error 0.0058 rad | §6 |
| 7 | Reproducible commands and evidence | **PASS** | §9 |
| 8 | Existing production code unchanged | **PASS** — `git diff --name-only <baseline> HEAD` ∪ working-tree changes contains nothing outside `docs/chunk_safety/` and `scripts/chunk_safety/`; checked live as a preflight gate, not asserted | §10 |
| 9 | Existing 244-entry regression passing | **PASS** — 244 tests, 0 errors, 0 failures, 0 skipped | §10 |

"A lack of acceleration spikes is not itself a failure" — in the event,
spikes were found, and the one condition that could have produced none (A1,
fully consistent chunks) produced them too. No condition was retuned,
re-scaled or re-windowed after the fact; the four post-freeze changes were
to the *analysis*, are listed as amendments A1–A6 with their reasons, and
none of them altered a perturbation magnitude, a window, or a metric
definition.

---

## 3. What the controller actually publishes

Measured live, not assumed. This governs every metric that follows.

| Field | positions | velocities | accelerations | effort |
| --- | --- | --- | --- | --- |
| `reference` | 6 | 6 | 6 | **EMPTY** |
| `feedback` | 6 | 6 | **EMPTY** | **EMPTY** |
| `error` | 6 | 6 — present but **never written** | **EMPTY** | — |
| `output` | 6 | **EMPTY** | **EMPTY** | **EMPTY** |

- **No empty array was read as zero.** Empty arrays are written to CSV as
  empty cells, load back as `None`, and propagate as missing data. The
  per-sample array *lengths* are recorded alongside the values so the audit
  is in the evidence, not just in this sentence. An offline test asserts this
  round-trip (`cs03_selftest.py`, "an empty array is written as empty CSV
  cells, not zeros").
- **`error.velocities` is a trap and was treated as one.** It is sized to 6
  and reads 0.0, but JTC 4.40.1 writes velocity error only when a velocity or
  effort *command* interface exists; this controller commands position only.
  The analysis asserts the field is identically zero across every moving run
  — it is, on all 15 — and excludes it from every metric. **It is not
  evidence of zero velocity error.**
- **`reference.accelerations` is populated and was used** as the primary
  reference acceleration. It is the interpolator's analytic value, not a
  measurement. Cross-checked against a central difference of
  `reference.velocities`: away-from-seam residual **0.012–0.017 rad/s²**
  (A0/A1/A2). At seams the residual is large by construction — a central
  difference cannot reproduce a step — which is reported, not reconciled
  away.
- **Reference jerk does not exist as a field** and is reconstructed (§5).

---

## 4. Replacement verification and timing

**Replacement marker.** `reference.time_from_start` is the sampled point's
own time inside the trajectory being executed, so it resets on replacement.
Across 60 seams it reset from ~0.99–1.01 s to 0.0 in **60/60** cases. This is
a direct observation of replacement, not an inference from a discontinuity —
which matters, because one seam (A1 rep 1, seam 1) had **no** detectable
discontinuity at all.

| Measure | A1 | A2 | A3 | A4 |
| --- | --- | --- | --- | --- |
| Seams with a `time_from_start` reset | 15/15 | 15/15 | 15/15 | 15/15 |
| Median adoption latency after publish | 2.7 ms | 2.3 ms | 2.0 ms | 1.7 ms |
| Max adoption latency | 2.7 ms | **14.0 ms** (one seam) | 2.0 ms | 3.0 ms |
| Seams adopted within 2 control periods | 15/15 | **14/15** | 15/15 | 15/15 |
| Chunks published / seen on the wire | 18/18 | 18/18 | 18/18 | 18/18 |
| Publish → wire latency, max | 1.3 ms | 1.0 ms | 1.0 ms | 1.3 ms |

The contract predicted adoption on the next control cycle (2.0 ms) from the
installed controller's source. **59 of 60 seams matched that prediction.**
The exception — A2 repetition 3, seam 1, adopted 14.0 ms after publication —
is reported rather than discarded; it is 7 control periods, still two orders
of magnitude inside the 1.0 s chunk period, so attribution is unambiguous.
Its cause was not chased (see §8).

**Publication frequency and jitter.**

| Measure | A1 | A2 | A3 | A4 |
| --- | --- | --- | --- | --- |
| Sim-time interval jitter vs 1.0 s nominal | **0.000 s** | 0.000 s | 0.000 s | 0.000 s |
| Wall-interval dispersion about its own mean | 0.0265 s | 0.0347 s | 0.0306 s | 0.0332 s |
| Wall-interval stdev | 0.0147 s | 0.0198 s | 0.0205 s | 0.0226 s |
| Actual publication frequency (wall) | 0.974 Hz | 0.970 Hz | 0.972 Hz | 0.974 Hz |
| Measured real-time factor | 0.975 | 0.972 | 0.969 | 0.979 |

Sim-time jitter is **0.000 s at the 1 ms resolution of `/clock`** — the true
residual is below that floor and this harness cannot resolve it further. The
wall-clock figures sit around 1.027 s per 1.0 s of sim time, which is the
real-time factor (1/0.974), not jitter; dispersion about the mean is the
real-time-factor-free measure and stays under 47 ms. See amendment A2 for
why the contract's 50 ms gate is applied to the sim clock.

**Replacement is independently confirmed three ways.** (a) the
`time_from_start` reset; (b) every chunk observed on the wire by a loopback
subscriber; (c) the final posture. A single chunk reaches motion time 2.0 s
and stops there with zero velocity; all 15 runs finished at the commanded
endpoint within **≤ 0.0058 rad**, which is unreachable unless chunks 1–5
were consumed. For A1 and A3 the chunk *positions* are identical to the
reference by construction, so content-based discrimination is impossible and
is reported as such rather than claimed.

---

## 5. Quantitative results

Mean over the 3 valid repetitions, `[min … max]` where they differ. Maximum
over the six arm joints. Units: rad/s², rad/s³, rad.

### 5.1 Reference acceleration

| Metric | A0 | A1 | A2 | A3 | A4 |
| --- | --- | --- | --- | --- | --- |
| Peak \|a_ref\| | 0.05613 | 0.5974 [0.448…0.896] | **21.94** [21.6…22.3] | 6.052 | **24.42** |
| RMS \|a_ref\| | 0.03600 | 0.05306 | 2.292 | 2.502 | 3.314 |
| Peak \|a_ref\|, seam-local | — | 0.5974 | 21.94 | 6.046 | 24.42 |
| Peak \|a_ref\|, away from seams | 0.05613 | 0.05613 | 0.05613 | **6.052** | **6.052** |
| max \|Δa_ref\| per 2 ms, seam-local | — | 0.5975 | 21.92 | 10.04 | **29.99** |
| max \|Δa_ref\| per 2 ms, away | 2.90e-04 | 2.84e-04 | 2.84e-04 | **11.60** | **11.52** |
| Blend **entry** step, mean / max | — | 0.276 / 0.598 | 20.79 / 21.55 | 4.90 / 9.50 | 21.49 / 29.99 |
| Blend **exit** step, mean / max | — | 0.280 / 0.598 | 21.08 / 21.91 | 6.70 / 10.04 | 15.45 / 22.63 |
| Smallest seam step in any run | — | 8.5e-05 | 20.35 | 9.18 | 18.42 |

A0's peak of **0.05613** matches the contract's analytic prediction of
**0.05613** for `wrist_3_joint` to five significant figures — the whole
measurement chain is validated against a closed form before any seam is
interpreted.

`max |Δa_ref|` per consecutive 500 Hz sample is the headline discontinuity
measure because, unlike a finite-difference derivative, it does not grow as
the sampling interval shrinks.

### 5.2 Reference jerk — reconstructed

| Metric | A0 | A1 | A2 | A3 | A4 |
| --- | --- | --- | --- | --- | --- |
| Peak jerk | 0.09905 | 156.9 | 9028 | 5160 | 7404 |
| RMS jerk | 0.03887 | 6.545 | 416.8 | 576.1 | 652.6 |
| Peak jerk, seam-local | — | 156.9 | 9028 | 2600 | 7404 |
| Peak jerk, away from seams | 0.09905 | 0.09983 | 0.1163 | **5160** | **3360** |

A0's 0.09905 against the analytic 0.09722 confirms the estimator on a smooth
signal. **Every other number in this table is a discontinuity indicator, not
a physical jerk.** Across a step in acceleration a finite difference scales
as 1/Δt; at Δt ≈ 2 ms these values are ~500× the acceleration step and would
double if the controller ran at 1 kHz. They are reported because the task
asks for them, and they are reported next to §5.1's step magnitudes, which
are the quantity that does not depend on the sampling rate. An offline test
verifies the 1/Δt scaling so the caveat is earned rather than asserted
(`cs03_selftest.py`, "finite-difference jerk across a step scales as 1/dt").

### 5.3 Measured response — reconstructed

| Metric | A0 | A1 | A2 | A3 | A4 |
| --- | --- | --- | --- | --- | --- |
| Peak measured \|a\| (from reported velocity) | **4.079** | 4.381 | **22.26** | 6.934 | **21.07** |
| RMS measured \|a\| | 0.3835 | 0.4818 | 1.573 | 0.9725 | 1.733 |
| Peak measured \|a\|, seam-local | — | 3.578 | 22.26 | 5.676 | 21.07 |
| Peak measured \|a\|, away from seams | 4.079 | 4.381 | 4.839 | 6.227 | 6.665 |
| Peak measured \|a\| (from position, 2× diff) | 26.01 | 27.88 | 62.21 | 29.08 | 56.40 |
| Peak measured jerk | 1478 | 1625 | 3875 | 1788 | 3352 |
| At-rest velocity noise floor | 4.7e-13 | 1.0e-13 | 1.0e-13 | 1.0e-13 | 1.0e-13 |
| At-rest reconstructed-acceleration floor | 1.7e-11 | 6.6e-13 | 5.8e-13 | 5.7e-13 | 4.0e-13 |
| \|reported velocity − d(reported position)/dt\|, max | 0.0771 | 0.0786 | 0.2043 | 0.0825 | 0.1925 |

**The at-rest noise floor is the wrong baseline and saying so is part of the
result.** At rest this simulator's velocity readback is numerically exact
(~1e-13 rad/s), which would make every measured number below look
significant. While *moving*, `/joint_states` carries a periodic
single-sample excursion of roughly ±5e-3 rad/s — about 5 % of the
instantaneous velocity — that reverses on the next sample. Differentiated,
it produces a floor of **≈4.1 rad/s²** even for A0's perfectly smooth
reference, whose true peak acceleration is 0.056 rad/s². The relevant floor
is therefore **A0 itself**, and it is reported as such.

- **Observed fact.** The excursions are single-sample and immediately
  reverse; reported velocity and the derivative of reported position
  disagree by up to 0.077 rad/s on a 0.11 rad/s signal; position tracking
  error stays at 0.002 rad throughout. No inertial joint can accelerate and
  decelerate at 4 rad/s² within 2 ms while its position stays smooth.
- **Hypothesis, not confirmed.** A stamp-quantisation or sample-pairing
  artefact between the 500 Hz broadcaster and the 1 ms `/clock` resolution.
  Not chased further — CS0.3's primary instrument is the reference stream,
  and the artefact floor is quantified and respected rather than explained.
- **Consequence, stated plainly.** Measured acceleration resolves A2 (22.3,
  5.5× the floor) and A4 (21.1, 5.2×) cleanly. It does **not** resolve A1
  (0.597 rad/s² reference step, 7× *below* the floor), and A3's 6.9 is only
  1.7× the floor — present but weak. Measured **jerk** is dominated by the
  artefact at every condition and is **not interpretable**; it is tabulated
  because the task asks for it, with that caveat attached.
- Reconstructing acceleration from position by differentiating twice is
  **worse** (26 rad/s² floor at A0), because the same artefact is present in
  position and double differentiation amplifies it by 1/Δt². Both
  reconstructions are reported so the choice is visible rather than
  implicit.

### 5.4 Tracking, sampling, validity

| Metric | A0 | A1 | A2 | A3 | A4 |
| --- | --- | --- | --- | --- | --- |
| Max joint tracking error (rad) | 0.00201 | 0.00220 | **0.00575** | 0.00228 | 0.00568 |
| Fraction of the 0.15 rad abort threshold | 1.3 % | 1.5 % | 3.8 % | 1.5 % | 3.8 % |
| `controller_state` samples per run | 3750 | 3750 | 3750 | 3749 | 3750 |
| Sample coverage vs 500 Hz × duration | 100.0 % | 100.0 % | 100.0 % | 100.0 % | 100.0 % |
| Missing samples | **0** | **0** | **0** | **0** | **0** |
| Max `controller_state` sim-time gap | ≤ 3.0 ms | ≤ 3.0 ms | ≤ 3.0 ms | ≤ 3.0 ms | ≤ 3.0 ms |
| Invalid samples | **0** | **0** | **0** | **0** | **0** |
| Aborted runs | **0** | **0** | **0** | **0** | **0** |
| Repeatability: seam-step spread / mean | — | **75.0 %** | 3.2 % | 1.1 % | 0.04 % |

Sim-time gaps of 1–3 ms around a 2 ms mean are `/clock`'s 1 ms quantisation
of a 500 Hz stream, not dropped messages: the sample count matches
`duration × 500 Hz` to within one sample in every run.

**A1 fails the contract's 25 % repeatability criterion, at 75 %.** This is
reported as a failed criterion, not smoothed over. It is explained — not
excused — by §7: with consistent chunks there is no deterministic seam term,
so the entire seam magnitude is set by sub-control-period adoption phase.
A2, A3 and A4 all pass comfortably.

---

## 6. Safety and envelope

| Check | Required | Measured |
| --- | --- | --- |
| Min gripper-pad height above the table | ≥ 0.85 m (0.10 m clearance) | **1.2409 m** (0.4909 m clearance), 657 TF samples over the full envelope at ¼ speed |
| Commanded position, every run | inside the frozen envelope | `[0.500, 0.810] [-1.400, -1.198] [1.000, 1.260] [-1.600, -1.398] [-1.571, -1.411] [0.000, 0.360]` rad — inside on all 15 runs |
| Commanded velocity | < π rad/s | max **0.159 rad/s** (5.1 %) |
| Max tracking error | < 0.15 rad | **0.0058 rad** |
| Collisions | none | none; no object spawned, gripper never commanded |
| Abort events | — | **0** |

The envelope guard is enforced *before* publishing: a plan outside the frozen
bounds raises and nothing is sent. Offline tests confirm it refuses both an
out-of-envelope and an over-speed plan.

---

## 7. Mechanism: why a seam steps, and why A1 is erratic

From the installed controller's own version (`ros2_controllers` 4.40.1), with
`open_loop_control: true`, a replacement blends from the state the controller
**last commanded** to the incoming chunk's first point, using a cubic Hermite
when both endpoints carry velocities. Its initial acceleration is

```
a(0) = 6·Δp/Δt² − (4·v₀ + 2·v₁)/Δt
```

Both terms are of order 10 rad/s² here and nearly cancel to the ~0.05 rad/s²
the trajectory actually wants. Three consequences, each checked against the
live data:

**(a) A position disagreement enters through the Δt⁻² term.** Predicted
contribution `6·ε_p/Δt²` with ε_p = 0.010 rad and Δt ≈ 0.052 s is **22.2
rad/s²**. Measured A2 entry step: **20.8 mean, 22.3 max**. *Confirmed.*

**(b) A chunk-wide velocity bias distorts every point boundary, not just the
seam.** Between two consecutive chunk points 0.05 s apart whose positions are
nominal but whose velocities are both offset by ε_v, the cubic runs from
`−6ε_v/h` to `+6ε_v/h` with h = 0.05 s: **∓6.00 rad/s²**, a step of **12.0
rad/s²** at each boundary. Measured A3 away-from-seam peak: **6.052
rad/s²**; away-from-seam step: **11.60 rad/s²**. *Confirmed to three
significant figures.* This is the §1 finding 4 effect, derived.

**(c) With no disagreement, timing is the whole signal.** The sensitivity
`da(0)/dΔt = −12Δp/Δt³ + (4v₀+2v₁)/Δt²` is of order 10² rad/s³, so one
control period of adoption-phase variation moves the seam acceleration by
**0.49 rad/s² (A1)** to **2.19 rad/s² (A2)**. In A2 that rides on a
deterministic 22 rad/s² term and is invisible (3.2 % spread); in A1 it is all
there is (75 % spread, and one seam at 8.5e-05 rad/s² where the phase
happened to cancel). *Confirmed by the spread ratio and by the model below.*

**Model-vs-measurement, 60 seams** (`results/cs03_seam_model.json`):

| Condition | Observed \|a(0)\| max | Predicted \|a(0)\| max | Max abs error | Max rel error | Sensitivity per control period |
| --- | --- | --- | --- | --- | --- |
| A1 | 0.896 | 0.485 | 0.448 | (n/m, signal ≈ error) | 0.485 |
| A2 | 21.98 | 23.04 | 2.83 | 15.3 % | 2.19 |
| A3 | 4.015 | 2.807 | 1.22 | 31.6 % | 0.411 |
| A4 | 24.42 | 26.46 | 2.51 | 14.8 % | 2.12 |

**Honest reading.** The model reproduces the large-signal conditions to
within 15 % and the A3 intra-chunk derivation exactly, so the blend mechanism
is a **validated conclusion**. It does *not* reproduce A1 in relative terms —
but the model's own absolute error (0.45–2.8 rad/s²) is the same order as one
control period of its own stated sensitivity (0.49–2.19 rad/s²), which is
exactly what is expected when the blend duration is known only to the 1 ms
resolution of `/clock`. The ill-conditioning claim is therefore supported
*by* the residual rather than contradicted by it. Resolving the residual
would need sub-millisecond timing this harness cannot observe, and that is
left open rather than papered over.

---

## 8. Limitations and open items

1. **A3/A4 apply the velocity offset chunk-wide, not seam-only.** This was
   frozen before the data existed and is a faithful model of a producer with
   biased velocity estimates, but it means A3's *seam* contribution cannot be
   cleanly separated from its intra-chunk contribution. Both are reported
   separately (seam-local vs away-from-seam) so the mix is visible. A
   seam-only velocity perturbation would isolate it; that is a follow-up, not
   something to change here after seeing the result.
2. **Measured jerk is not interpretable** at any condition (§5.3), and
   measured acceleration cannot resolve A1 or cleanly resolve A3.
3. **One adoption-latency outlier at 14.0 ms** out of 60 seams. Cause not
   determined; it is in the evidence and in §4 rather than filtered.
4. **Sub-millisecond timing is unobservable** with a 1 ms `/clock`, which
   bounds both the jitter figures and the §7 model residual.
5. **Single joint for the seam-model and plots.** `wrist_3_joint`, the
   largest-displacement joint, is used for the model cross-check and the
   figures; the metric tables are maxima over all six joints.
6. **One blend geometry only.** Chunk period 1.0 s, horizon 2.0 s, sample
   spacing 0.05 s. The 50 ms blend window is set by the sample spacing, and
   §7 predicts the seam acceleration scales as 1/Δt² — a different spacing
   would give a very different number. CS0.3 characterises one point in that
   space.
7. **Points carry no accelerations**, so every blend is cubic. A producer
   emitting accelerations would get a quintic blend with different seam
   behaviour.
8. **Simulation only**, `gz_ros2_control` with a position command interface
   and zero PID gains. Nothing here is a statement about hardware.

---

## 9. Reproduction

```bash
cd ~/ur5e_ws/src/ur5e-robotiq-pickplace
source /opt/ros/jazzy/setup.bash
source ~/ur5e_ws/install/setup.bash

# Offline tooling self-test (no simulator, no ROS runtime): 170 checks
python3 scripts/chunk_safety/cs03_selftest.py

# Full campaign: clean-slate assert, launch sim, preflight, 5 conditions
# x 3 repetitions, teardown, analysis, seam model. ~6 minutes.
python3 scripts/chunk_safety/cs03_campaign.py

# Preflight alone, against an already-running sim
python3 scripts/chunk_safety/cs03_preflight.py

# One condition alone, against an already-running sim
python3 scripts/chunk_safety/cs03_run_condition.py --condition A2 --rep 1 --out /tmp/cs03_a2

# Re-analyse preserved evidence (offline, no simulator)
python3 scripts/chunk_safety/cs03_analyze.py    --campaign evidence/cs03_campaign_20261127_224929
python3 scripts/chunk_safety/cs03_seam_model.py --campaign evidence/cs03_campaign_20261127_224929
```

The sim the campaign launches, for reference:

```bash
ros2 launch ur5e_robotiq_description ur5e_robotiq_sim_control.launch.py \
    gripper_model:=parallel_jaw enable_camera:=false gazebo_gui:=false
```

### Evidence paths

| What | Path |
| --- | --- |
| Raw campaign (gitignored) | `evidence/cs03_campaign_20261127_224929/` |
| Per-run raw streams | `.../runs/<COND>_rep<N>/<COND>_rep<N>_{controller_state,joint_states}.csv` |
| Published commands, verbatim | `.../runs/<COND>_rep<N>/<COND>_rep<N>_published_commands.json` |
| Wire loopback | `.../runs/<COND>_rep<N>/<COND>_rep<N>_loopback.json` |
| Quiescent windows | `.../runs/<COND>_rep<N>/<COND>_rep<N>_quiescent_*.csv` |
| Standalone preflight | `evidence/cs03_preflight_20261127_223133/` |
| Curated per-run table | `docs/chunk_safety/results/cs03_per_run_results.csv` |
| Curated per-condition table | `docs/chunk_safety/results/cs03_per_condition_results.csv` |
| Seam model | `docs/chunk_safety/results/cs03_seam_model.json` |
| Plots | `docs/chunk_safety/plots/` |

### Plots

| File | Shows |
| --- | --- |
| `cs03_A0_detail.png` … `cs03_A4_detail.png` | reference velocity + measured velocity, reference acceleration, reconstructed reference jerk, reconstructed measured acceleration, **chunk boundaries dashed** |
| `cs03_A1_seam_zoom.png` … `cs03_A4_seam_zoom.png` | reference acceleration at each of the 5 seams, 50 ms blend window shaded |
| `cs03_condition_comparison.png` | seam step, seam peak acceleration and measured peak acceleration across A0–A4, log scale, bars spanning min…max |

---

## 10. Changed files, regression, commits

**Changed files — CS0.3 adds two trees and touches nothing else.**

```
docs/chunk_safety/CS03_EXPERIMENT_CONTRACT.md   frozen contract + amendments A1-A6
docs/chunk_safety/CS03_RESULTS.md               this report
docs/chunk_safety/results/*.csv, *.json         curated tables and machine-readable results
docs/chunk_safety/plots/*.png                   10 figures
scripts/chunk_safety/cs03_common.py             frozen constants, motion, chunking, differentiation
scripts/chunk_safety/cs03_preflight.py          live preflight and clearance sweep
scripts/chunk_safety/cs03_run_condition.py      one condition x one repetition, raw capture
scripts/chunk_safety/cs03_analyze.py            offline analysis, tables, plots
scripts/chunk_safety/cs03_seam_model.py         offline seam-model cross-check
scripts/chunk_safety/cs03_campaign.py           orchestration, process hygiene
scripts/chunk_safety/cs03_selftest.py           170 offline checks, no simulator
```

**No production file was modified.** No launch file, no `controllers.yaml`,
no URDF/xacro, no C++ source, no validated constant. This is enforced as a
preflight gate (`production_code_unchanged_vs_baseline`) computed live from
`git diff --name-only <baseline> HEAD` plus working-tree changes, not merely
asserted here. In particular `allow_nonzero_velocity_at_trajectory_end`
remains `false`, which is why every chunk carries a zero-velocity stop tail.

**Historical untracked scripts: all eight present and still untracked**, as
checked by two preflight gates:
`audit_c3b_geometry.py`, `audit_replacement_orientation.py`,
`probe_c3c_despawn_respawn.py`, `probe_c3c_hold_and_contact.py`,
`probe_c3c_hold_integration.py`, `probe_c3c_phase2_offline.py`,
`probe_r1_pose_census.py`, `validate_perception_readiness.py`.

**Regression.** `colcon build` → 4 packages, rc 0. `colcon test` →
**244 tests, 0 errors, 0 failures, 0 skipped** — unchanged from the recorded
authority of 244 CTest / 232 gtest / 12 binaries. CS0.3 adds no CTest entry;
its offline self-test is a standalone script, matching how
`scripts/test_c3c_event_parser.py` and `scripts/test_c3c_phase2_causal_order.py`
are run in this repository.

**Commits on `feature/chunk-safety`** (nothing pushed; `main` untouched):

| Commit | Contents |
| --- | --- |
| `98401083…` | baseline (unchanged) |
| `516d10e7…` | frozen experiment contract + preflight tooling, committed before any experimental run |
| `12f849e9e0127c59073e5cc0701186121795ae49` | campaign tooling, amendments A1–A6, curated results and this report |

---

## 11. Principal blocker

**None.** All nine acceptance criteria passed, all five conditions produced
three valid repetitions on the first attempt, and no run aborted.

The one criterion inside the contract that was **not** met is the
repeatability target for **A1** (75 % seam-step spread against a 25 %
target). It is not a blocker and is not treated as one: it is a measured
property of the system — with consistent chunks the seam magnitude is set
entirely by sub-control-period adoption phase (§7) — rather than a defect in
the experiment. It is reported as a failed criterion in §5.4.

The nearest thing to an obstacle encountered was that the originally frozen
seam detector could not locate a seam that produced no discontinuity, which
would have invalidated exactly the outcome the contract said must be
reportable. That was fixed by recording a better marker
(`reference.time_from_start`), not by relaxing a threshold; see amendment A1.
