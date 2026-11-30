# CS0.4 SUPPLEMENTARY — Controller Seam-Response Characterisation: Experiment Contract

> ## SCOPE CORRECTION — 2026-11-29
>
> **This campaign is SUPPLEMENTARY characterisation. It is NOT a prerequisite
> for CS0.4, and it does not qualify a streaming architecture.**
>
> The primary CS0.4 contract is **`CS04_STREAMING_CONTRACT.md`** (conditions
> S0–S3). Read that one for the streaming execution qualification: rolling
> `JointTrajectory` publication at 50/100 Hz, upstream command-staleness
> detection, and bounded stopping with verified settling.
>
> **Nothing below this banner has been changed.** The nine conditions, every
> constant, every prediction, every threshold, and all of the tooling
> (`cs04_common.py`, `cs04_run_condition.py`, `cs04_campaign.py`,
> `cs04_analyze.py`, `cs04_synthetic.py`, `cs04_preflight.py`,
> `cs04_selftest.py`, `cs04_pipeline_test.py`) are preserved exactly as they
> were. The document's original H1 read "Streaming Execution Qualification";
> only that heading and this banner were added or amended, because the title
> named a scope the experiment does not have. Its filename is unchanged, since
> the tooling records it by name.
>
> **What this campaign actually measures** — and it does so well — is the
> **controller's blend response to a commanded disagreement**, by sweeping the
> blend window Δt, the seam rate P, and the disagreement ε_p. Its own §0 line
> is accurate: *"Classification: **Characterisation only**"*.
>
> **Why it is not a streaming qualification.** It has no upstream command
> source: `cs04_run_condition.run_one()` builds the whole plan with
> `build_plan()` **before publishing anything** and then replays it on a
> sim-time grid at `t₀ + k·P`. It therefore has no notion of command
> staleness and no watchdog. Its lookahead is not a free parameter — each
> chunk's first point sits exactly one sample spacing ahead, so lookahead
> **is** Δt by construction, and the independent lookahead that a rolling
> adapter has cannot be expressed here.
>
> **One carried-over sentence does not survive the move to streaming.** This
> contract's §2.3 states that the chunk sample spacing "*is* the duration the
> controller interpolates across". That is true here, where lookahead equals
> spacing. In a rolling adapter the blend window is the **lookahead**, not the
> waypoint spacing. Seam acceleration scales as 1/window², so applying this
> contract's sentence to a 100 ms-lookahead / 10 ms-waypoint stream mispredicts
> the seam by **100×**. `CS04_STREAMING_CONTRACT.md` §0 and §1 carry the
> correction; the primary adapter enforces it in code.
>
> Both campaigns remain valid; they answer different questions. Neither gates
> the other. See `CS04_STREAMING_CONTRACT.md` §8 for the side-by-side.

**Status: DRAFT, NOT YET FROZEN.** This document is written before any CS0.4
run exists. It becomes the frozen contract at the commit that records it, in
the same way `516d10e` froze CS0.3 before any CS0.3 run. Until then every
number in it is a design decision open to challenge, not a result.

**Nothing in this document reports a measurement.** Every quantitative figure
below is either (a) carried over from CS0.3's delivered evidence, cited to it,
or (b) an *advance prediction* derived from a model, explicitly labelled as a
prediction. CS0.4 has produced no data at the time of writing.

| Item | Value |
| --- | --- |
| Milestone | CS0.4 — Streaming Execution Qualification |
| Predecessor | CS0.3 — Controller Seam Response Qualification (verdict **PASS**, 9/9 acceptance criteria; see below for the one non-gate criterion it did not meet) |
| Branch | `feature/chunk-safety` |
| Baseline | `98401083ff5f6176f2193e3782bef050771516b8` |
| CS0.3 head this builds on | `97d0ed98e280ae95db813400787e8fd10296059b` |
| Scope | Continuous streaming rate sweep: chunk sample spacing and chunk period |
| Classification | **Characterisation only** — no smoothing, no safety zones, no controller change, no production edit |
| Tooling | `scripts/chunk_safety/cs04_*.py` |

---

## 0. What CS0.3 established, and what it left open

CS0.4 is built on CS0.3's delivered evidence. The relevant carried-over
facts, each a **validated conclusion** of CS0.3 with its citation:

| Carried-over fact | Value | Source |
| --- | --- | --- |
| Controller | `joint_trajectory_controller` 4.40.1, 500 Hz, `open_loop_control: true`, position command interface | `CS03_RESULTS.md` §3, `results/cs03_preflight_report.json` |
| Control period | 2.0 ms | ibid. |
| A replacement blends via a cubic Hermite over one chunk sample step | blend window = chunk sample spacing | `CS03_RESULTS.md` §1 finding 2, §7 |
| Blend initial acceleration | `a(0) = 6·Δp/Δt² − (4v₀ + 2v₁)/Δt` | `CS03_RESULTS.md` §7, `cs03_seam_model.py` |
| Model reproduces large-signal seams | within 15 % over 60 seams | `CS03_RESULTS.md` §7 table |
| — of which the blend-offset bias (§6.4) accounts for | 7.7 pp at Δt_eff = 52 ms | derived here; CS0.3 compared `a(τ_sample)` against `a(0)` |
| Seam acceleration at ε_p = 0.010 rad, Δt ≈ 0.052 s | 22.3 rad/s² measured, 22.2 predicted | `CS03_RESULTS.md` §7(a) |
| Measured-acceleration artefact floor | 4.08 rad/s² (from A0, uninterrupted) | `CS03_RESULTS.md` §1 finding 6, §5.3 |
| Max joint tracking error, all 15 runs | 0.0058 rad (3.9 % of the 0.15 rad abort threshold) | `CS03_RESULTS.md` §1 finding 7, §6 |
| Min gripper-pad clearance over the envelope | 0.4909 m against a 0.10 m floor | `CS03_RESULTS.md` §6, `cs03_preflight.py` clearance sweep |
| `reference.{pos,vel,acc}` populated; `reference.effort`, `feedback.acc`, `error.acc`, `output.vel/acc` EMPTY | — | `CS03_RESULTS.md` §3 |
| `error.velocities` is sized 6 and reads 0.0 but is **never written** by this controller | not evidence of zero velocity error | `CS03_RESULTS.md` §3 |
| Adoption latency, 60 seams | 59/60 within 2 control periods, median 2.0 ms, one outlier at 14.0 ms (cause undetermined) | `CS03_RESULTS.md` §4 |
| `/clock` quantisation | 1 ms — bounds all timing resolution | `CS03_RESULTS.md` §8 item 4 |

**CS0.3's verdict was PASS on all nine acceptance criteria.** One criterion
inside its contract was not met: §6.3's repeatability target, which CS0.3
explicitly defined as *"reported, not a gate"*. Condition A1 (consistent
chunks) showed a 75.0 % seam-step spread against a 25 % target
(`CS03_RESULTS.md` §5.4, §11). CS0.3 explained this as adoption-phase
dominance: with consistent chunks there is no deterministic seam term, so
sub-control-period timing *is* the whole signal. That explanation was
supported by its §7 sensitivity model but rests on **5 seams × 3 repetitions
= 15 seams for A1**, which is too few to characterise a distribution.

The open items CS0.3 declared (`CS03_RESULTS.md` §8) that CS0.4 addresses:

- **§8 item 6 — "One blend geometry only."** Chunk period 1.0 s, horizon
  2.0 s, sample spacing 0.05 s. CS0.3 states: *"the 50 ms blend window is set
  by the sample spacing, and §7 predicts the seam acceleration scales as
  1/Δt² — a different spacing would give a very different number. CS0.3
  characterises one point in that space."* **This is the prediction CS0.4
  exists to test.**
- **§8 item 2 / §1 finding 6 — measured acceleration could not resolve A1 or
  cleanly resolve A3** against the 4.08 rad/s² artefact floor. If 1/Δt²
  holds, CS0.4's smallest spacing puts the seam an order of magnitude above
  that floor, so the discontinuity becomes resolvable *in the measurement*
  and not only in the reference.
- **The A1 repeatability shortfall.** CS0.4's condition B6 produces 39 seams
  per repetition of fully consistent chunks, 117 across three repetitions —
  a sample large enough to report the *distribution* that CS0.3's 25 %
  spread criterion was trying to summarise. CS0.4 does **not** relax, retune
  or restate CS0.3's criterion, and does not retroactively convert its
  failure into a pass.

Explicitly **not** addressed by CS0.4, deferred with reasons:

- **Seam-only velocity isolation** (`CS03_RESULTS.md` §8 item 1). CS0.4 holds
  the velocity disagreement at **zero** in every condition, so the sweep is
  single-factor. Mixing it in would reintroduce exactly the
  seam-vs-intra-chunk confound CS0.3 flagged.
- **Quintic blends** (§8 item 7). Every CS0.4 point carries positions and
  velocities and no accelerations, identical to CS0.3, so the interpolation
  path stays cubic and the only thing that changes is its duration.
- **Hardware** (§8 item 8). Simulation only.
- **Sub-millisecond timing** (§8 item 4). Still unobservable. CS0.4 does not
  claim to resolve it; §6.4 states what that costs.

---

## 1. System under test — to be observed, not assumed

CS0.4 re-measures, as live preflight gates, everything CS0.3 measured. It
inherits no runtime fact. The table in §0 records what CS0.3 found so that a
CS0.4 preflight disagreement is visible as a disagreement rather than
silently becoming the new truth.

Preflight (`cs04_preflight.py`) must establish, live, before any
experimental run:

1. `arm_controller` is `active`, update rate 500 Hz, `open_loop_control`
   true, `allow_nonzero_velocity_at_trajectory_end` false, and the effective
   parameter dump is recorded verbatim.
2. Publisher count on `/arm_controller/joint_trajectory` is **0** before the
   harness connects; no `move_group`, `m3_grasp`, or MoveIt execution
   process exists. Clean slate asserted, not assumed.
3. Field population of `/arm_controller/controller_state` — which arrays are
   populated and which are empty — recorded as measured lengths.
4. `error.velocities` is identically zero across a moving window, and is
   therefore excluded from every metric, for the reason CS0.3 recorded.
5. A clearance sweep over the **full commanded envelope** at one quarter
   speed, sampling `world → pad_fixed_link` and `world → pad_moving_link`
   from TF. CS0.3 measured 0.4909 m minimum clearance over an envelope
   **identical** to CS0.4's (same P0, same Δ, same maximum position
   perturbation — see §2.1). That is the expected result, not a substitute
   for measuring it.
6. `/clock` is live and its quantisation is measured, not assumed to be 1 ms.

A preflight that does not pass stops the campaign. No condition runs.

---

## 2. Frozen experiment definition

### 2.1 Posture, displacement and envelope — unchanged from CS0.3

Deliberately identical to `CS03_EXPERIMENT_CONTRACT.md` §2.1, so that the
collision-free envelope evidence is directly comparable and the sweep is the
only thing that changes:

- **P0** = `config/scene.yaml` → `milestones.m1.goal_positions` =
  `[0.5, -1.2, 1.0, -1.4, -1.5708, 0.0]` rad, read at runtime, never
  hardcoded.
- **Δ** = `[+0.30, -0.20, +0.25, -0.20, +0.15, +0.35]` rad.
- **Envelope**, per joint:
  `[min(P0, P0+Δ) - 0.060, max(P0, P0+Δ) + 0.060]` rad.
- Maximum position perturbation is **0.010 rad**, the same as CS0.3's, so the
  envelope is unchanged and the 0.060 rad margin still covers it.

### 2.2 Reference motion — slower than CS0.3

`q_ref(t) = P0 + Δ·s(t/T)` with `s(τ) = 10τ³ − 15τ⁴ + 6τ⁵`, identical in form
to CS0.3, but **T = 10.0 s** rather than 6.0 s. The same displacement over a
longer time means the reference is *more* conservative than CS0.3's in every
derivative, while leaving room for up to 39 seams in a single run.

Analytic peaks (largest-displacement joint, `wrist_3_joint`, Δ = +0.35 rad):

| Quantity | CS0.3 (T = 6.0 s) | CS0.4 (T = 10.0 s) | Ratio |
| --- | --- | --- | --- |
| peak \|q̇_ref\| | 0.10938 rad/s | **0.06563 rad/s** | 0.60 |
| peak \|q̈_ref\| | 0.05613 rad/s² | **0.02021 rad/s²** | 0.36 |
| peak \|q⃛_ref\| | 0.09722 rad/s³ | **0.02100 rad/s³** | 0.22 |

Peak reference velocity is 2.1 % of the π rad/s joint limit. As in CS0.3,
`ṡ = s̈ = 0` at both ends, so the uninterrupted reference has no acceleration
step at start or end and any step in the data is attributable to the
controller or to a seam.

Recording continues **1.5 s** past the last chunk publication.

### 2.3 The two factors being swept, and why they are separated

CS0.3 fixed both. They do different things, and conflating them is the
single easiest way to get this experiment wrong:

- **Chunk sample spacing Δt** sets the **blend window**. The incoming chunk's
  first point sits one Δt ahead of its arrival, so Δt *is* the duration the
  controller interpolates across. Per CS0.3 §7 it therefore sets the seam
  acceleration **magnitude**.
- **Chunk period P** sets **how often** a seam occurs. It does not change the
  blend geometry at all. It sets the seam **rate**.

CS0.4 sweeps them **orthogonally**: a spacing sweep at fixed period, and a
period sweep at fixed spacing. The prediction that the period sweep leaves
the seam magnitude unchanged is as falsifiable as the 1/Δt² prediction, and
is the reason the two are not varied together.

**Horizon is tied to period: H = 2·P**, exactly as in CS0.3 (1.0 s / 2.0 s).
This holds the *fraction of a chunk consumed before replacement* fixed at
50 % across the whole period sweep, so a rate effect cannot be confused with
an overlap-fraction effect. It also guarantees every replacement is a genuine
overlapping replacement and never an append.

### 2.4 Condition matrix

Nine conditions. ε_p is the position disagreement applied to odd-indexed
chunks; the velocity disagreement is **zero everywhere** (§0).

| Cond | P (s) | H (s) | Δt (s) | Δt in control cycles | ε_p (rad) | Chunks | Seams/run | Points/chunk | Role |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **B0** | — | — | 0.05 | 25 | — | 1 | 0 | 200 | uninterrupted baseline; re-measures the artefact floor |
| **B0b** | — | — | 0.01 | 5 | — | 1 | 0 | 1000 | spacing control: is the floor a property of the measurement chain, not of Δt? |
| **B1** | 1.0 | 2.0 | 0.05 | 25 | 0.010 | 10 | 9 | 40 | spacing-sweep anchor; the CS0.3-A2 geometry at T = 10 s |
| **B2** | 1.0 | 2.0 | 0.02 | 10 | 0.010 | 10 | 9 | 100 | spacing sweep |
| **B3** | 1.0 | 2.0 | 0.01 | 5 | 0.010 | 10 | 9 | 200 | spacing sweep, 1/Δt² extreme |
| **B4** | 0.5 | 1.0 | 0.05 | 25 | 0.010 | 20 | 19 | 20 | period sweep, 2× seam rate |
| **B5** | 0.25 | 0.5 | 0.05 | 25 | 0.010 | 40 | 39 | 10 | period sweep, 4× seam rate |
| **B6** | 0.25 | 0.5 | 0.05 | 25 | **0** | 40 | 39 | 10 | consistent chunks at high seam count — the A1 distribution |
| **B7** | 1.0 | 2.0 | 0.01 | 5 | **0.002** | 10 | 9 | 200 | ε_p linearity at fixed Δt, against B3 |

- **Spacing sweep**: B1 → B2 → B3, Δt = 0.05 → 0.02 → 0.01 s, a 5× range in
  Δt and a predicted 25× range in seam acceleration, with P and ε_p held.
- **Period sweep**: B1 → B4 → B5, P = 1.0 → 0.5 → 0.25 s — a 4.0× range in
  period and a 4.33× range in seam count (9 → 19 → 39, since
  seams = T/P − 1), with Δt and ε_p held.
- **B6 vs B5**: identical geometry, ε_p removed. The only difference is
  whether a deterministic seam term exists.
- **B7 vs B3**: identical geometry, ε_p 5× smaller. Tests linearity in ε_p at
  fixed Δt, which the same formula must predict.
- **B0b vs B0**: no seams in either; separates a spacing artefact from a seam
  effect before any seam is interpreted.

**3 valid repetitions per condition → 27 runs, 399 seams**
(0+0+9+9+9+19+39+39+9 = 133 per repetition × 3), against CS0.3's 60.

Floors and ceilings on the swept values, and why:

- **Δt ≥ 0.010 s.** At 0.010 s the blend spans 5 control cycles, the fewest
  at which the controller's interpolation is still resolved by more than a
  handful of samples. Below that the measurement cannot see the blend shape
  at all, only its endpoints.
- **P ≥ 0.25 s.** At H = 2P = 0.5 s and Δt = 0.05 s a chunk holds 10 points;
  fewer than that and the chunk stops resembling a streamed horizon. P is
  also 125 control periods, far above the harness's 2 ms publish loop.
- **Δt ≤ 0.05 s and P ≤ 1.0 s** — CS0.3's values, retained as the anchor of
  both sweeps so CS0.4 can be compared to CS0.3 at one shared point.

### 2.5 Chunk construction — unchanged rules, swept parameters

Identical in every respect to `CS03_EXPERIMENT_CONTRACT.md` §2.4 except that
P, H and Δt take the values in §2.4 above:

- Chunk k contains the reference sampled at Δt spacing over motion time
  `t_k + Δt … t_k + H`, expressed as `time_from_start` relative to its own
  arrival, where `t_k = k·P`. The first point sits one Δt ahead of arrival;
  that window is the seam under test.
- **Mandatory zero-velocity stop tail.** `allow_nonzero_velocity_at_trajectory_end`
  is false and CS0.4 may not edit production `controllers.yaml`, so the last
  point of every chunk has its velocity zeroed, positions untouched. With
  H = 2P the tail always lies a full P beyond the replacement point, so it
  cannot influence any seam metric — the same argument CS0.3 made, preserved
  by construction rather than by coincidence.
- **Point content**: positions and velocities, **no accelerations**, in every
  condition. The interpolation path is cubic everywhere.
- **Perturbation on odd-indexed chunks only** (k = 1, 3, 5, …), so the
  commanded path alternates about the reference, every seam carries exactly
  ε_p, and the motion does not drift. Chunk 0 is unperturbed in every
  condition, so all nine conditions begin identically. The stop tail is
  zeroed *after* perturbation, so it is never perturbed.
- `header.stamp = 0` on every message — the controller's start-now mode, what
  a streaming producer would use. The accepted cost is that publish jitter
  becomes trajectory-time-base jitter, so both a `/clock` sim time and a
  monotonic wall clock are recorded for every published message and the
  realised jitter is reported, never assumed.
- A loopback subscriber on `/arm_controller/joint_trajectory` records the
  arrival time of every message the harness sends, so wire delivery is
  evidence.

### 2.6 Identical starting conditions

Before **every** repetition, in order, unchanged from CS0.3 §2.2:

1. Assert `arm_controller` is still `active`.
2. Publish a single-message quintic home trajectory from the measured current
   posture to P0, duration 3.0 s, 0.05 s spacing, zero velocity at both ends.
3. **Measured settle, never a fixed sleep:** wait until
   `max_j |q_meas − P0| ≤ 1.0e-3 rad` **and** `max_j |q̇_meas| ≤ 1.0e-3 rad/s`
   hold continuously for 0.5 s, timeout 15 s + 3 s. A repetition that fails
   to settle is recorded invalid and is **not** silently retried.
4. Record a 0.5 s quiescent window as the measured-velocity noise floor.

Per-run settle time is recorded as a simulator-health signal, so degradation
is visible rather than silent.

### 2.7 Seam detection

As amended in CS0.3 (its amendment A1, carried forward deliberately):
**`reference.time_from_start` resets when a trajectory is replaced**, so it is
a direct, always-present replacement marker requiring no inference from a
discontinuity. A seam detector that looks for a discontinuity cannot find a
seam that produces none — which is exactly the outcome that must stay
reportable.

- **Seam time S_k** = recorded publish sim time of chunk k, k ≥ 1.
- **Detected seam** = the first `controller_state` sample at or after S_k at
  which `reference.time_from_start` decreases relative to the previous sample.
- **Adoption latency** = detected − S_k. Accepted if ≤ 2 control periods
  (4.0 ms). A larger latency is recorded, attributed if possible, and
  reported — never filtered out. CS0.3 saw one such outlier in 60 seams.

---

## 3. Sampling

- `/arm_controller/controller_state` at 500 Hz: `reference` pos/vel/acc,
  `feedback` pos/vel, `error` pos/vel, `output` pos, plus the **measured
  length of every array**, so an empty array is recorded as empty and never
  read as zero.
- `/joint_states` at 500 Hz: measured position and velocity.
- Sim-time and monotonic wall-clock stamps on every sample.
- Every published `JointTrajectory`, verbatim, with publish sim and wall
  stamps; loopback arrival stamps for the same messages.
- Subscriber queue depth must hold a whole run: at 500 Hz over
  `T + 1.5 s = 11.5 s` that is ~5750 samples, so the depth is **8000**
  (CS0.3 used 4000 for its 7.5 s runs; the depth scales with the longer run,
  not with the sweep).

**Expected sample counts are a validity gate, not a comment.** A run must hold
≥ 95 % of `duration × 500 Hz` samples with no `controller_state` sim-time gap
above 10 ms.

---

## 4. Analysis windows

- **Seam window**: `[S − 0.020, S + 0.080]` s, the same as CS0.3, which
  brackets the blend for every Δt in the sweep (the largest blend window is
  0.05 s).
- **Away-from-seam**: every sample in no seam window.
- **Minimum period for window separation.** At P = 0.25 s the seam windows are
  0.100 s wide and 0.250 s apart, so they do not overlap and an
  away-from-seam population of ≥ 0.15 s per chunk still exists. This is the
  binding reason P does not go below 0.25 s with these window widths, and it
  is checked arithmetically in `cs04_selftest.py` rather than asserted here.

---

## 5. Derivative estimation — one method, every condition

Unchanged from CS0.3 §5, reusing the same reviewed code path
(`cs03_common.central_diff`, `cs03_common.step_magnitudes`):

- `reference.accelerations` is populated by this controller and is the
  **primary** reference acceleration. It is the interpolator's analytic value,
  not a measurement, and is labelled as such.
- Reference jerk is not a published field and is reconstructed by
  non-uniform three-point central difference. Across a discontinuity that
  estimator's magnitude scales as 1/dt, so it is reported as a discontinuity
  **indicator**, alongside the sampling-rate-independent consecutive-sample
  step magnitude, which is the primitive measure.
- Measured acceleration is reconstructed from `feedback.velocities` the same
  way and carries the same caveat.
- The same estimator is applied to every condition. No condition gets a
  different window, filter or method.

---

## 6. Predictions, declared in advance

This section is the point of the contract. These are **model predictions made
before any CS0.4 data exists**, so that the campaign can falsify them.

### 6.1 The model

From CS0.3 §7, the blend's initial acceleration is

```
a(0) = 6·Δp/Δt² − (4·v₀ + 2·v₁)/Δt
```

At a seam, the controller blends from its last commanded state on the
unperturbed reference `(p_b, v_b)` to the incoming chunk's first point
`(p_1, v_1)`, where `p_1 ≈ p_b + v_ref·Δt + ε_p` and `v_b ≈ v_1 ≈ v_ref`.
Substituting:

```
a(0) ≈ 6(v_ref·Δt + ε_p)/Δt² − 6·v_ref/Δt
     = 6·v_ref/Δt + 6·ε_p/Δt² − 6·v_ref/Δt
     = 6·ε_p/Δt²
```

**The reference-velocity terms cancel exactly at leading order.** The seam
acceleration depends only on the disagreement and the blend duration — not on
how fast the reference is moving, and not on the chunk period. This is the
same cancellation CS0.3 described as ill-conditioning, written out. It also
means CS0.4's slower reference (§2.2) does not change the predicted seam
magnitudes relative to CS0.3.

The cancellation is not left as algebra: `cs04_selftest.py` evaluates the
**full** `a(0)` expression at every seam of every frozen plan, using each
outgoing chunk's own commanded state, and checks it against `6·ε_p/Δt²`. The
worst residual over all 94 perturbed seams of the frozen matrix (564
joint-seams) is
**0.020162 rad/s²**, against a peak reference acceleration of
**0.020207 rad/s²** (§2.2) — a ratio of **0.9977**. The residual *is* the
reference's own curvature over the blend, which is the only term the
cancellation leaves behind, and it is **three orders of magnitude** (1190×)
below the smallest predicted seam acceleration in the matrix. The self-test asserts
that identity rather than a round tolerance.

**Seam parity.** Under odd-chunk alternation (§2.5) an odd-indexed incoming
chunk replaces an unperturbed one, so `Δp = +ε_p`; an even-indexed one
replaces a perturbed one, so `Δp = −ε_p`. The two parities therefore have
**opposite sign and equal magnitude**, and they cancel pair for pair: with an
odd seam count exactly one odd seam is left unpaired, so a signed mean across
parities comes out at `|a|/n_seams` — **11.1 % of the true magnitude at 9
seams, 2.6 % at 39**. The analysis therefore takes `|a(0)|` per seam. A
signed average would understate the seam by a factor of `n_seams` and would
look better the more seams were observed, which is the trap this paragraph
exists to close. `cs04_selftest.py` asserts the `|a|/n_seams` identity
exactly.

### 6.2 Advance predictions — the falsifiable core

**Prediction 1 — 1/Δt² in the spacing sweep.** With ε_p = 0.010 rad:

| Cond | nominal Δt (s) | \|a(0)\| at nominal Δt | Δt_eff (s) | \|a(0)\| at Δt_eff | decay to 1st sample | **\|a\| as first observed** |
| --- | --- | --- | --- | --- | --- | --- |
| B1 | 0.05 | 24.0 | 0.052 | 22.2 | 0.9231 | **20.5** |
| B2 | 0.02 | 150.0 | 0.022 | 124.0 | 0.8182 | **101.4** |
| B3 | 0.01 | 600.0 | 0.012 | 416.7 | 0.6667 | **277.8** |
| B7 | 0.01 | 120.0 | 0.012 | 83.3 | 0.6667 | **55.6** |

**`Δt_eff = Δt + one control period`, and this is structural rather than
latency-driven.** Per CS0.3's validated seam model the controller blends from
the state it last *commanded* — the sample one control period before adoption
— to the incoming chunk's first point, one sample spacing after the adoption
sample. So `Δt_eff = Δt + (t[m] − t[m−1]) = Δt + 2.0 ms` for every condition,
whatever the adoption latency. It coincides numerically with CS0.3's measured
2.0 ms median latency, which is why CS0.3 could write "Δt ≈ 0.052 s" without
separating the two; they are different quantities and CS0.4 keeps them apart.
Adoption latency shifts *when* a seam happens and reaches `Δt_eff` only
through sample quantisation.

**The last column is what a measurement can actually see**, and it is not
`a(0)`. See §6.4's blend-offset item — this is the single largest systematic
effect in the campaign and the one most likely to be mistaken for a result.

B1's 22.2 rad/s² is CS0.3's own A2 prediction, which it measured at
22.3 rad/s² — so **B1 is a replication check on CS0.3 at a different
reference speed**, and a B1 that does not land near 20–22 rad/s² is a reason
to stop and reconcile before interpreting anything else.

**Prediction 2 — the fitted exponent, three ways.** Fitting
`log|a_seam| = c + n·log(Δt)` across B1/B2/B3:

| Framing | Predicted n | What it is |
| --- | --- | --- |
| raw observed vs **nominal** Δt | **−1.63** | what the most naive analysis gives |
| raw observed vs **measured** Δt_eff | **−1.78** | still biased, by the blend offset |
| **blend-offset corrected** vs measured Δt_eff | **−2.00** | **the test** |

Two separate biases are predeclared here, and neither is noise:

1. Using nominal Δt instead of the measured `Δt_eff` moves n by **+0.16**,
   because the fixed 2.0 ms addition is proportionally larger at small Δt.
2. The first sample that can fall inside a blend sits **one control period
   in**, never at `τ = 0`, and the blend acceleration is linear in τ. So the
   seam is first observed already decayed by `2·(2.0 ms)/Δt_eff` — **7.7 %,
   18.2 % and 33.3 %** at Δt_eff = 52, 22 and 12 ms. Because that penalty
   grows as Δt shrinks, it drags the raw exponent by a further **+0.22**.

**A raw exponent near −1.78 is therefore CONSISTENT with 1/Δt², not a
falsification of it.** Reporting only the raw fit would have produced exactly
the wrong headline. The analysis corrects each seam to its own measured
sample offset, which is the only like-for-like comparison, and reports all
three framings side by side so the correction is auditable rather than
hidden.

This is not an after-the-fact rescue: the correction, the three predeclared
values and the decay factors were all derived and committed before any run,
and `cs04_synthetic.py` + `cs04_selftest.py` demonstrate offline that the
pipeline recovers **−1.6266, −1.7836 and −2.0000** from data built to the
model — reproducing all three predeclared figures to four decimal places.

**Prediction 3 — the period sweep does not change the seam magnitude.**
B1, B4, B5 share Δt = 0.05 s and ε_p = 0.010 rad, so all three are predicted
at **22.2 rad/s²**, independent of a 4× change in seam rate. Seam *count*
scales as 1/P (9 → 19 → 39). If seam magnitude tracks P, the model in §6.1 is
wrong and that is the headline finding.

**Prediction 4 — linearity in ε_p at fixed Δt.** B7 (ε_p = 0.002 rad,
Δt = 0.01 s) is predicted at **83.3 rad/s²** at Δt_eff = 0.012 s, exactly
one fifth of B3's 416.7. The ratio B7/B3 is predicted at **0.200** and is
free of any Δt uncertainty, because both share the same nominal spacing — it
is the cleanest single number in the campaign.

**Prediction 5 — the discontinuity becomes measurable.** CS0.3's measured
acceleration could not resolve its A1 or A3 seam against a 4.08 rad/s²
artefact floor. B3's predicted 416.7 rad/s² is **≈100×** that floor, so for
the first time the seam should be resolvable in the *measured* response and
not only in the reference. If it is not, the measurement chain — not the
reference — is the limit, and that is a finding about observability.

**Prediction 6 — consistent chunks still step, and B6 characterises how.**
B6 has ε_p = 0, so §6.1 predicts a residual seam acceleration set entirely by
adoption phase, with sensitivity
`da(0)/dΔt = −12Δp/Δt³ + (4v₀+2v₁)/Δt²`. CS0.3 measured this as 0.49 rad/s²
per control period for its A1. **CS0.4 makes no prediction about B6's
spread**, because characterising that distribution over 117 seams is the
purpose of the condition. What is predicted is that the seam is **non-zero**:
consistency between chunks does not make a seam smooth.

### 6.3 Safety arithmetic for the extreme conditions

The predicted 417 rad/s² at B3 is 19× CS0.3's largest. The **motion** is not:

A cubic traversing a position disagreement ε_p over Δt has peak velocity
`1.5·ε_p/Δt` and a position excursion bounded by ε_p itself. The acceleration
grows as 1/Δt² but the excursion does not grow at all.

| Cond | Δt (s) | ε_p (rad) | closed form `1.5·ε_p/Δt` (rad/s) | full Hermite, worst seam (rad/s) | % of π rad/s limit | bounded excursion (rad) |
| --- | --- | --- | --- | --- | --- | --- |
| B1 | 0.05 | 0.010 | 0.30 | 0.366 | 11.6 % | 0.010 |
| B4 | 0.05 | 0.010 | 0.30 | 0.364 | 11.6 % | 0.010 |
| B5 | 0.05 | 0.010 | 0.30 | 0.365 | 11.6 % | 0.010 |
| B2 | 0.02 | 0.010 | 0.75 | 0.816 | 26.0 % | 0.010 |
| B3 | 0.01 | 0.010 | **1.50** | **1.566** | **49.8 %** | 0.010 |
| B7 | 0.01 | 0.002 | 0.30 | 0.366 | 11.6 % | 0.002 |
| B6 | 0.05 | 0 | 0 | 0.066 | 2.1 % | 0 |

The closed form assumes zero endpoint velocities; the full Hermite adds the
reference's own velocity, which is why the worst seam exceeds it slightly.
The **full-Hermite** column is what the guard checks, computed per seam and
per joint from the frozen plan by `cs04_common.predicted_blend_extremes()`.
B6's 0.066 rad/s is the reference velocity alone — with ε_p = 0 there is no
disagreement to traverse.

**This is a transient the existing CS0.3 envelope guard cannot see.** That
guard checks commanded *point* values, and every CS0.4 commanded point carries
a reference velocity ≤ 0.0656 rad/s — it would pass B3 without comment while
the controller internally commands 1.5 rad/s for 10 ms. CS0.4 therefore adds
two guards CS0.3 did not have:

1. **A pre-publication predicted-blend check.** `cs04_common.predicted_blend_extremes()`
   computes the peak blend velocity and `a(0)` for every seam of a plan from
   §6.1 and refuses to publish a plan whose predicted peak blend velocity
   exceeds **2.0 rad/s** (64 % of the joint limit, 28 % above B3's
   full-Hermite 1.566 rad/s, the largest value any frozen plan predicts).
   This is a static check on the frozen plan, run before the first message.
2. **A live measured-velocity abort** at **2.0 rad/s**, alongside CS0.3's
   live position-tracking abort at 0.15 rad (unchanged, still below the
   controller's own 0.20 rad trajectory constraint, so the harness and not
   the controller is what stops a bad run).

**Predicted tracking error.** CS0.3 measured 0.0058 rad at Δt = 0.05 s,
ε_p = 0.010 rad. The commanded excursion is identical at B3; only its rate
changes. CS0.4 predicts max tracking error **≤ 0.02 rad** at B3 — 13 % of the
abort threshold, 3.4× CS0.3's. This prediction is weak: it is an
extrapolation of simulator lag, not a derivation. If B3 aborts on tracking
error, **that is a reportable primary outcome**, declared here in advance, and
not a reason to retune the condition.

### 6.4 Declared uncertainty — where this experiment is weakest

The 1/Δt² test degrades at exactly the end that makes it interesting, and the
contract states by how much before the data exists:

| Cond | Δt (s) | ±1 ms `/clock` as % of Δt | exact band in predicted \|a(0)\| | linearised ±2·(Δt %) |
| --- | --- | --- | --- | --- |
| B1 | 0.05 | ±2 % | **−3.88 % … +4.12 %** | ±4 % |
| B2 | 0.02 | ±5 % | **−9.30 % … +10.80 %** | ±10 % |
| B3 | 0.01 | ±10 % | **−17.36 % … +23.46 %** | ±20 % |

Because `a ∝ Δt⁻²` the band is **asymmetric** — wider on the short-Δt side —
and the familiar linearised ±2·(Δt %) is its midpoint, not its edge. The
exact edges are what the campaign reports against, and `cs04_selftest.py`
asserts them to 0.01 %. B3's band is 5.7× B1's, which is the precise sense in
which B3 dominates the fit's uncertainty.

Adoption-latency *variation* (not the structural one control period folded
into Δt_eff) adds to this and is larger in relative terms at small Δt for the
same reason.

**The blend-offset bias, which is larger than the quantisation band.**
`controller_state` is published once per control period, so the earliest
sample that can land inside a blend sits at `τ = 2.0 ms`. The blend's
acceleration is linear in τ, running from `a(0)` to `−a(0)` plus small
reference terms, so what is first *observed* is

```
a_observed ≈ a(0) · (1 − 2·CONTROL_PERIOD / Δt_eff)
```

| Cond | Δt_eff (s) | decay factor | observed as % of a(0) |
| --- | --- | --- | --- |
| B1 | 0.052 | 0.9231 | **−7.7 %** |
| B2 | 0.022 | 0.8182 | **−18.2 %** |
| B3 / B7 | 0.012 | 0.6667 | **−33.3 %** |

`a(0)` is **not observable** with a 500 Hz state stream — only `a(τ_sample)`
is. The analysis therefore predicts `a(τ)` at each seam's own measured offset
and compares that against the same sample, rather than comparing an observed
`a(τ)` against a predicted `a(0)`. CS0.3 made the latter comparison and
reported "within 15 %" for its A2 at Δt_eff = 52 ms; this bias alone accounts
for 7.7 percentage points of that, in the right direction, so CS0.3's figure
silently absorbed it. At CS0.4's spacings it reaches 33 % and cannot be
absorbed.

Consequences accepted in advance:

- B3's predicted 416.7 rad/s² carries a **−17.4 % … +23.5 %** model band
  from timing alone, before any physical effect — i.e. **344 … 515 rad/s²**.
  A measurement inside that interval confirms the law; it does not pin the
  coefficient.
- The fitted exponent's uncertainty is dominated by B3. The campaign reports
  the fit **with and without B3** so the reader can see how much of n rests on
  the noisiest point. Predicted raw-fit value excluding B3: **−1.86**.
- The blend-offset correction uses each seam's own measured `τ` and `Δt_eff`,
  both of which carry the ±1 ms quantisation above. The correction therefore
  does not remove uncertainty, it removes **bias**; the band in the table
  above still applies to the corrected figure.
- The per-seam model must use each seam's **own measured** Δt_eff, as
  `cs03_seam_model.py` already does. A condition-mean Δt would smear exactly
  the quantity under test.
- No amount of repetition fixes this: it is a resolution limit of `/clock`,
  not a variance that averages down. CS0.4 does not claim to resolve
  sub-millisecond timing and reports the residual rather than papering over
  it, as CS0.3 did.

---

## 7. Thresholds, data validity, repeatability

### 7.1 Abort and guard thresholds

| Threshold | Value | Why |
| --- | --- | --- |
| Live position-tracking abort | 0.15 rad | Below the controller's own 0.20 rad trajectory constraint, so the harness stops a bad run. Unchanged from CS0.3. |
| Live measured-velocity abort | **2.0 rad/s** | New in CS0.4. 64 % of the π rad/s limit, 28 % above B3's predicted 1.566 rad/s peak blend velocity. |
| Pre-publication predicted blend velocity | **2.0 rad/s** | Static refusal on the frozen plan, before anything is published. |
| Commanded position | inside the §2.1 envelope, and \|q\| ≤ 2π | Unchanged from CS0.3. |
| Commanded point velocity | ≤ π rad/s | Unchanged from CS0.3. |
| Pad clearance floor | 0.10 m above the 0.75 m table surface | Unchanged from CS0.3; re-measured in preflight. |

### 7.2 Data validity

A run is **valid** only if all of these hold. Each is recorded as a measured
value, not a boolean:

| Gate | Requirement |
| --- | --- |
| Sample coverage | ≥ 95 % of `duration × 500 Hz` |
| `controller_state` sim-time gap | ≤ 10 ms, largest observed recorded |
| Chunks seen on the wire | equals chunks published |
| Seams with a `time_from_start` reset | equals seams expected |
| Adoption latency | ≤ 2 control periods, or recorded and attributed |
| Publish jitter | `≤ min(0.050 s, 0.10·P)` — see below |
| Pre-run settle | succeeded |
| Abort | none |
| `error.velocities` | identically zero (asserted, then excluded) |

**Jitter tolerance must scale with the period.** CS0.3's flat 0.050 s was
5 % of its 1.0 s period; at P = 0.25 s the same 0.050 s would be 20 % and
would wave through a jitter large enough to corrupt the seam grid. CS0.4 uses
`min(0.050, 0.10·P)` — 0.050 s at P = 1.0 and P = 0.5, **0.025 s** at
P = 0.25. This is never looser than CS0.3 at any period.

### 7.3 Repetitions and repeatability

- **3 valid repetitions per condition**; at most **4 attempts** per
  condition, so exactly one recorded-invalid run may be replaced. Every
  attempt, valid or not, is kept in the evidence and appears in the delivered
  tables. A failed or ambiguous run is recorded and **never silently
  retried** — this repository's rule (`gripper_close_and_hold` in
  `scripts/lib/gz_settle.sh`).
- Repetitions run inside one fresh simulator launch, re-homed and re-settled
  between runs, in **round-robin by repetition** so that any time-dependent
  simulator drift spreads evenly across conditions rather than loading onto
  whichever ran last.
- **Runtime budget.** 27 runs × ≈ 17 s (3 s home + settle + 0.5 s quiescent +
  10 s motion + 1.5 s trailing) ≈ **8 minutes** of run time plus launch,
  preflight and teardown. This must stay well inside the ~30–40 min window
  after which this simulator is known to degrade (`docs/HANDOFF_M3.md`).
  Per-run settle time is recorded so degradation is visible. If the campaign
  cannot be completed inside that window it is **split across two fresh
  launches by repetition**, with the split recorded — not run on a degraded
  instance.
- **Repeatability criterion (reported, not a gate), stated per condition:**
  across the valid repetitions of a condition, the spread of peak seam
  `|Δa_ref|` should be within **25 %** of its mean. **This is CS0.3's
  criterion at CS0.3's value, deliberately unchanged.** CS0.3's A1 failed it
  at 75 %; B6 is the consistent-chunk condition here and is **expected to
  fail it too**, for the reason CS0.3 gave. Predeclaring that expectation is
  not the same as excusing it: B6's purpose is to report the *distribution*
  over 117 seams rather than a 3-sample spread, and the 25 % criterion is
  still reported against it, pass or fail.

---

## 8. Acceptance criteria

CS0.4 **PASSES** only if all of the following hold. These are gates. The §6
predictions are **not** gates — CS0.4 passes by measuring the sweep
competently, whether or not the model survives.

| # | PASS requires |
| --- | --- |
| 1 | All nine conditions executed and recorded |
| 2 | ≥ 3 valid repetitions per condition, every attempt recorded |
| 3 | Verified command replacement: every expected seam carries a `reference.time_from_start` reset; every chunk seen on the wire; adoption latency within bound or attributed |
| 4 | Valid reference and actual-response metrics; array lengths recorded; no empty array read as zero; `error.velocities` asserted zero and excluded |
| 5 | No competing controller command producer at any point |
| 6 | No unexpected collision and no motion-limit violation; pad clearance re-measured above the floor; commanded values inside the frozen envelope on every run |
| 7 | The spacing sweep and the period sweep are each reported with the other factor held fixed, and B0/B0b reported before any seam is interpreted |
| 8 | Reproducible commands and evidence paths |
| 9 | Existing production code unchanged — checked live as a preflight gate, not asserted |
| 10 | Existing 244-entry regression passing, 0 failures / 0 errors / 0 skips |

**A prediction in §6 that fails is a result, not a failed criterion.** If the
1/Δt² law does not hold, CS0.4 reports that it does not hold, with the
measured exponent and its uncertainty. If B3 aborts on tracking error, CS0.4
reports the abort. Neither outcome may be fixed by changing a condition after
seeing the data.

---

## 9. What CS0.4 will not do

- No smoothing, filtering, blending, or trajectory conditioning of any kind.
  CS0.4 measures the controller's own blend; it does not add one.
- No safety zones, no ACT, no controller-architecture change.
- No edit to production code, launch files, controller YAML, or any validated
  constant. `allow_nonzero_velocity_at_trajectory_end` stays false, which is
  why §2.5's stop tail exists.
- No change to any CS0.3 script, constant, document, or evidence file. CS0.4
  **imports** `cs03_common` and `cs03_analyze` read-only and adds its own
  `cs04_*` modules; it does not modify them.
- No retroactive edit to CS0.3's contract, results, or its recorded A1
  repeatability failure.
- No `move_group`, no `m3_grasp`, no MoveIt execution process, no second
  command producer.
- No object spawn, no gripper command, no contact.
- No velocity disagreement, no accelerations in points, no SO(3) work.
- Simulation only. Nothing here is a statement about hardware.

---

## 10. Reportable outcomes, declared in advance

Each of these is a legitimate CS0.4 result and none of them is a reason to
change a condition after the fact:

1. 1/Δt² holds within the §6.4 uncertainty band — the model generalises off
   its single CS0.3 point.
2. 1/Δt² does **not** hold. The measured exponent is reported with its band
   and the discrepancy is characterised, not explained away. A *corrected*
   exponent materially away from −2.00 is this outcome; a *raw* exponent near
   −1.78 is **not** — that is outcome 1, and §6.4 says so in advance.
3. The period sweep changes seam magnitude, falsifying Prediction 3 and the
   claim that blend geometry and seam rate are independent.
4. B3 aborts on tracking error or on measured velocity. The abort is the
   result; the condition is not retuned to avoid it.
5. The seam remains unresolvable in the measured response even at B3,
   bounding the measurement chain rather than the physics.
6. B6's consistent-chunk seams are indistinguishable from zero, contradicting
   CS0.3's A1 finding — which would be a direct conflict with delivered
   evidence and a stop-and-reconcile condition, not a quiet correction.
7. B6 fails the 25 % repeatability criterion, as predeclared in §7.3, and its
   distribution over 117 seams is reported.
8. A preflight disagreement with any CS0.3 carried-over fact in §0. The live
   observation wins, and the campaign stops to reconcile before running.

---

## 11. Amendments — dated, append-only

Any change after this contract is frozen is appended here with its date and
its reason, never applied by editing the sections above. CS0.3's amendments
A1–A6 are the model: all six were changes to *analysis*, none altered a
perturbation magnitude, a window, or a metric definition.

*(none yet — this contract is not yet frozen)*
