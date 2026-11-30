# CS0.4 PRIMARY — Streaming Execution Qualification: Experiment Contract

**Status: DRAFT, NOT FROZEN. No run has happened. No simulator has been
started. Awaiting approval of this contract.**

**Nothing in this document reports a measurement of CS0.4.** Every
quantitative figure is one of three kinds, and each is labelled where it
appears:

- **carried over** — a CS0.3 measurement, cited to its evidence;
- **configured** — a value this contract sets;
- **predicted** — an advance prediction from a model, made before any data
  exists so that the campaign can falsify it.

| Item | Value |
| --- | --- |
| Milestone | CS0.4 **primary** — Streaming Execution Qualification |
| Classification | Qualification of an **execution architecture** |
| Branch | `feature/chunk-safety` |
| CS0.3 head this builds on | `97d0ed98e280ae95db813400787e8fd10296059b` (verdict PASS) |
| Primary matrix | `S0`–`S3`, 4 conditions × 3 valid repetitions = 12 runs |
| Implementation | `scripts/chunk_safety/cs04_stream_adapter.py` + the three runtime wrappers (§10) |
| Offline tests | `cs04_stream_selftest.py` — **224 checks**; `cs04_stream_wrapper_selftest.py` — **208 checks**; both 0 failures (run 2026-11-29) |
| Local project authority | `docs/chunk_safety/PROJECT_STATUS.md` |
| Supplementary campaign | `CS04_EXPERIMENT_CONTRACT.md`, conditions `B0`–`B7`, **not a prerequisite** |

---

## 0. Scope correction: what changed and why

The prior CS0.4 draft (`CS04_EXPERIMENT_CONTRACT.md`) specifies a
nine-condition sweep of chunk sample spacing Δt and chunk period P, and
classifies itself, in its own words, as *"**Characterisation only**"*. It is
a well-built experiment and its analysis is sound. It measures **the
controller's blend response to a commanded disagreement**.

It does not qualify a streaming architecture, because the thing it varies is
not a streaming parameter. That assessment is confirmed, not asserted:

- it has no upstream command source — `cs04_run_condition.run_one()` builds
  the entire `plan` with `cs04_common.build_plan()` **before publishing
  anything**, then replays it on a sim-time grid at `t₀ + k·P`;
- it therefore has no notion of command staleness, and no watchdog;
- its "lookahead" is not a free parameter: each chunk's first point sits one
  sample spacing ahead, so lookahead **is** Δt by construction.

This contract adds the primary matrix the audit asks for. It changes nothing
in the supplementary campaign — see §8.

### The error that scope confusion would have caused

> **The blend window is the LOOKAHEAD, not the waypoint spacing.**

CS0.3's §7 mechanism is stated as "a replacement blends via a cubic Hermite
over one chunk sample step", and that is correct *for CS0.3*, where the
first point of an incoming chunk sits exactly one sample spacing ahead. In a
rolling adapter the two are independent, and it is the lookahead that sets
the duration the controller interpolates across.

Carrying CS0.3's sentence into a streaming design predicts a 10 ms blend
where this architecture produces a 100 ms one. Seam acceleration scales as
1/window², so that is a **100× error** in the predicted seam. The
distinction is enforced in code (`StreamConfig.blend_window_s` returns the
lookahead) and asserted in the offline tests.

---

## 1. The five intervals (audit item 1)

Five independent quantities. Conflating any two is the single easiest way to
get this qualification wrong, so each has its own name in the contract, its
own field in `StreamConfig`, and its own entry in every run's recorded
snapshot.

| # | Quantity | Symbol | Value | Kind | What it governs |
| --- | --- | --- | --- | --- | --- |
| 1 | **Controller update interval** | `t_ctrl` | **2.0 ms** (500 Hz) | carried over, MEASURED | How often the controller re-samples its active trajectory. Bounds every timing resolution in the campaign. |
| 2 | **Policy sampling interval** = **waypoint spacing** | `t_policy_sample` | **10 ms** (100 Hz) | configured | Spacing of the waypoints inside a policy chunk and inside a published message. Sets *resolution* of the commanded path. **Does not set the blend window.** |
| 3 | **Policy chunk generation interval** | `t_chunk` | **250 ms** (4 Hz) | configured | How often the upstream policy emits a new action chunk. Sets what "stale" means. |
| 4 | **Trajectory message publication interval** | `t_pub` | **20 ms** (50 Hz, S1/S3) · **10 ms** (100 Hz, S2) · none (S0) | configured | How often the adapter republishes a `JointTrajectory`. Sets the seam **rate**. |
| 5 | **Trajectory lookahead** | `L` | **100 ms** | configured | Offset from publication to the message's first point. **This is the blend window**, so it sets the seam **magnitude**. Also the jitter the architecture absorbs. |

Source for #1: `results/cs03_preflight_report.json` →
`effective_params.effective.update_rate = 500`, with `open_loop_control =
True`, `interpolation_method = splines`, `interpolate_from_desired_state =
False`, `allow_nonzero_velocity_at_trajectory_end = False`. Re-measured live
in CS0.4 preflight; a disagreement stops the campaign (§3).

### Derived quantities, each forced by an inequality rather than chosen

| Quantity | Symbol | Value | Forced by |
| --- | --- | --- | --- |
| Track horizon (policy span after the lookahead) | `H_track` | 400 ms | I7, I13 |
| Brake ramp (passive tail *and* active stop) | `T_stop` | 200 ms | brake budget, §5.3 |
| Stop lookahead | `L_stop` | 20 ms | I12 |
| **Policy chunk horizon** | `H_chunk` | **1000 ms** | **I13 — a requirement on the upstream policy, see §5.2** |
| Watchdog tick | `T_wd` | 10 ms | I9 |
| Staleness timeout | `T_stale` | 375 ms | I3, I4, I5, I13 |
| Published message duration | — | 700 ms (61 points) | `L + H_track + T_stop` |

---

## 2. Existence audit (audit items 2 and 4)

Verified against the files, not against a prior summary.

| Asked | Answer before this work | Evidence |
| --- | --- | --- |
| Does a reusable rolling streaming adapter exist? | **No.** | The only publisher was `cs04_run_condition.RunnerNode.publish()`, fed from a pre-built frozen `plan`. No upstream source, no rolling regeneration, no reusable interface, not separable from the B0–B7 runner. |
| Does a watchdog exist? | **No.** | `grep -rn -i "watchdog\|stale\|lookahead\|rolling"` over `scripts/` and `ur5e_pick_place/` returns no command-staleness detector anywhere in the repository. |
| Is there a bounded stopping strategy? | **Partially.** | `RunnerNode.hold_here()` commands a one-point trajectory at the measured posture — a stop, but not acceleration-bounded and not tied to any staleness condition. Stage-3C's `transport_reactive_stop` stops on a *collision* prediction, not on command loss. |
| Live abort mechanisms? | **Yes, retained.** | Position-tracking abort 0.15 rad and measured-velocity abort, both in `cs04_run_condition.run_one()`. Retained; see §5.4. |
| Interpolation / envelope guards? | **Yes, retained and reused.** | `cs04_common.assert_plan_within_envelope`, `predicted_blend_extremes`, `cubic_peak_abs_velocity`, `cubic_initial_acceleration` — imported unchanged by the new adapter. |

**Both gaps are now closed** by `cs04_stream_adapter.py`: a reusable rolling
adapter with an injected clock and publish sink, a latching upstream
watchdog, and a bounded two-layer stop. The module contains no ROS, which is
why its safety-critical logic is testable with no simulator.

---

## 3. System under test — observed, not assumed

`cs04_preflight.py` is **reused unchanged**. Before any primary run it must
establish, live: `arm_controller` active at 500 Hz with the effective
parameter dump recorded verbatim; **zero** publishers on
`/arm_controller/joint_trajectory` before the harness connects, and no
`move_group` / `m3_grasp` / MoveIt execution process; the measured array
population of `/arm_controller/controller_state`; that `error.velocities` is
identically zero and therefore excluded; a pad-clearance sweep over the
commanded envelope; and `/clock` liveness with its quantisation measured.

The envelope is **CS0.4's existing one, unchanged** — `C.envelope_bounds()`,
which gives 0.060 rad of total clearance beyond each reference extreme
(eps_max 0.010 + margin 0.050). The primary matrix injects **no**
disagreement and its worst stop excursion is 0.0065 rad (§5.3), so CS0.3's
measured 0.4909 m minimum pad clearance applies directly. Preflight
re-measures it regardless.

**A preflight disagreement with any carried-over fact stops the campaign.**
The live observation wins and is reconciled before anything runs.

---

## 4. Primary condition matrix (audit item 3)

### 4.1 Label mapping — read this first

The audit names the conditions B0–B3. `cs04_common.CONDITION_LIST`
**already** defines B0, B0b and B1–B7 with entirely different meanings — the
audit's B1 is "rolling publication at 50 Hz", while the existing B1 is
"spacing-sweep anchor, Δt = 0.05 s, P = 1.0 s". Both campaigns live in this
directory and will be read by the same person, so reusing the labels with
changed meanings is the more dangerous of the two options.

The primary conditions are therefore **S0–S3**, and the audit's designations
stay traceable:

| Audit | Contract | Role |
| --- | --- | --- |
| B0 | **S0** | Uninterrupted trajectory |
| B1 | **S1** | Rolling publication at 50 Hz |
| B2 | **S2** | Rolling publication at 100 Hz |
| B3 | **S3** | Deliberate upstream timeout, verified stopping and settling |

Nothing in `cs04_common.py` is renamed, re-ordered, or touched. The mapping
is carried in code (`AUDIT_LABEL`) and in every run's snapshot, and
`condition("B1")` is **rejected** by the primary matrix with a message
naming where the B-labels live.

### 4.2 The matrix

Every condition shares the same reference motion, the same lookahead, the
same waypoint spacing, the same policy cadence, and the same watchdog.
**Exactly one thing varies per row.**

| Cond | Audit | `t_pub` | Rate | `L` | Upstream | Msgs / run | Seams / run | Role |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **S0** | B0 | — | — | 100 ms | healthy | **1** | **0** | Uninterrupted baseline. The reference against which every streamed condition's tracking error and acceleration content is read. |
| **S1** | B1 | 20 ms | **50 Hz** | 100 ms | healthy | **501** | 500 | Rolling publication. |
| **S2** | B2 | 10 ms | **100 Hz** | 100 ms | healthy | **1001** | 1000 | Rolling publication, 2× the seam rate, one quantity changed from S1. |
| **S3** | B3 | 20 ms | 50 Hz | 100 ms | **stops at t = 5.0 s** | ≈269 + **1 stop** | — | Deliberate upstream command-source timeout. One quantity changed from S1. |

Message counts are **configured** consequences of `t_pub` over the 10.0 s
motion, confirmed offline (S1: 501, S2: 1001).

- **Reference motion**: `q_ref(t) = P0 + Δ·s(t/T)`, `s(τ) = 10τ³ − 15τ⁴ +
  6τ⁵`, `T = 10.0 s`, with `P0` read from `config/scene.yaml` at runtime and
  `Δ = [+0.30, −0.20, +0.25, −0.20, +0.15, +0.35]` rad. **Identical to the
  supplementary campaign**, reused via `C.reference_state` — the same
  function object, asserted in the offline tests — so the two campaigns and
  CS0.3 remain directly comparable. Peak |q̇| **0.065625 rad/s** = 2.09 % of
  the π rad/s joint limit; peak |q̈| 0.020207 rad/s².
- **The upstream "policy"** is `ReferencePolicySource`: it emits chunks of
  that same reference at `t_chunk = 250 ms` cadence, `H_chunk = 1000 ms`
  horizon, 10 ms waypoints. It is not a learned policy and does not pretend
  to be — the point is that S0–S3 measure the **adapter and the controller**,
  not a policy's behaviour. Substituting a real policy later changes only
  where chunks come from.
- **S3 is S1 with one change**: `stop_emitting_after_s = 5.0`. Mid-motion on
  purpose, near peak reference velocity, so the brake is exercised at the
  worst entry speed the reference offers.
- **Identical starting conditions** before every repetition, unchanged from
  CS0.3 §2.2: assert controller active; quintic home to P0; **measured
  settle**, never a fixed sleep (`max|q − P0| ≤ 1.0e-3 rad` **and**
  `max|q̇| ≤ 1.0e-3 rad/s` held continuously for 0.5 s, timeout 15 s + 3 s);
  0.5 s quiescent noise-floor window. A repetition that fails to settle is
  recorded invalid and is **not** silently retried.
- **3 valid repetitions per condition, at most 4 attempts**, round-robin by
  repetition, every attempt kept in the evidence whether valid or not.

### 4.3 How a message is shaped

Each published TRACK message is, in order:

1. **nothing** for `L = 100 ms` — the controller blends from its own last
   commanded state to point 1;
2. **policy waypoints** at 10 ms spacing covering `[L, L + H_track]`;
3. a **brake tail** to exactly zero velocity over `T_stop = 200 ms`.

61 points, 700 ms span. The terminal zero is **mandatory, not stylistic**:
`allow_nonzero_velocity_at_trajectory_end = false` was MEASURED on this
controller, and it rejects any trajectory whose last point carries velocity.
Since a terminal zero must exist, it is shaped as a bounded brake rather
than a single zeroed point — which is what makes §5.1 possible.

---

## 5. The watchdog and the stop (audit item 4)

### 5.1 Two layers, both bounded

| Layer | Trigger | Who acts | Completes by |
| --- | --- | --- | --- |
| **Passive** | publication simply ceases | nobody — the controller runs out the current message and brakes into its tail | **700 ms** after the last publication |
| **Active** | the watchdog trips | one stop message | **595 ms** after the last upstream ingest |

The passive layer is the architecture's most important safety property: **if
publication stops for any reason — adapter crash, node death, a refused
message, a dead CPU — the robot performs a bounded brake to rest on its own,
with no watchdog involvement.** A single zeroed last point would instead ask
the controller to go from 0.0656 rad/s to zero across one 10 ms waypoint,
≈ 6.6 rad/s², which exceeds the only acceleration figure this repository
carries (§5.3).

The active layer exists so that a stall is **detected and reported** rather
than merely survived, and so the stop begins at a known trip time rather
than whenever the last message happened to run out. Inequality **I5**
guarantees it pre-empts the passive layer, with 105 ms of margin.

### 5.2 The trip condition — independent of publication rate

`UpstreamWatchdog.tick(now, buffer, need_coverage_until)` reads exactly
three things: `now`, the buffer's newest **ingest** time, and the buffer's
coverage end. It has **no access** to a publication counter, a publication
interval, or a message history, so it cannot be fooled by an adapter
cheerfully republishing a two-second-old command at 100 Hz.

Two independent trip reasons, plus one for a source that never spoke:

| Reason | Condition | Value |
| --- | --- | --- |
| `UPSTREAM_STALE` | `now − newest_ingest > T_stale` | `T_stale` = **375 ms** |
| `HORIZON_EXHAUSTED` | delivered coverage ends before the next message's policy span | — |
| `NO_UPSTREAM_EVER` | nothing arrived within `T_stale` of arming | — |

It **latches**. There is no auto-rearm and no retry: a command source that
went quiet and came back is a fault to report and decide on, not one to
absorb mid-motion. `rearm()` is caller-only. This follows the repository's
own rule for `gripper_close_and_hold` — record the stall, do not auto-retry,
let the caller decide.

**Stale commands are never republished.** On trip the adapter publishes
exactly **one** stop message and then publishes nothing further, ever. The
offline tests drive 3.5 s of further ticks past the trip, and then feed a
*fresh* chunk, and assert zero additional publications in both cases.

**Why `T_stale = 375 ms`.** It is pinned from both sides:

- `> t_chunk = 250 ms` (**I3**), or the nominal cadence would itself look
  stale. Margin 125 ms = 50 % of the chunk interval.
- `+ L_stop + T_stop ≤ H_chunk` (**I4**), so the active stop finishes inside
  the future the policy already delivered — the robot never runs past its
  data. 595 ms ≤ 1000 ms.
- `+ L_stop < L + H_track` (**I5**), so it pre-empts the passive tail.
- `+ L + H_track < H_chunk` (**I13**), so staleness becomes detectable
  *before* the horizon runs out.

**I13 is a derived requirement on the upstream policy, not a free
parameter.** `T_stale + L + H_track = 875 ms`, so a policy emitting every
250 ms must also deliver at least 875 ms of future; `H_chunk = 1000 ms` is
that bound rounded to 4 chunk intervals, leaving 125 ms of slack. This was
found by driving S3 offline: with `H_chunk = 750 ms` the adapter spent
120 ms refusing consecutive publication slots for want of coverage while the
watchdog still read "upstream fresh". **Observed, not theorised.** An
illegal combination can no longer be instantiated — `StreamConfig.__post_init__`
refuses it, and the offline tests confirm each inequality is enforced and
cites itself by name in the refusal.

### 5.3 The bounded stop, and the acceleration figure this repo does *not* have

The brake uses `g(τ) = τ − τ³ + 0.5τ⁴`, chosen by its boundary conditions:
`g(0)=0`, `g'(0)=1` (starts at the current velocity → **no velocity step at
adoption**), `g''(0)=0` (**no acceleration step either**), `g'(1)=0` (ends
at rest, as the controller requires), `g''(1)=0` (no jerk kick at
touchdown). Consequences, all asserted numerically rather than trusted:

- stop distance **exactly** `0.5·v₀·T_stop`;
- peak deceleration **exactly** `1.5·|v₀|/T_stop`;
- `g' ≥ 0` on `[0,1]` — the brake **never reverses**, so a stop cannot
  overshoot and come back;
- `|v|` monotonically non-increasing **per joint**.

> The per-joint qualifier is not pedantry. The first version of this guard
> compared only the largest speed across the six joints, which cannot see
> one joint reversing while another still dominates the maximum — and a
> single-joint reversal *is* a direction reversal in the brake. A mutation
> test passed against the max-based check and failed against the per-joint
> one. The guard was fixed.

**The acceleration budget.** The vendor UR5e description states
`has_acceleration_limits: false` and "acceleration limits are not publicly
available". This repo's `ur5e_robotiq_moveit_config/config/joint_limits.yaml`
supplies π rad/s² per joint, and its own header says that figure is *"a
common convention when the real per-joint acceleration spec isn't available
from the vendor description, not a measured UR5e figure"*. This contract
therefore does **not** treat π rad/s² as a limit. It budgets the brake
against a self-imposed **1.0 rad/s²** and reports the ratio to the
convention.

| Quantity | Value | Kind |
| --- | --- | --- |
| Entry speed at the S3 trip | 0.0649 rad/s | predicted |
| Peak brake deceleration | **0.485 rad/s²** | predicted |
| — of the 1.0 rad/s² budget | **48.5 %** | predicted |
| — of the π rad/s² convention | **15.4 %** | predicted |
| Stop distance | **0.0065 rad** | predicted |
| — of the 0.060 rad total envelope clearance | **10.8 %** | predicted |
| Shortest legal ramp at this speed | 0.097 s, vs the 0.200 s used | predicted |

The brake ramp is computed, not assumed: `required_brake_ramp_s(v₀, budget)
= 1.5·v₀/budget`, and the configuration is refused if `T_stop` is shorter
than it.

### 5.4 Settling is verified from joint-state feedback, never assumed

After the stop message, settling is established exactly as every other
settle in this repository is — by measurement, never by a fixed sleep,
reusing the existing criterion:

`max_j |q_meas − q_stop_target| ≤ 1.0e-3 rad` **and**
`max_j |q̇_meas| ≤ 1.0e-3 rad/s`, holding **continuously for 0.5 s**,
bounded timeout `T_stop + 1.0 s`. `q_stop_target` is the stop message's own
final point, which the adapter records.

Recorded per S3 run, as measured values and not booleans: `t_trip`,
`t_stop_published`, the adoption latency of the stop, `t_first_below_velocity_tolerance`,
`t_settled`, per-joint stop distance, peak measured deceleration, peak
measured |q̇| after the trip, and the publication count after the trip
(which must be 0). A settle that does not complete inside the bound is
**recorded as a failure, not retried.**

> The repository's own history is the reason this uses the measured
> criterion: `gz_settle_pose_windowed` exists because consecutive-poll
> settling was proven to declare an object at rest while it was still
> sinking under contact for up to ~120 s. There is no gripper contact in
> this matrix, so the simpler joint-state criterion is adequate — but it is
> still measured, held for a window, and bounded.

### 5.5 The anchor must be the commanded state, not the measured one

The stop is anchored on the controller's own `reference` (commanded) state,
because `open_loop_control = true` was MEASURED on this controller: it
continues from what it last *commanded*, and CS0.3's validated seam model is
built on exactly that. Anchoring on `feedback` would compute the brake from
a state the controller is not in.

The anchor source is **recorded on every message** —
`controller_reference`, or `upstream_sample_DEGRADED`, or
`analytic_reference_LAST_RESORT` — so a degraded anchor appears in the
evidence instead of silently changing the result.

---

## 6. Thresholds, acceptance, aborts, rate selection (audit items 6 and 7)

### 6.1 Verified joint limits (audit item 6)

| Limit | Value | Source — verified, not assumed |
| --- | --- | --- |
| Per-joint max velocity, all six arm joints | **π rad/s** | `ur5e_robotiq_moveit_config/config/joint_limits.yaml` (3.1415926535897931) **and** independently `/opt/ros/jazzy/share/ur_description/config/ur5e/joint_limits.yaml` (`!degrees 180.0`, sourced to the UR5e User Manual v5.8). Both files are **read from disk and checked by the offline tests**. |
| Per-joint max acceleration | **none published** | Vendor: `has_acceleration_limits: false`, "not publicly available". The repo's π rad/s² is a stated convention — see §5.3. |
| Controller trajectory constraint | 0.20 rad | `ur5e_robotiq_description/config/controllers.yaml` |

**Verification of the proposed velocity threshold.** The supplementary
campaign's live abort is 2.0 rad/s, sized for its own predicted 1.566 rad/s
blend transient at condition B3. The primary matrix injects **no**
disagreement: its reference peaks at 0.0656 rad/s and the brake never
exceeds it, so 2.0 rad/s would sit **30×** above anything the experiment
expects and could not tripwire a real fault.

The primary matrix therefore uses a **tighter** abort and keeps 2.0 rad/s as
an unchanged hard backstop:

| Threshold | Value | Placed against the limits |
| --- | --- | --- |
| **Live velocity abort (primary), MEASURED arm** | **0.5 rad/s** | On `joint_states.velocity`. 7.6× peak reference velocity (cannot false-trip on the motion), **15.9 % of the π rad/s limit** |
| **Live velocity abort (primary), REFERENCE arm** | **0.5 rad/s** | On the controller's own `reference.velocities` — the **commanded** velocity after the controller's spline interpolation. Same threshold, independent reading. |
| Live velocity backstop (both arms) | 2.0 rad/s | 63.7 % of π; inherited from the supplementary campaign, unchanged |
| Live position-tracking abort | 0.15 rad | Below the controller's own 0.20 rad trajectory constraint, so the **harness** stops a bad run. Unchanged from CS0.3. |
| Pre-publication blend-velocity refusal | 2.0 rad/s | Static refusal on the predicted adoption transient. `cs04_common` constant, reused unchanged. |
| Brake deceleration budget | 1.0 rad/s² | Self-imposed; 32 % of the π rad/s² convention (§5.3) |
| Commanded point velocity | ≤ π rad/s | The verified limit |
| Commanded position | inside the frozen envelope, and \|q\| ≤ 2π | Unchanged from CS0.3 |
| Pad clearance floor | 0.10 m above the 0.75 m table | Unchanged; re-measured in preflight |

#### The 0.5 rad/s primary abort has two arms, and both are evaluated live

One threshold, two independent readings of joint velocity. Each tick of the
run loop evaluates both, and either one alone stops the run.

| Arm | Signal | What it sees |
| --- | --- | --- |
| **Measured** | `joint_states.velocity` | What the joint actually did |
| **Reference** | `JointTrajectoryControllerState.reference.velocities` | What the controller **commanded**, after its own interpolation |

**The reference arm is not redundant.** Three reasons, each of which the
measured arm alone cannot cover:

1. Every pre-publication guard sees only a message's own **waypoints**. The
   controller resamples *between* them, so a commanded excursion that exists
   only at an interpolated instant is invisible to the guards.
2. `open_loop_control = true` is **measured** on this controller (CS0.3 live
   preflight, `cs03_preflight_report.json`), so its reference advances from
   what it last commanded rather than from feedback. The reference can
   therefore run away while the measured joint still lags behind it.
3. On a compliant or saturated joint the measured velocity can stay below
   0.5 rad/s while the commanded velocity does not — which is precisely the
   fault the primary abort exists to catch.

The two thresholds are deliberately **equal**: the quantity being bounded is
joint velocity, and there is no engineering reason for the commanded bound to
differ from the measured one. They are nevertheless separate named constants
(`ABORT_MEAS_VEL_PRIMARY_RAD_S`, `ABORT_REF_VEL_PRIMARY_RAD_S`) so that a
future revision cannot move one and silently move the other.

A reference reading is used only when **both** arrays are fully populated and
finite; a reading that is not is **counted**
(`reference_vel_unavailable_samples`) and never treated as zero. An unread
reference is not a safe one.

The analyser re-derives the same conclusion **offline** from the recorded
streams — `reference_vel_within_primary_abort` and
`measured_vel_within_primary_abort` — so the bound is confirmed from evidence
and not merely from the fact that the run did not abort.

### 6.2 Pre-publication guards — a bad message is never published

`validate_message()` runs on **every** message before it leaves the adapter
and returns **measured values alongside violations**, so the campaign records
what the margin actually was rather than "guard passed". A non-empty
violation list means the message is refused and never published; the refusal
is recorded and cannot vanish. Checked: strictly increasing time base; first
point at the correct lookahead; **terminal velocity exactly zero**; every
commanded position inside the envelope and |q| ≤ 2π; every commanded
velocity within π rad/s; predicted peak adoption-blend velocity within
2.0 rad/s; brake tail present, per-joint monotone, and within the
deceleration budget. Each of these is confirmed to refuse by a mutation test.

### 6.3 Data validity

A run is valid only if all hold, each recorded as a measured value:

| Gate | Requirement |
| --- | --- |
| Sample coverage | ≥ 95 % of `duration × 500 Hz` |
| `controller_state` sim-time gap | ≤ 10 ms, largest observed recorded |
| Messages seen on the wire (loopback) | equals messages published |
| Seams carrying a `reference.time_from_start` reset | equals messages published − 1 |
| Adoption latency | ≤ 2 control periods (4.0 ms); above that, decided by the attribution rule below |
| **Publish jitter p99** | **≤ 0.5 · `t_pub`** → 10 ms at S1/S3, **5 ms at S2** |
| Pre-run settle | succeeded |
| Abort | none |
| Publications after a trip (S3) | **exactly 0** |
| `error.velocities` | identically zero (asserted, then excluded) |

#### The adoption-latency acceptance rule — objective and predefined

4.0 ms is not a tolerance. It is the **resolution floor of this telemetry**:
a publication cannot be adopted before the controller's next update (one
2 ms period), and the adoption is not *observable* until the next recorded
`controller_state` sample (a second period at the measured 500 Hz).

A latency **above** 4.0 ms is an **outlier**, and what happens next is fixed
by arithmetic, not by judgement after the fact. Let `L` be the latency and
`gap` the **measured** spacing of the two samples that bracket the reset
(`t[m] − t[m−1]`, taken per adoption, never assumed from the nominal rate):

| Classification | Test |
| --- | --- |
| **Attributed to sampling** | `L − 2 ms ≤ gap` |
| **Unattributed** | otherwise |

`L − gap` is exactly `t[m−1] − S`: how long after publication the **last
sample that still showed no reset** was taken. That is the smallest
controller-side delay the data admits, because the controller cannot have
adopted before it. So the rule reads, in plain terms: *the reset was absent
one control period after publication and present at the next recorded
sample.* Everything beyond that is unobservability, not controller delay.

**Acceptance — both required, evaluated per condition over its valid
repetitions:**

1. **Zero** unattributed outliers.
2. **No** latency above the **ceiling of 10.0 ms**, whatever its
   attribution. A sampling gap explains why a late adoption was not *seen*
   sooner; it does not make an arbitrarily late adoption acceptable, and a
   ceiling that attribution can lift is not a ceiling.

The 10.0 ms ceiling is **5 control periods — a deliberately selected
threshold**, chosen as half of S1's 20 ms publication interval so that an
adoption always lands inside the publication that produced it. It is **not a
measured quantity** and nothing in CS0.3 predicts it.

A condition with no valid repetitions is **not accepted**: absence of data is
not acceptance.

Every adoption records `adoption_implied_controller_delay_s` (`L − gap`)
against its 2 ms allowance, because that is the number a live finding needs.
If the campaign shows a **systematic** implied delay above one control
period, that is a transport/scheduling measurement to report **with its
value**, not an unexplained gate failure.

**The ceiling is tighter than CS0.3's worst observed case, deliberately —
and there is a known precedent that would fail it.** CS0.3 observed one
adoption at **14.0 ms** (A2 repetition 3, seam 1) out of 60 seams, and
`CS03_RESULTS.md` §8 item 3 records that its **cause was not determined**.
Such a latency would be **rejected** here. The reason is a regime change:
CS0.3 published once per second, where 14 ms is 1.4 % of a chunk period and
harmless; at S2 the publication interval is **10 ms**, so a 14 ms adoption
means the controller adopted a message **already superseded by the next
one**. For a rolling stream that is a correctness problem. If CS0.4
reproduces an unexplained >10 ms adoption, gate 3 **FAILS**, the cause CS0.3
left unchased has to be chased, and that is the finding — not a reason to
raise the ceiling afterwards.

> **Correction, 2026-11-29.** The predicate that this rule replaces accepted
> when `adoption_latency_outlier_count == 0 OR adoption_latency_max_s is not
> None`. The second clause is true whenever *any* adoption was recorded, so
> the criterion **could not fail** — a gate that passes unconditionally is
> worse than no gate, because it reports as evidence. Found by auditing the
> gate against its own stated text ("within bound or attributed"), which the
> implementation did not enforce. Gate 3 now fails on an unattributed
> outlier, on a latency above the ceiling, and on the exact input the old
> predicate accepted; all three are asserted by mutation tests in
> `cs04_stream_wrapper_selftest.py`, and the rule itself is tested directly
> on chosen `(L, gap)` pairs rather than only through a synthetic campaign.

> **Declared risk, S2.** The 5 ms jitter gate at 100 Hz is 2.5 control
> periods and 5 `/clock` quanta — demanding for a Python publisher. This is
> declared here, before the run, as the single most likely reason for S2 to
> be recorded invalid. It is a **timing-fidelity** gate, not a safety one:
> the 100 ms lookahead absorbs late publication up to its own length
> (10 publication intervals at S2), so jitter degrades seam quality long
> before it threatens the motion — see Prediction 3.

### 6.4 Acceptance criteria — these are the gates

CS0.4 primary **PASSES** only if all of the following hold. **The §7
predictions are not gates:** the matrix passes by qualifying the
architecture competently, whether or not the model survives.

| # | PASS requires |
| --- | --- |
| 1 | All four conditions executed and recorded |
| 2 | ≥ 3 valid repetitions per condition; every attempt recorded, valid or not |
| 3 | Verified command replacement: every expected seam carries a `reference.time_from_start` reset; every message seen on the wire; adoption latency within bound or attributed |
| 4 | No commanded value outside the frozen envelope, and none above the **verified** π rad/s velocity limit, on any message of any run |
| 5 | No competing controller command producer at any point |
| 6 | No unexpected collision; pad clearance re-measured above the floor |
| 7 | **S3: the watchdog trips on `UPSTREAM_STALE`** within `[T_stale, T_stale + T_wd + t_pub]` of the last upstream chunk; **exactly one** stop message is published; **zero** messages follow it; physical settling is **verified from joint-state feedback** within `T_stop + 1.0 s`; stop distance ≤ 0.02 rad per joint; peak measured \|q̇\| does not rise after the trip |
| 8 | S0 reported before any streamed condition is interpreted, so a seam effect is separable from a baseline artefact |
| 9 | Existing production code unchanged — checked live as a preflight gate, not asserted |
| 10 | Existing 244-entry regression passing, 0 failures / 0 errors / 0 skips |
| 11 | Reproducible commands and evidence paths recorded |

### 6.5 Abort conditions

The run stops immediately, records the abort, and does **not** retry, on:
**measured** joint velocity > 0.5 rad/s (primary) or > 2.0 rad/s (backstop);
**controller-reference** joint velocity > 0.5 rad/s (primary) or
> 2.0 rad/s (backstop) — §6.1 explains why both arms are evaluated;
position tracking error > 0.15 rad; any pre-publication guard violation; a
commanded value outside the envelope; preflight disagreement with a
carried-over fact; a second command producer detected on
`/arm_controller/joint_trajectory`; pre-run settle failure; loss of
`/clock`. An abort is a **reportable primary outcome**, not a reason to
retune a condition.

> Note the asymmetry, deliberately: a **build** refusal (upstream coverage
> missing) escalates to the bounded stop, because a publication slot that
> produces no message is indistinguishable, from the controller's side, from
> an adapter that has died. A **guard** refusal raises and aborts the run —
> and even then the passive brake tail of the last published message
> guarantees a bounded stop.

### 6.6 Streaming-rate selection rule — fixed before any run

Implemented as `select_streaming_rate()` so it is code, not prose, and
cannot be adjusted to suit the answer.

A rate is **admissible** if, over its valid repetitions: publish jitter p99
≤ `0.5·t_pub`; max |seam acceleration| ≤ **4.08 rad/s²**; max tracking error
≤ **0.02 rad** (13 % of the 0.15 rad abort, 3.4× CS0.3's measured 0.0058 rad
worst case); and lookahead ≥ **4 publication intervals**.

#### The 4.08 rad/s² seam-acceleration threshold is SELECTED, not measured

This distinction is load-bearing, so state it plainly.

CS0.3 **measured** a 4.08 rad/s² artefact floor on condition A0, its
*uninterrupted* baseline (`CS03_RESULTS.md` §1 finding 6, §5.3). That number
is a property of CS0.3's own differentiation and telemetry: it is the
acceleration CS0.3 could not see past *even with no seam present*.

Here the **same numeric value** is used for a different purpose — as the
admissibility threshold on seam acceleration in the rate-selection rule.
That is a **choice**, made before any CS0.4 run, and it is the choice, not
the measurement, that the constant encodes. `select_streaming_rate()`
reports it as such: `threshold_provenance.max_seam_abs_acc_rad_s2` carries
`is_measured: false`, `kind: "deliberately selected experimental
threshold"`, and the provenance of the value.

Why this value was chosen: a streamed condition whose seam acceleration sits
at or below the floor of what the baseline measurement could resolve cannot
be distinguished from the uninterrupted baseline **by this telemetry**.
Selecting it makes the rule mean *"indistinguishable from no seam, at the
resolution available"* — the strongest claim the instrument supports.

What must **not** be inferred from it:

- It is **not** a physical or controller limit. Nothing says 4.08 rad/s² is
  safe and 4.09 is not.
- It is **not** a CS0.4 measurement. A CS0.4 result at or below it is **not**
  "within the artefact floor": CS0.4's own artefact floor has not been
  measured and may differ, because this campaign samples at a different
  publication rate.
- Passing it does **not** mean the seam is absent. It means the seam is below
  this instrument's resolution.
- A measured value above it is a **reportable outcome against a chosen
  threshold** — not proof of a defect, and not a reason to move the threshold
  after the fact.

**Among admissible rates, select the LOWEST.** Lower is preferred because
every publication is a replacement and therefore a seam: the lowest
admissible rate buys the same tracking with the fewest blends, the most
jitter headroom and the most CPU headroom.

If **no** rate is admissible, the rule returns **NO SELECTION**. That is a
reportable outcome, not a reason to relax a threshold after the fact.

> The matrix's legal rate band is itself bounded at both ends by the
> inequalities — I1 caps the publication interval at 25 ms (40 Hz) and I9
> floors it at 10 ms (100 Hz) — so 50 Hz and 100 Hz sit inside it with the
> 100 Hz end exactly on the I9 boundary. A rate outside that band needs a
> different lookahead, and the configuration will refuse to be built until
> it has one.

---

## 7. Advance predictions — the falsifiable core

Declared before any data exists. **None of these is a gate.**

**Prediction 1 — the adoption blend reproduces the reference's own
acceleration, so a rolling stream produces no measurable seam.**

At a seam the controller blends from its last commanded state `(p_b, v_b)`
on the reference to the incoming message's first point `(p₁, v₁)` one
lookahead `L` ahead. Expanding `p₁` and `v₁` about `t`:

```
a(0) = 6Δp/L² − (4v_b + 2v₁)/L
     = 6(v_b L + ½aL² + ⅙jL³)/L² − (6v_b + 2aL + jL²)/L
     = a
```

The velocity, acceleration **and** jerk terms all cancel: `a(0) = a_ref` to
third order. The blend is not a disturbance — it is an interpolation of the
reference through itself. Evaluating the **full** `a(0)` against `a_ref` over
the whole motion, all six joints, at `L = 0.100 s`:

| Quantity | Value |
| --- | --- |
| max \|a(0) − a_ref\| | **3.07e-4 rad/s²** |
| — of the 4.08 rad/s² artefact floor | **0.0075 %** |
| — of peak reference acceleration | 1.52 % |

So the predicted seam step is **four orders of magnitude below the
measurement floor**, and the prediction is: **S1 and S2 will be
indistinguishable from S0 in measured acceleration content.** This is
falsifiable in the strongest way available — if measured seam acceleration
is materially above 4.08 rad/s², the architecture, not the blend geometry,
is the cause, and that is the headline finding.

**Prediction 2 — the seam magnitude does not depend on the publication
rate.** S1 and S2 share `L`, so §7.1 predicts the same seam acceleration for
both, while the seam *count* doubles (500 → 1000). If seam magnitude tracks
`t_pub`, this prediction is wrong and that is the result.

**Prediction 3 — publish jitter, not blend geometry, is the dominant seam
contributor.** `header.stamp = 0` is the controller's documented "start now"
mode, so publish jitter becomes trajectory-time-base jitter: a message late
by δ shifts its whole time base by δ, changing the blend target by `v_ref·δ`
and hence `a(0)` by `6·v_ref·δ/L²`.

| Jitter δ | Predicted seam \|a\| | As % of the 4.08 floor |
| --- | --- | --- |
| 1 ms (the `/clock` quantum) | 0.039 rad/s² | 1.0 % |
| 5 ms (the S2 gate) | 0.197 rad/s² | 4.8 % |
| 10 ms (the S1 gate) | 0.394 rad/s² | 9.7 % |
| 100 ms (= the whole lookahead) | 3.94 rad/s² | 97 % |

> **Which 4.08 is this?** In §7 the figure is used as what it was
> measured to be — CS0.3's A0 **artefact floor**, a yardstick these advance
> predictions are compared against. In §6.6 the *same number* serves a
> different role: a deliberately selected admissibility threshold in the
> rate rule. The two uses are not interchangeable, and §6.6 says why.

The last row is the architectural point: **even a publication late by the
entire lookahead produces a seam only at the measurement floor.** The
lookahead is what makes this architecture jitter-tolerant, and that is why
`L` is 5–10 publication intervals deep (I1) rather than minimal.

**Prediction 4 — the watchdog trips at `t_upstream_stop + T_stale`, within
one watchdog tick.** Offline, for every legal configuration across a 7.5×
range of publication intervals and two lookahead depths: a single trip
instant, `5.380 s` for an upstream stop at `5.000 s` with `T_stale =
0.375 s`. The live trip must land in `[5.375, 5.405]`.

**Prediction 5 — the stop is bounded as computed.** Peak deceleration
0.485 rad/s², stop distance 0.0065 rad, settled within `T_stop + 1.0 s`,
with zero publications after the trip. If the measured deceleration exceeds
the 1.0 rad/s² budget, the brake model is wrong about this controller and
that is the result.

**Prediction 6 — tracking error stays near CS0.3's.** CS0.3 measured
0.0058 rad worst case over 15 runs at a faster reference. The primary matrix
commands a slower reference with no injected disagreement, so the prediction
is **≤ 0.01 rad** at S1 and S2. This prediction is **weak** — it extrapolates
simulator lag rather than deriving it. If a streamed condition shows
materially worse tracking than S0, that is a primary finding about streaming
and not a reason to retune.

### Reportable outcomes, declared in advance

Each is a legitimate result and none is a reason to change a condition after
the fact: (1) streaming is indistinguishable from uninterrupted — the
architecture is qualified; (2) streaming introduces measurable acceleration
content, characterised against S0; (3) S2 fails its jitter gate and only
50 Hz is admissible; (4) **no** rate is admissible; (5) the watchdog trips
late, early, or on the wrong reason; (6) the stop exceeds its deceleration
budget or its distance bound; (7) settling is not achieved inside the bound;
(8) a run aborts on velocity or tracking error; (9) a preflight disagreement
with a carried-over CS0.3 fact — the live observation wins and the campaign
stops to reconcile.

---

## 8. Relationship to the supplementary campaign (audit item 5)

`CS04_EXPERIMENT_CONTRACT.md` and its nine conditions B0–B7 are
**preserved in full and unchanged**, and are reclassified as **supplementary
characterisation**. They are explicitly **not a prerequisite** for the
primary matrix.

| | Primary S0–S3 | Supplementary B0–B7 |
| --- | --- | --- |
| Question | Does this streaming architecture execute safely? | How does the controller respond to a commanded disagreement? |
| Classification | Architecture qualification | Controller characterisation |
| Varies | publication rate; upstream health | blend window Δt; seam rate P; disagreement ε_p |
| Injected disagreement | **none** | 0.002–0.010 rad |
| Upstream source | yes, with a watchdog | none — frozen plan |
| Prerequisite for the other | **no** | **no** |

Preserved without modification: the contract document (apart from a status
banner pointing here), all nine conditions, `cs04_common.py`,
`cs04_run_condition.py`, `cs04_campaign.py`, `cs04_analyze.py`,
`cs04_synthetic.py`, `cs04_preflight.py`, `cs04_selftest.py` (1374 checks),
`cs04_pipeline_test.py` (75 checks), and every CS0.3 file and evidence
artefact. The offline tests assert this directly: the nine conditions are
still exactly nine with their original names and order, the supplementary
2.0 rad/s abort is unchanged, and the primary matrix reuses CS0.4's
reference and envelope **function objects**, not copies.

The two label namespaces are asserted disjoint.

---

## 9. Reproduction

**Offline — runs now, no simulator, no ROS runtime:**

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace

# the primary architecture: adapter, watchdog, guards, rate rule
python3 scripts/chunk_safety/cs04_stream_selftest.py           #  224 checks

# the three runtime wrappers, end-to-end analysis, gate mutations
python3 scripts/chunk_safety/cs04_stream_wrapper_selftest.py   #  208 checks

# the frozen configuration of every primary condition, as data
python3 scripts/chunk_safety/cs04_stream_adapter.py            # JSON snapshot

# the supplementary campaign's tests, unchanged
python3 scripts/chunk_safety/cs04_selftest.py                  # 1374 checks
python3 scripts/chunk_safety/cs04_pipeline_test.py             #   75 checks
python3 scripts/chunk_safety/cs03_selftest.py                  #  170 checks
```

All five suites pass as of 2026-11-29 on this working tree — **2051 checks,
0 failures.**

**Live — NOT YET AUTHORIZED. Requires approval and a manual freeze of this
contract. No simulator has been started.** The commands, once authorized:

```bash
source /home/sachin/ur5e_ws/install/setup.bash

# the whole primary matrix: clean-slate assert, launch, preflight, 12 runs,
# teardown, orphan census, offline analysis
python3 scripts/chunk_safety/cs04_stream_campaign.py

# one condition; or each repetition in its own fresh launch
python3 scripts/chunk_safety/cs04_stream_campaign.py --conditions S3 --reps 3
python3 scripts/chunk_safety/cs04_stream_campaign.py --split-reps

# one run against an already-running simulator
python3 scripts/chunk_safety/cs04_stream_run_condition.py \
    --condition S3 --rep 1 --out /tmp/cs04_s3

# reanalysis of preserved evidence -- offline, no simulator needed
python3 scripts/chunk_safety/cs04_stream_analyze.py \
    --campaign evidence/cs04_stream_campaign_<ts>
```

---

## 10. Readiness for LIVE qualification (audit item 9)

### Complete and offline-verified

| Item | State |
| --- | --- |
| Reusable rolling streaming adapter | **done** — `cs04_stream_adapter.py`, ROS-free, injected clock and sink |
| Upstream staleness watchdog, rate-independent and latching | **done** |
| Bounded active stop + passive brake tail on every message | **done** |
| Pre-publication guards (envelope, limits, blend, brake, terminal zero) | **done**, each confirmed by a mutation test |
| Configuration inequalities I1–I13, enforced at construction | **done** |
| Streaming-rate selection rule | **done**, as code |
| Condition matrix S0–S3 with audit-label mapping | **done** |
| Offline test suite, adapter | **done** — 224 checks, 0 failures |
| Preflight tooling | **reused unchanged** (`cs04_preflight.py`) |
| Campaign bring-up / teardown / process-census tooling | **reused** (`cs04_campaign.py` `Session`, `bring_up`, `strays`) |
| **Runtime wrapper 1 — the ROS node** | **done** — `cs04_stream_run_condition.py` |
| **Runtime wrapper 2 — campaign orchestration** | **done** — `cs04_stream_campaign.py` |
| **Runtime wrapper 3 — offline analysis** | **done** — `cs04_stream_analyze.py` |
| Offline test suite, the three wrappers | **done** — 208 checks, 0 failures |

### The three runtime wrappers — written 2026-11-29

They were held back until the matrix was settled, so that a matrix change
could not orphan them. They now exist and are offline-verified, and they
**reuse rather than duplicate** — asserted by object identity in
`cs04_stream_wrapper_selftest.py` §1, so the two campaigns cannot sample the
controller differently:

1. **`cs04_stream_run_condition.py`** — the ROS node. `StreamRunnerNode`
   **subclasses** `cs04_run_condition.RunnerNode`, inheriting its
   subscriptions, QoS, queue depth, callbacks, CSV row shape (including "an
   empty array is recorded as empty, never as zeros"), loopback capture,
   `measured()`, `settle()` and `spin()` unchanged. It adds only what the
   streaming architecture needs: `reference_pos_vel()` (the commanded anchor,
   position *and* velocity — `reference_now()` returns positions only, which
   is not enough to compute a brake), `publish_stream()` with an independent
   finiteness guard at the wire boundary, `settle_stop()` for the §5.4
   measured settle, and the post-trip silence watch that *measures* the
   required zero rather than trusting it.
2. **`cs04_stream_campaign.py`** — round-robin orchestration over the 12
   runs, reusing `cs04_campaign.Session`, `bring_up` and `strays`, so the
   clean-slate assert, the process-group teardown and the orphan census are
   the reviewed ones and `cs04_preflight.py` is the preflight exactly as §3
   requires.
3. **`cs04_stream_analyze.py`** — adoption and replacement via
   `reference.time_from_start` reset, the effective blend window per seam,
   measured publication frequency, gaps and jitter p99, reference and
   measured velocities, reference acceleration and braking envelope, tracking
   and endpoint error, watchdog activation latency, stopping time,
   displacement and physical settling, the active-versus-passive brake
   attribution, the eleven acceptance gates, and the rate-selection rule
   applied to the measured values.

**Two defects were found by performing that implementation and verification,
and both are fixed.** Recorded here because the second one would have
corrupted every seam measurement in the campaign:

- **`validate_message()` did not catch a NaN in a non-terminal velocity.**
  Every bound in that guard is an inequality and an inequality against NaN is
  False, so a NaN *satisfied* a bounds check. Four of the five nonfinite cases
  were caught anyway, by side effects (a NaN position by the envelope check, a
  nonfinite terminal velocity by the `!= 0.0` check, any `inf` by the limit
  comparisons), but a NaN in a mid-message velocity passed everything. An
  explicit finiteness check now runs first and is independent of every bound,
  with a second independent check at the wire boundary. A malformed point also
  made the guard raise `IndexError` instead of returning a refusal; it now
  returns the refusal. The adapter's 224-check suite still passes unchanged.
- **CS0.3's seam window cannot be reused at streaming rates.**
  `cs04_analyze.seam_samples()` searches `[-0.020, +0.080] s` around a
  publication, which at S1's 20 ms and S2's 10 ms intervals opens two
  publications *before* the message being analysed. Measured symptom: an
  adoption preceding its own publication, **−18.1 ms on 8 of 8 probe
  messages**. The analyser brackets each message's search by the *next*
  message's publication and asserts the brackets are disjoint and one-to-one.

**One clarification to §4.2's message counts.** Publication spans the 10.0 s
**motion**, not the 11.5 s recording window — the trailing window exists to
record the settle, as it does in the supplementary campaign where the plan
simply runs out of chunks. The runner stops ticking the adapter at
`motion_t = MOTION_T_S`, which is what makes S1 = 501 and S2 = 1001 right;
streaming through the trailing window would publish 576 and 1151 instead.
Both counts are now confirmed offline against the real adapter, along with
S0 = 1 and S3 = 269 TRACK + exactly 1 stop.

**Runtime budget:** 12 runs × ≈ 17 s ≈ 3.5 minutes of motion plus launch,
preflight and teardown — comfortably inside the ~30–40 min window after which
this simulator is known to degrade (`docs/HANDOFF_M3.md`). Per-run settle
time is recorded so degradation is visible. A fresh instance is used for
anything load-bearing.

### Not complete

**Approval and a manual freeze of this contract.** That is the only remaining
gate, and it is the user's decision.

### Verdict

**READY for live qualification pending approval and manual freeze of this
contract.** The safety-critical logic — the trip condition, the bounded stop,
and every pre-publication guard — plus all three runtime wrappers are
complete and verified offline, which is the part that must not be debugged
against a live robot. **Nothing in this contract has been run against a
simulator, and nothing will be until approval is given.**

---

## 11. Amendments — dated, append-only

Any change after this contract is frozen is appended here with its date and
reason, never applied by editing the sections above.

*(none yet — this contract is not yet frozen)*

### Pre-freeze revisions — 2026-11-29, CS0.4 final pre-live review

These are **not** amendments: the contract was still a draft, so they were
applied to the sections above rather than appended. They are listed here so
the freeze records what the review changed. Review items 1 and 5 required no
change to the contract.

| # | Review item | Outcome | Where |
| --- | --- | --- | --- |
| 1 | Watchdog gate permits exactly one braking message, then zero | **already satisfied — verified, not changed.** `tick()` evaluates the watchdog *before* the publication decision, `STOPPING` emits one `STOP` and moves to `STOPPED`, and `STOPPED` returns `None` unconditionally. The runner keeps ticking the adapter after the stop and any message returned is counted and **not published**. Gate 7 requires `stop_messages == 1` and `messages_published_after_trip_total == 0`; asserted offline by `test_s3_stop_and_silence` (3.5 s of further ticks, zero publications, no auto-rearm even when upstream returns). | §5.1, §6.4 gate 7 |
| 2 | Primary 0.5 rad/s abort must cover controller-reference **and** measured velocity | **CORRECTED.** It covered the measured arm only; the reference velocity was read for anchoring but never compared against the threshold. Added `ABORT_REF_VEL_PRIMARY_RAD_S` (0.5 rad/s, same bound, separate constant), evaluated live on every tick via `reference_pos_vel()`, with unreadable readings counted rather than zeroed, plus an offline re-derivation from the recorded streams. | §6.1, §6.5 |
| 3 | 4.08 rad/s² must be documented as a deliberately selected threshold, not the measurement artefact floor | **CORRECTED.** It was justified by provenance as CS0.3's measured floor. Reframed: the value is carried over, the **role** is a selected pre-run admissibility threshold. `select_streaming_rate()` now reports `threshold_provenance…is_measured: false`. §7's uses, which legitimately compare predictions against the *measurement*, are left intact and distinguished. | §6.6, §7 |
| 4 | Latency attribution above 4 ms must have an objective, predefined acceptance rule | **CORRECTED.** The old predicate (`outlier_count == 0 OR max_s is not None`) could not fail. Replaced with the arithmetic attribution rule plus a 10.0 ms selected ceiling, implemented as one pure function and tested directly on chosen `(L, gap)` pairs as well as by gate-3 mutations. The CS0.3 14.0 ms precedent that this ceiling would reject is declared in advance. | §6.3 |
| 5 | Record CS0.1 / CS0.2 as user-supplied terminal evidence | **RECORDED** in `PROJECT_STATUS.md` §2.1, classified as user-supplied and not independently reproduced. Six of the reported figures were separately corroborated live and are listed as such; Gazebo 8.11.0, the GPU identity and the whole 244-test result remain user-supplied only — no `colcon test` was run. | `PROJECT_STATUS.md` §2.1 |

Offline suites after these corrections: **2051 checks, 0 failures** across all
five (`cs04_stream_wrapper_selftest` 208, `cs04_stream_selftest` 224,
`cs04_selftest` 1374, `cs04_pipeline_test` 75, `cs03_selftest` 170). No
simulator was started.
