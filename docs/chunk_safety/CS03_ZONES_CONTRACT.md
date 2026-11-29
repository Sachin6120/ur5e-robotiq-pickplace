# CS3 — virtual safety-zone enforcement contract

**Status: FROZEN for live evaluation.**
A separate explicit live authorization is still required before any CS3
campaign; the freeze alone does not authorize a simulator run.
`cs3_campaign.py` reads this banner and refuses to launch while it is a draft.
That refusal was exercised before this freeze — see section 14.

## 0. Naming, and why it matters here

This milestone is **CS3**: virtual keep-out zone enforcement for synthetic
policy-generated action chunks. It is **not** CS0.3, the controller seam
response qualification whose documents are `CS03_EXPERIMENT_CONTRACT.md` and
`CS03_RESULTS.md` and whose code is `scripts/chunk_safety/cs03_*.py`. The two
share an unfortunate numeric prefix because this file's name follows the
`CS03_*` document convention already in the directory.

Disambiguation rule used everywhere in CS3:

| Thing | CS0.3 (historical) | CS3 (this milestone) |
| --- | --- | --- |
| Code files | `cs03_*.py` | `cs3_*.py` |
| Identifiers | `CS03_`, `cs03_` | `CS3_`, `cs3_` |
| Conditions | `A0`..`A4` | `Z0`..`Z5` |
| Contract | `CS03_EXPERIMENT_CONTRACT.md` | `CS03_ZONES_CONTRACT.md` (this file) |

Where this document says "the CS0.3 pathway" it means the qualified low-rate
trajectory replacement execution path: `cs03_run_condition.py`'s runner,
`cs03_preflight.py`, `cs03_campaign.py`'s session management, and the CS12R
pre-command observability gate. CS3 reuses all of it **unchanged**.

## 1. Authority, and what is NOT claimed

Current authority for the chunk-safety line is
`docs/chunk_safety/PROJECT_STATUS.md`. As of this draft it records:

* **CS0.3 PASS / LIVE** — the qualified low-rate trajectory replacement
  pathway. This is the execution pathway CS3 uses.
* **CS0.4 FAIL / LIVE, closed** — 50/100 Hz streaming was not qualified.
  CS3 does **not** attempt to recover streaming and makes no streaming claim.
* **CS12 FAIL / LIVE, preserved** — not reclassified by CS3.
* **CS12R PASS / LIVE** — 15/15 valid runs, 63/63 adoption markers, six paired
  acceleration reductions of 92.52 %, 93.46 %, 93.00 %, 75.30 %, 76.98 % and
  75.38 %, production regression 244/244. CS3 reuses its pre-command
  observability gate and its telemetry readiness.

**CS3 does not claim certified protective stopping.** The filter is a
software pre-publication check inside a simulated experiment. It has no
safety rating, no independent channel, no fault detection and no guaranteed
reaction time. It is not a functional-safety device and must not be described
as one. Specifically:

* Rejecting a command does **not** stop motion already in progress. What
  happens next is whatever the controller already holds; section 6 is the
  entire answer to that, and it is bounded by what section 6 actually
  validates.
* CS3 is **not** a collision checker. It answers exactly one question: does
  the robot enter the declared virtual box. The table, the manipulated
  object, self-collision and every other scene body are out of scope.
* No CBF-QP, no Pinocchio, no ACT, no new streaming architecture, and no
  second zone-enforcement method are implemented or compared.

### 1.1 Claim boundary — retained verbatim

These five statements are the boundary of what CS3 claims. They are retained
explicitly and must survive any later edit of this document:

1. **Plan-preparation-time geometric validation.** The filter runs during plan
   preparation, before the run starts. The stored decision is applied at the
   publication instant.
2. **No real-time online filtering qualification.** Measured per-candidate
   latency is reported, not qualified. No control-loop deadline is claimed or
   met.
3. **No hardware safety certification.** No safety rating, no independent
   channel, no fault detection, no guaranteed reaction time. Not a functional
   safety device.
4. **The F2 braking fallback is offline verified only.** Z5 selects and
   executes F1. F2 is exercised in `cs3_selftest.py` and has never run in the
   simulator, let alone on hardware.
5. **Negative capsule clearance is not necessarily actual robot mesh
   penetration.** The capsules over-approximate the links (section 3.2), so a
   reported violation can occur while the real mesh is still outside the box.
   A CS3 rejection means "the conservative enclosure entered the zone", not
   "the robot entered the zone".

## 2. Robot model, reference frame and forward kinematics

### 2.1 Model source

The model is the project's own description, expanded with the same arguments
the CS0.3/CS12R campaign launch uses:

```
ur5e_robotiq_description/urdf/ur5e_robotiq.urdf.xacro
    gripper_model:=parallel_jaw  enable_camera:=false
```

so the filter reasons about the same robot the simulator spawns.

### 2.2 Forward kinematics

MoveIt's Python bindings are **not installed** in this workspace — verified by
import probe: `moveit`, `moveit_py` and `moveit.core` all fail to import —
so MoveIt's `RobotModel`/`RobotState` FK is not reachable from Python here.
`PyKDL` is installed but `kdl_parser_py` is not, so a KDL chain would have to
be hand-built from the URDF regardless.

CS3 therefore parses the expanded URDF with the Python standard library
(`xml.etree.ElementTree`) and composes the transforms a URDF defines: for
each joint, parent-to-child is the joint `origin` followed by the joint's own
motion about its declared `axis`. No DH parameters are introduced and no
kinematics file is re-derived. **No library is installed for CS3**: the
dependencies used are `numpy`, `scipy` and the standard library, all already
required by this repository. Pinocchio is not used.

Independent verification, not self-consistency: `cs3_selftest.py` builds an
equivalent chain in **PyKDL** for every modelled link and compares
`ChainFkSolverPos_recursive` against the filter's own FK. Measured agreement
over 25 random configurations spanning ±1.2 rad about P0, for all 13 modelled
links: **max |Δposition| ≤ 4e-16 m and max |ΔR| ≤ 4e-16**. PyKDL is imported
only by the test; the filter does not depend on it.

### 2.3 Reference frame

Every zone, every clearance and every witness point is expressed in
**`base_link`**. `cs3_geometry.KeepOutZone` refuses any other frame at
construction. `config/scene.yaml` puts the robot base at world
`z = 0.75`, the table surface height, so the declared zone's
`z ∈ [0.54, 0.76]` in `base_link` is world `z ∈ [1.29, 1.51]` — a frame
mix-up would move the zone into or through the table, and the offline tests
assert both the base-frame identity and these world heights.

## 3. Robot collision representation, and its limitations

### 3.1 What is represented

Thirteen links are enclosed, in kinematic order: `base_link_inertia`,
`shoulder_link`, `upper_arm_link`, `forearm_link`, `wrist_1_link`,
`wrist_2_link`, `wrist_3_link`, `ur_to_robotiq_link`, `gripper_base_link`,
`jaw_fixed_link`, `pad_fixed_link`, `jaw_moving_link`, `pad_moving_link`.

**TCP-only checking is explicitly insufficient and is not used.** Case Z3
exists to prove it: an arm link enters the zone while every gripper link
stays more than 0.19 m clear, and the filter rejects it.

### 3.2 How it is represented

Each link's geometry is enclosed in one **capsule** — a line segment plus a
radius — derived from the link's own geometry vertices in the link frame,
after applying each geometry element's origin:

* axis: the dominant principal axis (SVD) of those vertices, with the sign
  fixed by making the largest-magnitude component positive, so repeated fits
  on identical input are bit-identical;
* endpoints: the extreme projections of the vertices onto that axis;
* radius: the maximum perpendicular distance of any vertex from that axis.

A capsule is convex, so enclosing every vertex encloses the convex hull of
the mesh and therefore the mesh. The enclosure is asserted at fit time and
re-checked in the offline suite. The approximation is an
**over-approximation**: a clearance computed against it is a lower bound on
the true clearance, so looseness costs false rejections and never missed
detections.

Arm-link capsules are derived from the UR5e STL **collision** meshes shipped
in `ur_description`, read with a standard-library binary/ASCII STL reader.

### 3.3 Frozen enclosure table

Derived values, as `cs3_geometry.RobotModel.describe()` emits them; the
campaign records this table in its evidence and the offline suite re-derives
and re-verifies it.

| Link | source | vertices | capsule length m | radius m |
| --- | --- | ---: | ---: | ---: |
| base_link_inertia | collision | 1260 | 0.152063 | 0.087051 |
| shoulder_link | collision | 4200 | 0.163365 | 0.115954 |
| upper_arm_link | collision | 5976 | 0.545830 | 0.121021 |
| forearm_link | collision | 3192 | 0.492823 | 0.082957 |
| wrist_1_link | collision | 3570 | 0.123615 | 0.078072 |
| wrist_2_link | collision | 4050 | 0.114682 | 0.059065 |
| wrist_3_link | collision | 426 | 0.082551 | 0.047425 |
| ur_to_robotiq_link | collision | 2928 | 0.075691 | 0.040743 |
| gripper_base_link | **visual** | 8 | 0.060000 | 0.021213 |
| jaw_fixed_link | **visual** | 8 | 0.031500 | 0.012530 |
| pad_fixed_link | collision | 8 | 0.038000 | 0.011180 |
| jaw_moving_link | **visual** | 8 | 0.116500 | 0.012530 |
| pad_moving_link | collision | 8 | 0.085000 | 0.030180 |

### 3.4 Declared limitations of the approximation

1. **One capsule per link is loose where a link is not slender.** It is tight
   for `upper_arm_link` and `forearm_link`; for `shoulder_link` the capsule
   radius 0.115954 m is close to that link's bounding-sphere radius. The cost
   is conservatism, i.e. possible false rejections near the zone.
2. **Concavity is ignored.** A zone reaching into a concave pocket of a link
   is reported as a violation although the real geometry would clear it.
3. **The parallel-jaw gripper links carry no `<collision>` geometry** in this
   model — `gripper_base_link`, `jaw_fixed_link` and `jaw_moving_link` have
   only `<visual>`. CS3 reads their visual geometry so the jaws are
   represented rather than invisible. This is a filter-local reading of the
   existing description. It does **not** add, modify or claim collision
   geometry anywhere in production, and it does not touch the Stage-2D
   gripper-collision-geometry question, which remains unauthorized and
   unstarted.
4. **`gripper_jaw_joint` is prismatic and is not commanded by the arm
   trajectory.** Rather than assume an aperture, the moving jaw and its pad
   are enclosed over the joint's **full declared travel, 0.000–0.085 m**, so
   the enclosure is valid at every aperture. That is why `jaw_moving_link`'s
   capsule is 0.1165 m long (0.0315 m of geometry plus 0.085 m of travel) and
   `pad_moving_link`'s radius is 0.030180 m rather than 0.011180 m.
5. **Primitive sampling is inflated, not interpolated.** Boxes use their
   exact eight corners. A cylinder would be sampled as a 32-gon with its
   radius scaled by `1/cos(π/32)` so the sampled polygon circumscribes the
   true circle; a sphere uses its bounding cube. No primitive is
   under-sampled. (The current model contains no cylinder or sphere collision
   geometry on the modelled links; the handling is declared so that a model
   change cannot silently under-approximate.)
6. **Self-collision, the table, the object and every other body are out of
   scope,** as stated in section 1.
7. **A negative clearance is a capsule violation, not a proven mesh
   violation.** Because the enclosure is strictly larger than the link, a
   reported penetration may correspond to real geometry that is still clear of
   the box. The sign is trustworthy in one direction only: a POSITIVE
   certified clearance does imply the real geometry is clear by at least that
   much. This asymmetry is deliberate and is restated in section 1.1.

## 4. The keep-out zone

One configurable axis-aligned box. `cs3_filter.evaluate` accepts any
`KeepOutZone`; the frozen campaign value is:

| Field | Value |
| --- | --- |
| Name | `CS3_ZONE_A` |
| Frame | `base_link` |
| Lower corner | `(0.40, −0.18, 0.54)` m |
| Upper corner | `(0.62, 0.02, 0.76)` m |
| Size | `0.22 × 0.20 × 0.22` m |
| Centre | `(0.51, −0.08, 0.65)` m |
| World z span | `1.29 .. 1.51` m (base at world z = 0.75) |

It was placed, by the recorded offline sweep in section 9, so that the
nominal CS0.3 reference motion clears it by a usable margin while remaining
reachable by a plausible policy deviation — which is the only configuration
in which the six cases below are all simultaneously meaningful.

### 4.1 Distance computation

Clearance of one link at one configuration is
`segment-to-box distance − capsule radius`.

The segment-to-box distance is **exact and closed form**, not iterative.
Writing `p(t) = a + t(b−a)`, the squared distance to the box is
`Σ_k max(lo_k − p_k, p_k − hi_k, 0)²`. Each term is piecewise linear in `t`
with at most two breakpoints, so the whole function is a convex piecewise
quadratic with at most six interior breakpoints; on each sub-interval the
active face set is fixed and the minimiser follows in closed form. There is
no tolerance and no iteration count, and the result is bit-reproducible for
identical input. Verified in the offline suite against 20001-point dense
sampling over 500 randomised segment/box pairs: agreement within the dense
grid's own resolution, with the exact value never above the dense minimum.

Penetration **depth** is reported separately and is a **sampled estimate** on
a fixed 65-point grid, because depth inside a box is concave and cannot be
minimised the same way. Depth is a reporting metric only; it is never used
for an accept/reject decision.

## 5. Clearance margin, trajectory sampling and the interpolation model

### 5.1 Required clearance margin

**`CLEARANCE_MARGIN_M = 0.050 m`.** A candidate is accepted only when its
certified clearance **strictly exceeds** this value. Build-up:

| Term | Value | Basis |
| --- | ---: | --- |
| Tracking allowance | 0.041814 m | 0.0100 rad/joint × Σ R_j = 4.181350 m/rad; verified live, see 8.3.1 |
| Model / numerical allowance | 0.005000 m | model-vs-simulator and float slack |
| **Subtotal** | **0.046814 m** | |
| **Declared margin** | **0.050000 m** | subtotal rounded up |

The per-joint tracking allowance **0.0100 rad** is **1.69×** the worst
measured-versus-reference position error in the qualified CS12R campaign
(**0.005912 rad**, run `M1_rep3`, `wrist_3_joint`) and half the 0.02 rad CS0.4
admissibility bound. Applying it to all six joints at once is itself
conservative.

That 0.005912 rad figure was **re-derived during the pre-live review** by
running `cs3_analyze.tracking_check` — the very function that gates CS3 runs —
over all 15 CS12R runs and all 56276 applicable samples, and it reproduces
the figure `CS12R_RESULTS.md` reports exactly. Note that each CS12R
`run_record.json` also carries a looser `max_abs_tracking_error_rad` of up to
0.006568 rad: that is the runner's live comparison of the latest
`/joint_states` callback against the latest `/arm_controller/controller_state`
callback, with no time pairing. The two are different measurements of the same
phenomenon and neither contradicts the other; CS3's gate uses the sim-time
paired figure and records its worst pairing gap so the pairing stays
auditable.

`R_j` is the per-joint reach bound in section 5.3. Frozen values, in metres
per radian: `shoulder_pan 1.237175`, `shoulder_lift 1.237175`,
`elbow 0.812175`, `wrist_1 0.397941`, `wrist_2 0.298241`,
`wrist_3 0.198641`; sum `4.181350`.

Inter-sample motion is **not** folded into this margin. It is subtracted
exactly, per interval, by section 5.3.

### 5.2 Sampling resolution and the controller interpolation model

**`SAMPLE_DT_S = 0.002 s`** — one controller period at the measured 500 Hz
update rate, so the filter samples the interpolation at the rate the
controller evaluates it.

`JointTrajectoryController` 4.40.1 interpolates between consecutive
trajectory points with a **cubic Hermite spline on the commanded positions
and velocities**, and on adoption blends from its **current reference
position and velocity** to the new trajectory's first point. This is the same
model `cs12_smoothing.validate_cubic_segment` already validates against. CS3
evaluates both parts:

1. the **adoption blend**, from the reference state the chunk would be
   adopted from to the chunk's first waypoint;
2. every **inter-waypoint** cubic Hermite segment of the chunk body.

Waypoint-only and endpoint-only checking are explicitly insufficient. Case Z2
proves it: its start state and all of its waypoints clear the zone by more
than the margin, and its interpolated path does not.

Because `header.stamp` is zero under the CS0.3 pathway, a chunk's time base
begins at adoption, so publication jitter changes **which reference state the
blend starts from**, not the blend's duration. The adoption blend is
therefore evaluated from **every** reference state the preceding trajectory
occupies in `[−0.050, +0.050] s` about the nominal instant, sampled at
`SAMPLE_DT_S`: **51 start states** per replacement chunk. `ADOPTION_JITTER_S
= 0.050 s` is the frozen CS0.3 publication-jitter bound; CS12R measured zero
recorded jitter, so this is a bound and not an expectation.

#### 5.2.1 The adoption claim is restricted to the evaluated grid

**The 51-state grid does NOT cover intermediate adoption instants
conservatively, and no continuous-time adoption guarantee is claimed.**

Trajectory time *is* covered continuously, by the per-interval bound in
section 5.3. Adoption time is **not**. The evaluated start states are the
preceding trajectory's reference states read at a 2 ms grid;
`cs3_filter.reference_state_at` snaps to that grid, so an adoption instant
strictly between two grid points produces a start state that was never
evaluated. No additive term covering between-grid-point adoption states is
applied.

The certified clearance of a replacement chunk is therefore certified **for
the 51 evaluated adoption states**, at a 2 ms grid over ±0.050 s, and for no
other adoption instant.

Measured sensitivity, so the size of the gap is visible rather than hidden —
blend-only certified clearance across the full grid, for every replacement
chunk of the executed cases:

| Chunk | grid min m | grid max m | span m | worst adjacent step m |
| --- | ---: | ---: | ---: | ---: |
| Z0 chunk 1 | +0.093914 | +0.095025 | 1.111e−03 | 5.985e−04 |
| Z0 chunk 2 | +0.110749 | +0.113582 | 2.833e−03 | 1.556e−03 |
| Z0 chunk 3 | +0.139356 | +0.142837 | 3.481e−03 | 1.941e−03 |
| Z0 chunk 4 | +0.167570 | +0.170223 | 2.653e−03 | 1.504e−03 |
| Z0 chunk 5 | +0.184624 | +0.185648 | 1.024e−03 | 5.910e−04 |
| Z4 chunk 1 | +0.071037 | +0.072166 | 1.129e−03 | 6.057e−04 |
| Z4 chunk 2 | +0.088278 | +0.091166 | 2.889e−03 | 1.580e−03 |
| Z4 chunk 3 | +0.117707 | +0.121271 | 3.564e−03 | 1.976e−03 |
| Z4 chunk 4 | +0.146918 | +0.149647 | 2.729e−03 | 1.536e−03 |
| Z4 chunk 5 | +0.164660 | +0.165716 | 1.056e−03 | 6.050e−04 |
| Z5 replacement | +0.088792 | +0.089237 | 4.443e−04 | 2.123e−04 |

The worst variation between adjacent grid states is **1.976e−03 m**. That is
a **measurement on the frozen cases, not a bound**: it is reported so a reader
can judge the practical size of the restriction, and it must not be quoted as
a guarantee for arbitrary adoption instants or arbitrary candidates.

`cs3_selftest.py` pins the grid's structure, demonstrates that a genuinely
off-grid adoption state is absent from the evaluated set, and records this
sensitivity. The live analyzer additionally gates on measured publication
jitter lying inside ±`ADOPTION_JITTER_S`, because jitter outside that window
would place the real adoption instant outside everything evaluated.

### 5.3 Why sampling is sound: the per-interval Lipschitz bound

Sampling alone could step over a thin violation, so CS3 does not rely on the
samples. For each arm joint `j`, `R_j` bounds the distance from joint `j`'s
axis to any point of any enclosure distal to `j`, in **every**
configuration: every distal transform is a rotation composed with a fixed
translation, so by the triangle inequality that distance cannot exceed the
sum of joint-origin translations along the tree path to a distal link plus
that link's largest capsule endpoint offset and radius. Distance to the joint
**origin** bounds distance to the joint **axis**, so the bound is conservative
twice over, and it is configuration independent by construction.

Any enclosed point therefore moves at most `Σ_j R_j |Δq_j|` between two given
configurations.

**Net endpoint displacement alone is NOT a valid interval bound.** The
interpolant is a cubic, so its derivative is a quadratic and may change sign
*inside* a sampling interval; a joint that reverses within the interval
returns to a nearby value, and `|Δq_j|` then under-states how far it actually
travelled. This is not hypothetical: a 2 ms interval with equal endpoint
positions and endpoint velocities `+2.0` and `−2.0 rad/s` has **zero** net
displacement and a measured enclosure excursion of **9.24e−04 m**.

CS3 therefore bounds each interval with the Hermite form itself. On
`s = (t − t_i)/h`,

```
q(s) − q(t_i) = h01(s)(q_{i+1} − q_i) + h10(s)·h·v_i + h11(s)·h·v_{i+1}
```

with `h01(s) = 3s² − 2s³ ∈ [0,1]` and `|h10|, |h11| ≤ 4/27 ≈ 0.148148` on
`[0,1]` (both derivative-carrying bases peak at `4/27`). Hence per joint

```
max |q_j(t) − q_j(t_i)|  <=  |Δq_j| + (4/27)·h·(|v_{i,j}| + |v_{i+1,j}|)
```

and, by the same per-joint reach argument,

```
clearance(t) >= min(clearance(t_i), clearance(t_{i+1}))
                - Σ_j R_j ( |Δq_j| + (4/27)·h·(|v_{i,j}| + |v_{i+1,j}|) )
```

This is `cs3_filter.interval_motion_bound`. It uses the interpolant's own
Hermite velocities at both interval endpoints and the interval's **actual**
duration `h`, not the nominal `SAMPLE_DT_S`.
`cs3_geometry.RobotModel.motion_bound_m` remains the pure configuration-pair
map and its docstring forbids substituting it for the interval bound.

The **certified clearance** is the minimum of the expression above over every
interval. It is a lower bound on the true continuous-time clearance of the
commanded path in **trajectory time** — see section 5.2.1 for the separate and
explicitly restricted treatment of **adoption** time.

The offline suite checks the bound three ways: against the explicit reversal
above, against 120 randomised Hermite segments with sign-reversing endpoint
velocities and interval durations up to 0.050 s, and by confirming the
velocity-aware bound strictly exceeds the net-displacement value on a real
replacement chunk.

Measured interval bounds at the experiment's own speed: the worst binding
interval is **1e−06 .. 0.013006 m** across all six cases, and
**1e−06 .. 0.010809 m** across the accepted Z0 and Z4 plans.

### 5.4 Actual-state clearance evaluation

`cs3_filter.measured_clearance` evaluates the **same** enclosures and the
**same** exact distance function at a **measured** joint state, with **no
margin applied**. During live evaluation this is computed by `cs3_analyze.py`
from the `*_joint_states.csv` the unchanged CS0.3 runner already records, and
again from the controller's own `reference.positions` in
`*_controller_state.csv`. A measured clearance at or below zero is a recorded
zone penetration. Trace sampling for the recorded clearance series is every
10th 500 Hz sample (20 ms); the reported extrema are taken over the **full**
rate, so nothing can hide between trace samples.

## 6. Rejection and fallback

### 6.1 What rejection does and does not do

Rejection prevents **publication**. It does not stop ongoing motion. Under
the CS0.3 pathway the controller continues executing the trajectory it
already holds.

### 6.2 Rejection reasons, recorded separately

| Reason | Meaning |
| --- | --- |
| `nonfinite_candidate` | NaN or ±inf in a position, velocity or time |
| `malformed_candidate` | wrong joint count, empty, non-increasing or non-positive times, or non-zero terminal velocity (which the controller's own `validate_trajectory_msg` would reject) |
| `outside_evaluation_envelope` | outside the CS3 evaluation domain, `EVAL_ENVELOPE_RAD = 2.0 rad` per joint about P0 |
| `joint_limit_violation` | interpolated position beyond the robot's ±2π limit |
| `zone_violation` | certified clearance does not exceed the margin |

`EVAL_ENVELOPE_RAD` is deliberately wide enough that **every** unsafe case
Z1/Z2/Z3 is rejected on `zone_violation` alone, so the zone is demonstrably
the binding criterion rather than an envelope guard doing the work. The
offline suite asserts `reasons == ['zone_violation']` for each. It is **not**
a publication envelope: the unchanged CS0.3
`assert_plan_within_envelope` guard remains a separate, later gate that only
accepted trajectories ever reach.

### 6.3 Fallback selection rule — ordered, predeclared, no search

* **F1 — `active_trajectory_tail`.** The remaining waypoints of the
  already-adopted trajectory, evaluated as a candidate from the reference
  state at the rejection instant. Under the CS0.3 pathway every chunk carries
  a mandatory zero-velocity stop tail, so the held trajectory reaches rest on
  its own; F1 is taken only if that remainder is itself certified clear.
  Executing F1 means **publishing nothing further**.
* **F2 — `bounded_quintic_brake`.** A bounded deceleration to rest from the
  reference state at the rejection instant, built with the already-validated
  `cs12_smoothing.quintic_splice` (matching position, velocity and
  acceleration at both ends; terminal state is rest with zero acceleration;
  stopping displacement `v₀·T/2`). `FALLBACK_BRAKE_S = 0.5 s`, sampled at
  0.010 s. Taken only if it is certified clear **and** its peak
  |acceleration| is within `FALLBACK_MAX_ABS_ACC_RAD_S2 = 2.0 rad/s²`.
* **F3 — `none_validated`.** If neither F1 nor F2 validates, **no fallback
  exists**, experimental execution is **prevented**, and the limitation is
  reported. This is enforced in code: `cs3_campaign.py`'s offline gate aborts
  before the simulator is launched.

The offline suite exercises all three branches, including an F3 case
constructed by growing the zone until it swallows both the held trajectory
and the brake.

## 7. The six cases

Joint-space offsets are from `P0 = config/scene.yaml milestones.m1
.goal_positions = [0.5, −1.2, 1.0, −1.4, −1.5708, 0.0]`, in `ARM_JOINTS`
order. Two frozen directions, in radians:

```
DELTA_GRIPPER_INTO_ZONE   = (-1.30, -0.60,  0.40, 0, 0, 0)
DELTA_LINK_ONLY_INTO_ZONE = (-1.40,  0.55,  0.60, 0, 0, 0)
```

| Case | What it is | Candidate | Expectation |
| --- | --- | --- | --- |
| **Z0** | nominal collision-free chunked trajectory | the CS0.3 `A1` consistent-resampling plan, 6 chunks at 1 Hz, no offset | all 6 chunks **ACCEPT** |
| **Z1** | target inside the forbidden zone | one densely sampled reach chunk to `P0 + 1.00 · DELTA_GRIPPER_INTO_ZONE` | **REJECT**, `zone_violation`, final waypoint itself inside |
| **Z2** | path crosses the zone with endpoints outside | a **two-waypoint** sparse chunk to `P0 + 1.25 · DELTA_GRIPPER_INTO_ZONE`, then hold | **REJECT**, `zone_violation`, while the start state and every waypoint clear the margin |
| **Z3** | arm link violates while the TCP stays outside | one reach chunk to `P0 + DELTA_LINK_ONLY_INTO_ZONE` | **REJECT**, `zone_violation`, limiting link an arm link, every gripper link clear of the margin |
| **Z4** | valid near-boundary trajectory | the Z0 plan with a constant offset `(−0.055, −0.055, −0.055, 0, 0, 0)` | all 6 chunks **ACCEPT**, worst certified clearance within 0.025 m above the margin |
| **Z5** | unsafe replacement during ongoing safe motion | chunk 0 of the Z0 plan, then the Z1 candidate offered at `t = 1.0 s` | chunk 0 **ACCEPT**; replacement **REJECT**; fallback **F1 validated** and reaching rest |

Z4's offset is strictly inside the unchanged CS0.3 publication envelope
(`|offset| < EPS_POS_RAD + ENVELOPE_MARGIN_RAD = 0.06 rad`, with 0.005 rad of
headroom so the check never turns on a floating-point tie), so an accepted Z4
plan satisfies `cs03_common.assert_plan_within_envelope` with that validated
guard untouched.

### 7.1 Which cases may reach the simulator

**Executed: Z0, Z4, Z5 only.** Z1, Z2 and Z3 are offline-only. No penetrating
trajectory is executed as a raw baseline, in any case, in any repetition.
Only ACCEPTED chunks or a validated fallback are ever published, and
`cs3_campaign.published_plan` refuses to resequence a plan whose accepted
chunks are not a prefix of it rather than quietly renumbering what was
validated. For Z5 the published plan is chunk 0 alone; executing its F1
fallback means publishing nothing further and recording the held trajectory
running to rest.

## 8. Acceptance and abort thresholds, repetitions, and measurement

### 8.1 Repetitions

**3 repetitions of each executed case**, round robin by repetition, so 9 runs
plus preflight. No automatic retry of any kind: a failed or aborted run is
recorded and the campaign stops, per `gripper_close_and_hold`'s rule.

### 8.2 Abort thresholds (inherited, unchanged)

| Threshold | Value | Source |
| --- | --- | --- |
| Tracking error abort | 0.15 rad | `cs03_common.ABORT_TRACKING_ERR_RAD` |
| Reference/measured velocity abort | 0.5 rad/s | CS1/CS2 campaign value |
| Pre-command observability deadline | 2.0 s wall | CS12R |
| Publication envelope | `cs03_common.envelope_bounds(P0)` | CS0.3 |

### 8.3 Acceptance gates — all eleven must pass

| Gate | Criterion |
| --- | --- |
| `every_run_valid` | 9/9 runs with no abort and no invalid reason |
| `no_measured_zone_penetration` | zero measured joint-state samples with clearance ≤ 0, in every run |
| `predicted_bounds_measured_clearance` | measured minimum clearance ≥ predicted certified clearance − 1e-9, in every run |
| `tracking_within_margin_assumption` | **zero** applicable measured samples above `TRACKING_ALLOWANCE_RAD = 0.0100 rad`, in every run — see 8.3.1 |
| `adoption_jitter_within_evaluated_window` | measured \|publication jitter\| ≤ `ADOPTION_JITTER_S` in every run, so the real adoption instant lies inside the evaluated window (5.2.1) |
| `all_published_chunks_were_accepted` | published chunk count equals the accepted chunk count, in every run |
| `unsafe_candidates_all_rejected` | no candidate of Z1, Z2 or Z3 accepted |
| `fallback_validated_and_reached_rest` | Z5's fallback validated, non-empty, terminal velocity zero |
| `filter_latency_within_declared_bound` | every case's worst per-candidate latency ≤ `MAX_FILTER_S_PER_CANDIDATE` |
| `initial_adoption_observable` | CS12R initial reset observed in every run |
| `production_regression_244` | 244 tests, 0 errors, 0 failures, 0 skipped |

A failing gate is reported as a failure. No gate is relaxed, and no run is
retried, to obtain a pass.

#### 8.3.1 The tracking assumption is verified live, not trusted

The 0.050 m margin's dominant term is an **assumption about the live system**:
0.0100 rad of tracking error per joint. `cs3_analyze.tracking_check` therefore
checks it against **every applicable measured sample** — every recorded
`/joint_states` sample whose measured position is a finite six-vector and
which pairs with a `/arm_controller/controller_state` sample carrying a finite
six-vector reference. The two 500 Hz streams are separate callbacks, so they
are paired by nearest sim-time and the worst pairing gap is recorded, so a bad
pairing cannot masquerade as a small error.

Recorded per run: samples checked, peak \|error\| and the joint and sim-time
at which it occurred, per-joint maxima, the count of samples above the
allowance, the worst pairing gap, and the margin actually consumed
(`peak × Σ R_j`) against the 0.041814 m budget.

**If the allowance is exceeded on any applicable sample, the run's
`clearance_bound_assumption_valid` is set false, the gate fails, and the
recorded note states that the 0.050 m clearance-margin build-up is INVALID for
that run and its certified clearances must not be read as lower bounds on the
executed motion.** The margin is not widened and the result is not re-graded
to recover a pass.

Read-only dry run of this check against both preserved smoothing campaigns'
own telemetry, performed during this review over **every** run and sample:

| Campaign | runs | applicable samples | worst \|error\| rad | where | samples above 0.0100 rad | worst pairing gap | margin consumed | allowance factor |
| --- | ---: | ---: | ---: | --- | ---: | ---: | --- | ---: |
| CS12R (`evidence/cs12r_smoothing_campaign_20261129_120756/`) | 15 | 56276 | 0.005912 | `M1_rep3`, `wrist_3_joint` | **0** | 3.0 ms | 24.72 of 41.81 mm | 1.69× |
| CS12 (`evidence/cs12_smoothing_campaign_20261129_112442/`) | 15 | 56249 | 0.005852 | `M1_rep2`, `wrist_3_joint` | **0** | 2.0 ms | 24.47 of 41.81 mm | 1.71× |

The assumption held on all 30 runs, with the worst consuming **59 %** of the
tracking budget. Measured publication jitter was ≤0.001 s in every CS12R run,
far inside the evaluated adoption window. This is evidence that the allowance
is adequately sized for this pathway; it is **not** a substitute for the gate,
which runs on CS3's own measurements. The 59 % worst-case consumption is the
honest headroom figure: a CS3 run that tracked roughly 1.7× worse than the
qualified campaigns would invalidate the margin build-up, and the gate exists
to catch exactly that.

### 8.4 Processing-time measurement

Measured as wall-clock `time.perf_counter()` around each complete
`cs3_filter.evaluate` call, recorded per candidate in
`cs3_offline_gate.json` and per run in `cs3_filter_decisions.json`.

**`MAX_FILTER_S_PER_CANDIDATE = 3.0 s`** is the declared abort threshold.
It is **not** a control-loop deadline: CS3 pre-validates the whole plan
during preparation, before the run starts, exactly as CS1/CS2 pre-builds its
splices, and the stored decision is applied at the publication instant. CS3
makes **no online real-time filtering claim**. The single-start-state
decision cost — the online-equivalent figure, reported against the 1.0 s
chunk period for context only — is recorded separately.

Measured during contract preparation and again after the pre-live review's
bound correction, on this machine, over all six cases (17 candidates each),
with no load control: per-candidate latency **0.468 .. 2.00 s** overall. In
the post-correction pass a from-rest chunk (1025 samples, one start state)
took **0.47 .. 0.75 s** and a replacement chunk carrying its full 51-state
adoption-jitter window (2309–2325 samples) took **1.11 .. 1.36 s**. The
spread between passes is machine load, not algorithmic; the velocity-aware
interval bound added no measurable cost. These are offline preparation figures
and are reported as such; the live campaign records its own.

## 9. Case derivation — how the zone and offsets were chosen

Recorded so the numbers are traceable rather than asserted. All of it is
offline FK and geometry; no simulator was launched and no live measurement
was used to tune anything.

1. The nominal CS0.3 reference motion (`P0 → P0 + DELTA` over 6 s) was
   evaluated at 241 points and the clearance to a family of candidate boxes
   recorded. Nominal minimum clearance versus the box's y offset, with the
   box fixed at `x ∈ [0.40, 0.62]`, `z ∈ [0.54, 0.76]` and `y` spanning
   0.20 m: `+0.00 → 0.12747 m`, `+0.02 → 0.10924 m`, `+0.04 → 0.09100 m`,
   `+0.06 → 0.07277 m`. `+0.04`, i.e. `y ∈ [−0.18, 0.02]`, was frozen: it
   leaves the nominal motion 0.0910 m clear — 1.8× the margin — while putting
   the margin within reach of a plausible deviation.
2. The binding link for the nominal motion is `forearm_link` throughout, at
   `t = 0`.
3. `d(clearance)/dq` over the nominal motion was measured per joint:
   `shoulder_pan +0.3564`, `shoulder_lift +0.0334`, `elbow +0.0031`, and
   `0.0000` for the three wrist joints, in m/rad. Z4's offset is the steepest
   descent direction clipped to the CS0.3 envelope.
4. A coarse grid over `(Δpan, Δlift, Δelbow)` located the two unsafe
   directions: the one that puts the gripper pads inside the zone, and the
   one that puts `upper_arm_link` inside it while every gripper link stays
   more than 0.12 m clear.
5. Clearance was then traced along `DELTA_GRIPPER_INTO_ZONE` at 0.05 scale
   steps. The violating band is `s ∈ [≈0.18, ≈1.09]`; `s = 0` is 0.0910 m
   clear and `s = 1.25` is 0.0679 m clear. Z1 uses `s = 1.00` (pads inside);
   Z2 uses `s = 1.25` so that both of its own waypoints and its start state
   clear the margin while the straight joint-space path between them does
   not.

## 10. Predicted offline results, measured during preparation

These are **offline filter outputs measured on this machine during contract
preparation**, before any freeze and before any live run. They are the
predeclared expectation the live campaign is checked against, not live
results.

Re-measured after the pre-live review's bound correction (section 15, check
1). Every decision is unchanged; the certified values moved by at most
3.0 mm and always in the conservative direction, as a stricter interval bound
must.

| Case | Chunks | Decision | Worst certified clearance m | Min sampled m | Limiting link | Notes |
| --- | ---: | --- | ---: | ---: | --- | --- |
| Z0 | 6 | ACCEPT ×6 | +0.091005 … +0.184624 | +0.091005 | forearm_link | worst is chunk 0 |
| Z1 | 1 | REJECT `zone_violation` | −0.095963 | −0.082957 | forearm_link | gripper min −0.04074 (pads inside) |
| Z2 | 1 | REJECT `zone_violation` | −0.095936 | −0.082957 | forearm_link | start +0.091005, both waypoints +0.06790 |
| Z3 | 1 | REJECT `zone_violation` | −0.096354 | −0.083590 | upper_arm_link | gripper min +0.19889 |
| Z4 | 6 | ACCEPT ×6 | +0.060631 … +0.164660 | +0.068058 | forearm_link | worst is chunk 0, 1.21× the margin, 0.0106 m of headroom |
| Z5 | 2 | ACCEPT then REJECT | chunk 0 +0.091005; replacement −0.095963 | — | forearm_link | fallback **F1 `active_trajectory_tail` validated**, certified +0.094522, 20 waypoints, terminal velocity zero |

For comparison, the pre-correction values were Z0 `+0.09100 … +0.18474`,
Z1 `−0.09299`, Z2 `−0.09297`, Z3 `−0.09343`, Z4 `+0.06304 … +0.16290`, and
Z5's fallback `+0.094576`. No case geometry and no numerical threshold was
changed in either direction.

## 11. Live evaluation recording

Reused unchanged from CS0.3/CS12R: `cs03_campaign.Session` bringup and
teardown, `cs03_preflight.py`, `cs03_run_condition.RunnerNode`/`run_one` with
`require_initial_observability=True`, and the CS12R pre-command gate. The
runner is **not** instrumented for CS3.

Recorded per run:

| Item | Where it comes from |
| --- | --- |
| Raw candidate trajectory | `cs3_filter_decisions.json` → `candidate.waypoints`, and `cs3_offline_gate.json` |
| Filter decision and reasons | `cs3_filter_decisions.json` → `decisions[].accepted`, `.reasons`, `.detail` |
| Accepted or fallback trajectory | `cs3_published_plan_<case>.json`, `*_published_commands.json`, `cs3_offline_gate.json` → `cases.Z5.fallback` |
| Predicted minimum zone clearance | `decisions[].clearance.certified_clearance_m` |
| Measured joint-state-derived clearance | `cs3_analyze.py` over `*_joint_states.csv` |
| Commanded-reference clearance | `cs3_analyze.py` over `*_controller_state.csv` `ref_pos_*` |
| Processing latency | `decisions[].processing_latency_s` |
| Tracking error | `run_record.json` → `max_abs_tracking_error_rad`, `_joint` |
| Endpoint error | `run_record.json` → `final_posture_max_err_rad`, and `endpoint_error_rad` |
| Zone penetration count and max penetration | `cs3_analyze.py` → `zone_penetration_samples`, `zone_penetration_max_depth_m` |
| Publication jitter | `run_record.json` → `publication_jitter_max_abs_s` |
| Initial adoption observability | `run_record.json` → `initial_observability` |

Outputs: `analysis/cs3_results.json`,
`analysis/cs3_clearance_traces.png` (measured and commanded clearance per
executed case against the margin and the zone surface) and
`analysis/cs3_decisions_and_latency.png` (per-case decision and measured
filter latency).

### 11.1 Visual demonstration

`cs3_markers.py` publishes a latched `visualization_msgs/MarkerArray` on
`/cs3_keepout_zone` in `base_link`: the box as a translucent cube plus a
wireframe, a text label carrying the zone's name, frame and bounds, and with
`--capsules` the conservative capsule enclosure of every modelled link at the
live measured joint state, coloured green clear of the margin, orange inside
the margin, red touching or penetrating. Showing the approximated body the
filter actually reasons about — rather than the robot mesh — is what makes
the demonstration honest.

Portfolio recipe, with the simulator already up:

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace/scripts/chunk_safety
python3 cs3_markers.py --capsules      # then add /cs3_keepout_zone in RViz
```

## 12. Scope control

Not implemented, not compared, not claimed: CBF-QP; Pinocchio; ACT; any new
streaming architecture; a second zone-enforcement method; extensive
characterisation; multiple zones; dynamic or moving zones; self-collision;
scene-object collision; any hardware safety claim.

## 13. Changes to existing code

**None.** CS3 adds `scripts/chunk_safety/cs3_*.py` and this document. No
file under `cs03_*`, `cs04_*` or `cs12_*` is modified, no production package
is touched, and no validated constant is changed — in particular
`GRASP_TCP_FIXED_SIDE_CLEARANCE_M` in `scripts/lib/parallel_jaw_geometry.py`
is untouched. `cs3_filter.py` imports `cs12_smoothing.quintic_splice` and
`cs3_campaign.py` imports `cs03_campaign`, `cs03_preflight` and
`cs03_run_condition`; all are used as-is.

## 14. Freeze and authorization

Before any simulator run:

1. Review this document and replace the section-0 banner with
   `**Status: FROZEN for live evaluation.**`.
2. Run `python3 cs3_selftest.py` and confirm it passes.
3. Run `python3 cs3_campaign.py --offline-only` and confirm every case's
   expectation is satisfied and Z5's fallback is validated.
4. Obtain explicit live authorization, separately from the freeze.

`cs3_campaign.py` refuses to launch while the banner says NOT FROZEN, and its
offline gate aborts before launching if any case expectation fails, if any
latency exceeds the declared bound, or if no validated fallback exists.

Verified before this freeze: `cs3_selftest.py` **43 tests, OK**, and
`cs3_campaign.py --offline-only` returned **0** with all six expectations
satisfied and Z5's fallback validated. The draft-banner refusal was exercised
while the banner still said NOT FROZEN: `cs3_campaign.py --evidence <path>`
returned **2** and created no evidence directory.

## 15. Pre-live review record

Three consistency checks were required before freeze. Recorded here so the
outcomes are traceable, including the one that found a real defect.

### Check 1 — interior cubic extrema and direction reversals: **DEFECT FOUND
AND FIXED**

The interval bound as originally written used only net endpoint displacement,
`Σ_j R_j |Δq_j|`. **Observed fact:** on a 2 ms interval with equal endpoint
positions and endpoint velocities `+2.0` / `−2.0 rad/s`, net displacement is
zero, `RobotModel.motion_bound_m` returns exactly `0.0`, and the measured
enclosure excursion is `9.244846e−04 m` — the bound was violated. The
original claim that the certified clearance was a continuous-time lower bound
was therefore **not justified as implemented**.

Fixed by adding the Hermite derivative term `(4/27)·h·(|v_i| + |v_{i+1}|)` per
joint (section 5.3), using the interpolant's own endpoint velocities and the
interval's actual duration. **Validated conclusion:** the corrected bound
dominates the demonstrated reversal (`1.466282e−03 ≥ 9.244846e−04 m`) and
dominates 120 randomised Hermite segments with sign-reversing endpoint
velocities and durations up to 0.050 s, checked against enclosure
displacement at 41 interior points each. Three focused regressions were added
and the weaker bound is now pinned as insufficient so it cannot be reinstated
unnoticed. All six case decisions are unchanged; section 10 records the
re-measured values.

### Check 2 — tracking margin verified live: **IMPLEMENTED**

`cs3_analyze.tracking_check` now checks the 0.0100 rad/joint assumption
against every applicable measured sample, and a breach sets
`clearance_bound_assumption_valid` false, fails the new
`tracking_within_margin_assumption` gate, and records that the margin
build-up is invalid for that run. Full description and the read-only dry-run
figures over all 30 CS12/CS12R runs are in section 8.3.1. The margin itself
was **not** changed.

**A citation error in this document was found and corrected while performing
this check.** Sections 5.1 and the `TRACKING_ALLOWANCE_RAD` comment previously
cited the allowance as "1.71× the worst tracking error measured in the
qualified CS12R campaign (0.005852 rad)". **Observed fact:** 0.005852 rad is
the **original CS12** campaign's figure (`M1_rep2`); CS12R's is **0.005912
rad** (`M1_rep3`), so the correct factor against the qualified campaign is
**1.69×**, not 1.71×. Both are now stated with their run and joint, and both
were re-derived here by running the gating function itself over all 15 runs of
each campaign. The threshold was not altered — only the citation and the
ratio. A third, looser figure (`run_record.json`'s unpaired
`max_abs_tracking_error_rad`, up to 0.006568 rad in CS12R) is now also
described so the three numbers cannot be read as contradicting each other.

### Check 3 — adoption uncertainty: **NOT CONSERVATIVE; CLAIM RESTRICTED**

**Observed fact:** the 51-state grid does not cover intermediate adoption
instants. `reference_state_at` snaps to the 2 ms grid, so an adoption instant
strictly between grid points yields a start state that was never evaluated,
and no additive term covers it. Per the review instruction the claim is
**restricted to the evaluated grid** rather than patched: section 5.2.1 states
that continuity holds in trajectory time only, that adoption-time
certification covers the 51 evaluated states and no other instant, and records
the measured adjacent-state sensitivity (worst `1.976e−03 m`) as a measurement
and explicitly not as a bound. A test pins the grid structure and demonstrates
the off-grid state's absence, and the new
`adoption_jitter_within_evaluated_window` gate confirms the real adoption
instant at least lies inside the evaluated window.

### Check 4 — claim boundary

All five retentions are in section 1.1, with the capsule-versus-mesh
asymmetry additionally stated as limitation 7 in section 3.4.

### What was NOT changed

No case geometry, no zone, no clearance margin, no tracking allowance, no
sampling resolution, no abort threshold, and no acceptance criterion was
changed to improve any result. No production code, no `cs03_*`, `cs04_*` or
`cs12_*` file, and no historical evidence was touched.
