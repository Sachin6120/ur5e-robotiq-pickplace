# Safe Physical AI Manipulation — UR5e Research Testbed

A simulation research testbed for perception-guided manipulation and bounded
action-chunk execution using a UR5e with a simulated parallel-jaw gripper.
The original system detects a target with RGB-D sensing, plans its grasp and
placement with MoveIt 2, and manages the target's PlanningScene collision
lifecycle. A separate experimental pipeline generates **synthetic** joint
action chunks, smooths their replacement seams, screens virtual-zone clearance
and dynamic feasibility, and executes accepted commands in Gazebo.
The reported Scene-A, D1–D3, CS12R, CS3R and CS4R campaigns select
`gripper_model:=parallel_jaw`. The repository also retains a modified
Robotiq 2F-85 linkage model from earlier work.

**Scope:** ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2 and `ros2_control` on native
Ubuntu. Results are limited to specified simulation scenarios and sampled
telemetry. No learned VLA or ACT policy, physical robot experiment, online
real-time safety filter, or safety certification is claimed.

## Two research tracks

| Track | Question | Demonstrated result |
| --- | --- | --- |
| Perception-guided pick and place | Can a perceived target be grasped, transported and placed across planar pose changes with a deliberate collision-scene lifecycle? | Scene-A baseline and D1–D3 planar XY + yaw cases passed; [curated metrics](docs/evidence/validation_summary.csv). |
| Experimental action-chunk execution | Can synthetic replacements be smoothed and screened for a virtual keep-out zone before execution? | CS12R **15/15**, CS3R **9/9**, CS4R **9/9** valid live Gazebo runs; see [qualification status](docs/chunk_safety/PROJECT_STATUS.md). |

The tracks share the robot simulation and measurement infrastructure. The
qualified chunk campaigns use a synthetic motion source; they do not
demonstrate a perception-to-policy or learned-policy end-to-end system.

## Architecture

```mermaid
flowchart LR
  subgraph Original[Original perception-guided manipulation]
    RGBD[RGB-D camera] --> Pose[Segmentation and world-frame XYZ + yaw]
    Pose --> Grasp[Grasp selection]
    Grasp --> MoveIt[MoveIt 2 planning]
    MoveIt --> Scene[PlanningScene target lifecycle]
  end
  subgraph Experimental[Experimental synthetic action-chunk pipeline]
    Source[Synthetic joint action chunks] --> Raw[Raw replacement candidate]
    Raw --> Smooth[Quintic seam smoothing]
    Smooth --> Geometry[Optimized full-link capsule/zone validation]
    Geometry --> Dynamics[Dynamic feasibility check]
    Dynamics --> Decision{Accept candidate?}
    Decision -->|yes| Publish[Publish validated chunk]
    Decision -->|no| Fallback[Withhold replacement; validate and continue active tail]
    Fallback --> Publish
  end
  Scene --> Gazebo[Gazebo + ros2_control execution]
  Publish --> Gazebo
  Gazebo --> Telemetry[Controller reference, joint states, loopback and analysis]
```

The zone checker models [13 robot links](scripts/chunk_safety/cs3_geometry.py)
with conservative capsules, including gripper links that use a visual-geometry
fallback in this robot model. It checks a declared virtual box at sampled
configurations and with between-sample bounds. The dynamic gate checks the
modeled controller reference, including adoption seams. Neither check
establishes continuous physical safety. See the [CS3R](docs/chunk_safety/CS3R_RESULTS.md)
and [CS4R](docs/chunk_safety/CS4R_RESULTS.md) reports for exact gates.

### Model and safety-zone views

These supplied RViz stills illustrate the model used to explain the chunk
study. They are not motion footage or qualification measurements. The
[RViz configuration](docs/chunk_safety/safety_visualization.rviz) uses
`base_link` and the `/cs3_keepout_zone` MarkerArray; it was inspected
statically for this publication.

![UR5e robot model in RViz, without safety markers](docs/chunk_safety/assets/ur5e_robot_model.png)

![Green conservative capsule enclosures around the UR5e model in RViz](docs/chunk_safety/assets/ur5e_geometric_mode1.png)

![Red virtual keep-out box and green capsule enclosures in RViz](docs/chunk_safety/assets/ur5e_safety_zone.png)

## Qualified results

Three successful campaigns comprise **33 valid live runs** (15 + 9 + 9).
Each result applies to its declared matrix. “Acceleration” here means sampled
**six-joint controller-reference** acceleration at replacement windows, not
measured physical joint acceleration.

| Experiment | Valid runs | Principal result | Report |
| --- | ---: | --- | --- |
| CS12R, independent smoothing | 15/15 | Six paired worst-seam reductions **75.30–93.46%** | [CS12R](docs/chunk_safety/CS12R_RESULTS.md) |
| CS3R, virtual zones and fallback | 9/9 | Minimum sampled-state/model clearance **68.058 mm**; zero detected penetration samples | [CS3R](docs/chunk_safety/CS3R_RESULTS.md) |
| CS4R, integrated pipeline | 9/9 | Three paired reductions **93.563–94.289%**, mean **93.949%**; minimum sampled-state/model clearance **91.005 mm**; zero detected penetration samples | [CS4R](docs/chunk_safety/CS4R_RESULTS.md) |

CS3R Z5 and CS4R I2 each withheld an unsafe replacement in three live
repetitions. In all **six** runs, the accepted active trajectory continued to
measured rest; rejected candidates were absent from published commands and
loopback. A rejected candidate's negative *predicted* clearance is not an
executed clearance measurement. Both campaigns used a 50 mm clearance gate
([CS3R](docs/chunk_safety/CS3R_RESULTS.md), [CS4R](docs/chunk_safety/CS4R_RESULTS.md)).

A separate [offline paired benchmark](docs/chunk_safety/CS4R3_OPTIMIZATION_RESULTS.md)
reduced median geometric-filter wall time by **38–50%** (I1: 1.560 to 0.964 s,
25 samples per variant; unsafe I2: 1.534 to 0.768 s, five samples per
variant). Exact equivalence checks matched **34/34 candidate** decisions and
complete non-timing clearance records, plus **4/4 fallback** selections.
The final CS4R campaign's longest of 13 candidate preparation times was
**1.285377 s** (1.285376493 s before rounding): within the 3.0 s acceptance
gate, above the approximately 1.0 s engineering target. The final
production regression passed **244/244**, with zero errors, failures or skips
([CS4R report](docs/chunk_safety/CS4R_RESULTS.md)). Offline benchmark and
live campaign preparation timings are separate measurements.

A later CS5 `--case I2` demonstration attempt failed during unrelated I0
preparation; one offline check of an I2-only wrapper then failed on I2's own
3.0 s preparation-time gate. Both failures are preserved locally and no CS5
I2 motion footage was produced. The modified wrapper has not been runtime
verified. See the [CS5 publication closeout](docs/chunk_safety/CS5_PUBLICATION_CLOSEOUT.md)
for exact timings and the evidence-only presentation decision.

### Selected evidence figures

These five figures are tracked, curated renderings. The acceleration and
clearance panels derive from CS4R local raw telemetry; the optimization panel
also uses a separately tracked offline benchmark.

![Raw and smoothed sampled controller-reference acceleration across four replacement windows in each paired run](docs/chunk_safety/plots/cs4r_measured_acceleration_windows.png)

![Three paired integrated reference-acceleration reductions](docs/chunk_safety/plots/cs4r_paired_reductions.png)

![Sampled model-based clearance of accepted executed trajectories, excluding rejected I2](docs/chunk_safety/plots/cs4r_accepted_trajectory_clearance.png)

![Offline rejection of an unsafe replacement and live measured rest of the validated active tail](docs/chunk_safety/plots/cs4r_unsafe_replacement_and_f1.png)

![Offline paired geometric-filter timing and separate live preparation timing](docs/chunk_safety/plots/cs4r_optimization_performance.png)

## Original manipulation system

RGB-D perception estimates target world-frame position and axial yaw. MoveIt 2
selects collision-aware approach, lift, transport and placement motions. The
target is attached to the gripper after closure and detached on release. The
PlanningScene manager limits pad–target contact exceptions to closure and
table–target support to pickup and terminal placement. A cloned scene without
the support exception checks the payload lift. Gazebo ground truth evaluates
results; it is not used to choose a grasp or plan.

| Case | Spawn offset (X, Y) | Yaw | Perception error | Placement error | Outcome |
| --- | ---: | ---: | ---: | ---: | --- |
| Scene-A | 0, 0 mm | 0° | 1.613 mm | 1.613 mm | SUCCESS |
| D1 | +30, +30 mm | +30° | 1.3900 mm | 2.0300 mm | PASS |
| D2 | −30, −30 mm | −30° | 1.2849 mm | 2.2234 mm | PASS |
| D3 | +30, −30 mm | +45° | 1.6104 mm | 1.9793 mm | PASS |

These are [Stage-2D qualification values](docs/evidence/validation_summary.csv).
D3's 1.9793 mm placement value belongs to qualification; a later
recording-only demo measured 2.1433 mm. The historical 1.5 mm fixed-side
clearance caused D3 pad contact. The validated 2.0 mm correction and its
placement trade-off are in the [clearance analysis](docs/evidence/d3_clearance_analysis.md).

### Visual D3 demonstration

![UR5e Stage-2D D3 perception-guided pick-and-place demo](docs/assets/d3_demo.gif)

[Full D3 video and Stage-2 release](https://github.com/Sachin6120/ur5e-robotiq-pickplace/releases/tag/stage2-pose-generalization-pass).
The [recording storyboard](docs/chunk_safety/PORTFOLIO_VIDEO_STORYBOARD.md)
uses qualified CS4R plots for the chunk story; it is not a claim that a CS4R
or CS5 I2 motion video exists.

## Build, inspect and reproduce

The repository is `~/ur5e_ws/src/ur5e-robotiq-pickplace`, inside a colcon
workspace. On native Ubuntu with ROS 2 Jazzy and project dependencies already
installed, build from the **workspace root**:

```bash
cd ~/ur5e_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source ~/ur5e_ws/install/setup.bash
```

The original D3 visual demonstration uses:

```bash
ros2 launch ur5e_pick_place d3_demo.launch.py
```

That command launches Gazebo, MoveIt, RViz, the RGB-D pipeline and the D3
case runner. It requires a clean simulator process state and the validated
symlink-install layout; copied-install portability has not been established.
For the production regression:

```bash
cd ~/ur5e_ws
source /opt/ros/jazzy/setup.bash
source ~/ur5e_ws/install/setup.bash
colcon test --packages-select ur5e_pick_place
colcon test-result --verbose
```

No fresh CS qualification run is prescribed here. The compact
[CS12R, CS3R and CS4R evidence package](docs/chunk_safety/evidence/README.md)
contains sanitized campaign manifests, analyzer results or a compact analyzer
summary, quantitative CSVs, gate records, preflight records and regression
summaries. Its [artifact manifest](docs/chunk_safety/evidence/MANIFEST.json)
records source paths, frozen commits, hashes and reproduction requirements.
The [reproduction guide](docs/chunk_safety/PORTFOLIO_REPRODUCIBILITY.md)
distinguishes checks possible from a public clone from analysis that still
requires the locally retained raw telemetry. The two CS12R paired figures
can be regenerated from the public package; detailed live traces cannot.

## Limitations and research direction

- Manipulation evidence covers one target and planar XY + yaw changes, not
  arbitrary SO(3) pose or multi-object scenes.
- Chunk inputs are synthetic. Learned-policy integration and uncertainty
  handling are future research.
- Chunk screening occurs during plan preparation. The qualified tests do not
  show real-time online filtering or establish a hard control-loop deadline.
- Zero *detected* penetration is limited to sampled Gazebo joint states,
  conservative capsules, the declared virtual zone and tested runs. It is
  not continuous-time safety, hardware validation or safety certification.
- Controller-reference acceleration reduction is a command-stream result.
  Finite-difference measured acceleration was noisy and was not the
  qualification score ([CS12R discussion](docs/chunk_safety/CS12R_RESULTS.md)).
- Earlier [CS12 FAIL / LIVE](docs/chunk_safety/CS12_RESULTS.md),
  [CS3 FAIL / LIVE](docs/chunk_safety/CS3_RESULTS.md), and
  [CS4 FAIL / INCOMPLETE](docs/chunk_safety/CS4_RESULTS.md) remain in the
  record. Recovery campaigns did not reclassify those attempts.
- Two later CS5 demonstration preparations exceeded the unchanged 3.0 s
  gate. Neither produced I2 footage; the qualified CS4R result remains a
  separate result ([closeout](docs/chunk_safety/CS5_PUBLICATION_CLOSEOUT.md)).
- Future work includes broader scenes and trajectories, independent physical
  sensing, hardware experiments and latency characterization under load.

## Repository guide and attribution

Core ROS nodes and launch files are in `ur5e_pick_place/`; robot/controller
descriptions in `ur5e_robotiq_description/`; MoveIt configuration in
`ur5e_robotiq_moveit_config/`. Experimental scripts are in
`scripts/chunk_safety/`; frozen contracts, reports and curated figures are
in the [chunk-safety documentation](docs/chunk_safety/README.md). The
[documentation index](docs/README.md) covers earlier milestones.

This is a multi-license repository. Original root-level material defaults to
[MIT](LICENSE); ROS packages follow their `package.xml` licenses. Modified
vendored Robotiq files and generated MoveIt configuration retain applicable
upstream terms. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
