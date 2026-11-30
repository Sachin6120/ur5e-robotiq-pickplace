# Portfolio demonstration storyboard

**Status:** evidence-only presentation plan, not a completed video. The two
failed CS5 I2 demonstration preparations are preserved in the
[publication closeout](CS5_PUBLICATION_CLOSEOUT.md); no further I2 recording
attempts are planned. Target: a concise
two- to three-minute portfolio video with a persistent “Gazebo simulation”
label and a source caption for every chart. Prefer original captured footage
and existing evidence over reconstructed motion.

| Time | Visual and narration | Source / accuracy cue |
| --- | --- | --- |
| 0:00–0:12 | Title, robot, two research tracks. State the original perception/MoveIt system and the separate synthetic chunk study. | Architecture diagram and [robot-model still](assets/ur5e_robot_model.png) in the root README; no learned-policy imagery. |
| 0:12–0:42 | Original D3 pick and place: RGB-D target detection, perceived pose, approach, grasp, lift, transport, placement. Brief overlay: +30 mm X, −30 mm Y, +45° yaw. | Existing `docs/assets/d3_demo.gif` or the linked Stage-2 release video. Label it “Stage-2D D3, separate manipulation qualification.” |
| 0:42–1:12 | Raw versus quintic-smoothed replacement. Show the same-repetition I0 and I1 sampled controller-reference acceleration windows side by side, then the three paired reduction bars. | `plots/cs4r_measured_acceleration_windows.png` and `plots/cs4r_paired_reductions.png`. Caption: 93.563–94.289% reference-acceleration reduction; mean 93.949%, three CS4R pairs. Avoid a physical-acceleration claim. |
| 1:12–1:38 | Virtual safety zone and 13 modeled links. Show the existing [capsule](assets/ur5e_geometric_mode1.png) and [zone](assets/ur5e_safety_zone.png) RViz stills, then the clearance trace and 50 mm gate. | `plots/cs4r_accepted_trajectory_clearance.png`. Label the stills illustrative; caption the chart as sampled-state/model clearance, minimum 91.005 mm in CS4R. |
| 1:38–2:05 | Unsafe I2 smoothed replacement gets a `zone_violation` decision. Use the qualified chart to distinguish negative **offline predicted** proposal clearance from the CS4R live measured F1 rest. | `plots/cs4r_unsafe_replacement_and_f1.png`; CS4R report's I2 records. No new I2 footage and no animation of the rejected path as executed. |
| 2:05–2:25 | Optimization panel: original versus optimized offline geometry timings, exact-equivalence count, and distinct live preparation maximum. | `plots/cs4r_optimization_performance.png` and `CS4R3_OPTIMIZATION_RESULTS.md`. Caption: offline median reduction 38–50%; 34 candidate and four fallback exact comparisons; live maximum 1.285377 s. |
| 2:25–2:45 | Summary: 33 valid runs across CS12R/CS3R/CS4R; earlier failed campaigns remain in the record; simulation and sampled-data limits. | Cite all three recovery reports on screen. End on a clean robot still, not a “certified safe” badge. |

## Recording and edit instructions

1. Use the existing D3 GIF or Stage-2 release video for the original
   manipulation segment. Its source and camera angle differ from the chunk
   campaigns; keep the segment label visible.
2. For an evidence-only first cut, screen-record or import the five tracked
   CS4R plots at native resolution. Pan or highlight measured peaks and gate
   lines without changing their values or cropping away axes/legends. The
   numerical overlays must match the CS4R report.
3. Use the three supplied RViz stills and the existing CS4R clearance plot
   for the model and zone segment. Identify the stills as illustrative,
   not as captured CS4R motion or measured clearance.
4. Do not film a newly staged unsafe candidate or drive the robot merely for
   a rejection shot. Use the recorded CS4R decision, publication and loopback
   evidence. An explanatory animation, if made later, must be labelled
   “schematic” and must never depict the rejected path as executed.
5. Keep a shot log with source file, campaign ID, condition, repetition and
   exact crop/time range. Retain the original failed-campaign reports in
   accompanying video notes. Export a captioned version and review every
   caption against the results reports before publication.

**Footage gap:** the repository tracks the D3 GIF, three RViz stills and
curated CS4R charts, but no CS4R or CS5 I2 Gazebo motion video. The modified
CS5 I2 wrapper was not runtime verified. Present the qualified charts and
original D3 footage; do not describe the stills or failed preparations as a
live I2 demonstration.
