# Portfolio demonstration storyboard

**Status:** recording plan, not a completed video. No simulator run or
qualification retry was performed for this document. Target: a concise
two- to three-minute portfolio video with a persistent “Gazebo simulation”
label and a source caption for every chart. Prefer original captured footage
and existing evidence over reconstructed motion.

| Time | Visual and narration | Source / accuracy cue |
| --- | --- | --- |
| 0:00–0:12 | Title, robot, two research tracks. State the original perception/MoveIt system and the separate synthetic chunk study. | Architecture diagram in the root README; no learned-policy imagery. |
| 0:12–0:42 | Original D3 pick and place: RGB-D target detection, perceived pose, approach, grasp, lift, transport, placement. Brief overlay: +30 mm X, −30 mm Y, +45° yaw. | Existing `docs/assets/d3_demo.gif` or the linked Stage-2 release video. Label it “Stage-2D D3, separate manipulation qualification.” |
| 0:42–1:12 | Raw versus quintic-smoothed replacement. Show the same-repetition I0 and I1 sampled controller-reference acceleration windows side by side, then the three paired reduction bars. | `plots/cs4r_measured_acceleration_windows.png` and `plots/cs4r_paired_reductions.png`. Caption: 93.563–94.289% reference-acceleration reduction; mean 93.949%, three CS4R pairs. Avoid a physical-acceleration claim. |
| 1:12–1:38 | Virtual safety zone and 13 modeled links. Show the clearance trace, the 50 mm gate, and the accepted certified minimum. If later recording a live RViz view, show the translucent zone and capsule enclosures with their model colors. | `plots/cs4r_accepted_trajectory_clearance.png`; optional future RViz `/cs3_keepout_zone` markers from `scripts/chunk_safety/cs3_markers.py --capsules`. Caption: sampled-state/model clearance, minimum 91.005 mm in CS4R. |
| 1:38–2:05 | Unsafe I2 smoothed replacement gets a `zone_violation` decision. Show the negative proposal clearance as **offline prediction**, then one published active chunk, rejected replacement absent from loopback, and measured F1 rest. | `plots/cs4r_unsafe_replacement_and_f1.png`; CS4R report's I2 records. Do not animate the rejected path as if it executed. |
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
3. To obtain *new* zone footage later, use a separately authorized, clean
   simulator session. Source `~/ur5e_ws/install/setup.bash`, show RViz's
   `/cs3_keepout_zone` MarkerArray, and run the existing read-only marker
   publisher with `--capsules`. Verify its box and capsule colors are
   visible and identify them as conservative model geometry. Follow the
   repository's clean-slate, responsiveness and `kill_sim` procedures.
   This plan does **not** authorize a CS4R campaign rerun.
4. Do not film a newly staged unsafe candidate or drive the robot merely for
   a rejection shot. Use the recorded CS4R decision, publication and loopback
   evidence. An explanatory animation, if made later, must be labelled
   “schematic” and must never depict the rejected path as executed.
5. Keep a shot log with source file, campaign ID, condition, repetition and
   exact crop/time range. Retain the original failed-campaign reports in
   accompanying video notes. Export a captioned version and review every
   caption against the results reports before publication.

**Footage gap:** the repository tracks the D3 GIF and curated CS4R charts,
but no CS4R Gazebo video. A presentation assembled now can show the measured
charts and original D3 footage; a continuous live split-screen chunk-motion
comparison would require separately authorized recording and is not implied
by the current evidence.
