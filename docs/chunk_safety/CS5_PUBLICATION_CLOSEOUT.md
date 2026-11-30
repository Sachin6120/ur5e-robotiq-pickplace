# CS5 final publication closeout — 2026-11-30

**Status: evidence-only publication prepared. No further I2 demonstration attempts.**
The qualified CS12R, CS3R and CS4R verdicts remain unchanged. The proposed
CS5 demonstration wrapper has no verified runtime result and is excluded from
the recommended publication set. No simulator, qualification retry, or
optimization was run for this closeout.

## Preserved failed demonstration preparation

Both complete diagnostics remain in the ignored local raw evidence archive;
neither is a successful demonstration or a qualification result. The files
were not edited after capture.

| Record | Observed failure | SHA-256 |
| --- | --- | --- |
| `evidence/cs5_demo_I2_20261130T153350Z/preparation_failure.json` | The original `--case I2` wrapper called all-case preparation. I0 M1 index 1 took **4.178593762 s wall / 4.164045452 s process CPU**, and I0 A1 index 4 took **3.027920613 s wall / 2.983820575 s CPU**. Both exceeded the 3.0 s preparation gate, so no simulator launched. | `6efc9f7062435fd39d163ff53ded8f4909b926aaece7381ff224e039189b86d4` |
| `evidence/cs5_demo_I2_offline_20261130T153921Z/preparation_failure.json` | One offline check of the modified wrapper evaluated I2, `I2_unsafe_smoothed`, and `I2_F1` only. `I2_unsafe_smoothed` took **3.940096850 s wall / 3.930976794 s process CPU** and failed the same 3.0 s gate. No simulator launched. | `c95a50395475455a8b0f9fa482e21ba9e7acdaab01a9dc4e1dcb9123060fad5c` |

These are observed durations, not a diagnosed cause or a worst-case bound.
Host state was recorded in each diagnostic; no controlled test establishes
whether load, clock frequency, temperature, or another factor caused the
excursions. The 3.0 s threshold and qualified algorithms were not changed.
Do not retry the I2 demonstration to obtain footage or replace either failed
measurement with a passing one. The previously qualified CS4R campaign's
1.285376493 s maximum belongs to its own 13-candidate live preparation and
does not invalidate these later failures.

## Presentation assets and provenance

Use the existing qualified CS4R
[unsafe-replacement and F1 plot](plots/cs4r_unsafe_replacement_and_f1.png),
[accepted-clearance plot](plots/cs4r_accepted_trajectory_clearance.png), and
[reference-acceleration plots](plots/cs4r_measured_acceleration_windows.png)
for the chunk story. The first plot distinguishes the **offline rejected**
proposal from the **live measured** F1 rest in the qualified CS4R runs. It
does not show a new CS5 I2 run. The [storyboard](PORTFOLIO_VIDEO_STORYBOARD.md)
uses these retained figures in place of new I2 footage.

The three [RViz stills](assets/) were supplied from local Downloads and copied
byte-for-byte into the documentation. They show the robot model, green
capsule enclosure, and red CS3 keep-out box at `base_link`, respectively.
They are illustrative model views, not evidence of an executed trajectory or
clearance measurement. Their PNGs contain only `gnome-screenshot` software
and creation-time metadata, with no EXIF entries. The
[RViz configuration](safety_visualization.rviz) names the qualified
`/cs3_keepout_zone` MarkerArray and `base_link` fixed frame; its static YAML
configuration was inspected, but it was not opened in a new simulator session.

| Supplied still | Copied SHA-256 |
| --- | --- |
| [Robot model](assets/ur5e_robot_model.png) | `6d927abb167d38ef8b60734df9e2322977164b140c6f46ab6a810481d6ee85a4` |
| [Geometric enclosure](assets/ur5e_geometric_mode1.png) | `9a3694b3b39ddf96023d991c780d1cbd639c193e6b32ca22767436af463cfa8b` |
| [Safety zone](assets/ur5e_safety_zone.png) | `673d0432a442ccfc68f97b674c24ebeadf0f347769ad6e59454005bfd959f645` |

## Separate uncommitted source reviews

- `scripts/chunk_safety/cs4_demo_case.py`: the I2-only path reuses qualified
  geometry, fallback and dynamics primitives and retains the 3.0 s check,
  but duplicates the I2 orchestration from `cs4_integration.py`. The single
  offline run failed before downstream checks or runtime execution. **Do not
  publish it as a runtime-verified demonstration pathway.** Exclude this
  untracked wrapper from the documentation publication commit.
- `scripts/lib/gz_settle.sh`: the separate uncommitted edit removes the broad
  `spawner` token from two process-census regular expressions. The remaining
  `controller_manager` token still matches the standard
  `controller_manager/spawner` command path. Shell syntax and mocked census
  cases for a controller spawner, unrelated spawner, and `move_group` passed
  offline. This is a source-level check, not a fresh runtime clean-slate
  validation. Review and stage this safety-helper change in its own task,
  outside the documentation publication commit.

## Publication audit and limits

- All **22** compact-public-evidence manifest entries matched published
  SHA-256 and byte count; all **22** original source hashes matched the
  available local archives. The original raw archives remain ignored.
- The audited **98** local links across the outgoing Markdown files resolved
  offline. External links, including the Stage-2 release URL, were not checked
  without network access.
- All **17** commits after the cached `origin/main` reference were inspected
  for file scope, patch whitespace and credential patterns. No private-key,
  GitHub-token, AWS-key, OpenAI-key or email pattern was found in their
  changed file revisions. One historical CS0.3 results commit has trailing
  CSV whitespace; preserving its evidence content takes precedence over
  cosmetic editing. This audit did not contact a remote or create a commit.
- All 17 outgoing commits use one author email address already present in
  the cached public `origin/main` history; they introduce no new author
  email address to that history.
- Some already-committed documents and older CS0.3 result records include the
  local `/home/sachin/` workspace prefix. It exposes a user name and layout,
  not a credential. The compact CS12R/CS3R/CS4R publication package itself
  uses relative paths and redacted ROS endpoint IDs. Historical commit
  contents cannot be removed by a new documentation edit.
- The publication working tree is about **19 MB** excluding `.git` and ignored
  raw `evidence/`; the local raw archive is about **1.4 GB** and must remain
  excluded. No tracked file exceeded 3.2 MiB in the local audit.

Publication claims remain limited to synthetic chunk inputs, sampled Gazebo
telemetry, the tested virtual zone and scenarios, and the three qualified
recovery campaigns. There is no CS5 I2 motion footage, no runtime validation
of the modified wrapper or uncommitted clean-slate edit, no continuous-time
or hardware-safety claim, and no learned-policy end-to-end result.
