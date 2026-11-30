# CS0.4 primary streaming campaign — results and recovery decision

**Verdict: FAIL / LIVE VERIFIED.** The frozen qualification contract is
`CS04_STREAMING_CONTRACT.md` at commit
`534689244ec8011bee33163f5d8dd998b3f85e0e` (2026-11-29). `git show`
identifies that commit as the contract and tooling freeze; the document's
"DRAFT, NOT FROZEN" and "no run" banners were stale when the live campaign
ran. They are retained as frozen text, not retrospectively edited.

Authority for the original verdict and every gate:
`evidence/cs04_stream_campaign_20261129_095938/analysis/cs04_stream_acceptance.json`
and `analysis_stdout.log`. All 12 runs completed without an abort; S0 has
3/3 valid runs, S1/S2/S3 have 0/3 each. No streaming rate was selected.
The 244-entry production regression passed with zero failures, errors or
skips, as recorded in `PROJECT_STATUS.md`; the offline analyzer itself leaves
gate 10 deferred. Passive publisher loss was not exercised.

| Gate | Original result | Preserved finding |
| --- | --- | --- |
| 1 | PASS | S0–S3 executed and recorded. |
| 2 | **FAIL** | No valid S1, S2 or S3 repetition. |
| 3 | **FAIL** | Sim-time brackets miss resets and the frozen latency rule fails. |
| 4 | **FAIL** | Analyzer cannot establish all-message invariants for invalid streamed runs; this is not evidence of an observed envelope or velocity violation. |
| 5 | PASS | No competing command producer. |
| 6 | PASS | Preflight collision/clearance check passed. |
| 7 | None / undecided | No valid S3 run. S3 rep 1 additionally fails the post-trip measured-speed subcriterion. |
| 8 | PASS | S0 baseline reported. |
| 9 | PASS | Production-code preflight gate passed. |
| 10 | DEFERRED by analyzer | Separate 244-entry regression recorded PASS in `PROJECT_STATUS.md`. |
| 11 | PASS | Reproduction and evidence paths recorded. |

The original analyzer totals are **6 PASS, 3 FAIL, 2 undecided/deferred**.
No failed gate is changed by the diagnosis below. The brake acceleration
budget is a reportable outcome, not an acceptance gate.

Across S3, the watchdog tripped at 0.380 s after last ingest in 3/3 runs,
published exactly one STOP and nothing after it, and joint-state feedback
verified settling in 0.486–0.495 s with 0.0080–0.0082 rad maximum stop
displacement. Tracking error across all runs was 0.00132–0.00168 rad;
publication jitter p99 was 0–1 ms. These successful measurements do not
make the invalid streamed runs pass. Source: preserved
`analysis/cs04_stream_per_run_results.json` and `PROJECT_STATUS.md`.

## Diagnosis from preserved raw streams

**Confirmed measurement defect — sim-time association.**
`cs04_stream_analyze.py` assigns each `reference.time_from_start` decrease
to a message using `[publish_sim_s, next_publish_sim_s)`. An independent count
of decreases in every `*_controller_state.csv` gives **5,299 resets for
5,300 published messages**: all 11 other runs have exactly as many resets as
messages; only S2 rep 1 has 996 resets for 997 messages. The analyzer instead
reports 1–6% of streamed messages without a reset because it leaves resets
outside its publication brackets (`analysis/cs04_stream_adoption_detail.json`).
For example, S1 rep 1 has 501 publications, 501 raw resets, but only 495
assigned resets. Wire loopback counts equal publication counts in every run.
Thus the reported missing *sequence associations* do not establish that
those commands were dropped or superseded. The one-reset deficit in S2 rep 1
remains unresolved; neither loss nor supersession is proven.

**Confirmed clock-domain mismatch.** In S2 rep 1, seq 20 is stamped as
published at sim 93.616 s / wall 11337.537288 s, while the controller
sample at sim 93.618 s was recorded at wall 11337.524343 s — about 13 ms
*before* publication. The runner takes publication sim time from its latest
`/clock` callback; that value can lag the controller stream while callbacks
are processed. A reset can therefore be outside a sim-time bracket even
though the message reached the wire. Controller samples are normally about
2 ms apart; their measured gaps do not explain this cross-stream clock
ordering. Source: S2 rep 1 `*_published_messages.json`, `*_loopback.json`,
`*_controller_state.csv`, and `cs04_stream_run_condition.py`'s runner loop.

**Adoption latency remains unqualified.** The frozen analyzer reports S0's
single 991-point message at **30/45/26 ms** (sim time), and numerous
unattributed streamed outliers; all 12 runs fail the rule. S0's wall-time
publication-to-reset-sample delays are **30.4/37.1/29.7 ms**; its wall-time
publication-to-loopback delays are **17.1/19.0/16.9 ms**. A streamed message
has 61 points, but a point-count cause is **unverified** without an isolated
comparison. The mismatched sim-time brackets also make per-message streamed
latency and sample-gap attribution unreliable. An ordinal wall-time comparison
of S1 publications and resets (counts match) still finds **7/6/7 samples
above 10 ms** in reps 1/2/3; this is diagnostic only because ordinal identity
and controller receipt time are not independently recorded. Some delays are
already present at loopback, others appear between loopback and the sampled
controller callback. Loopback receipt is not controller receipt. A source of
real delay and a valid 50 Hz latency distribution remain unconfirmed.

**Confirmed S3 rep 1 scheduler boundary defect.** Last upstream chunk 20 was
ingested at sim 115.610 s. TRACK seq 269 was published at 115.990 s from
that chunk, age **0.380 s** against the 0.375 s timeout; STOP seq 270
followed at 115.991 s. The watchdog's scheduled tick is stored as
115.99000000000275 s, just beyond the TRACK tick's floating-point comparison,
and is serviced on the next runner iteration. The stale-message invariant
failure is real, at this floating-point schedule boundary. This is an
adapter scheduling defect, not evidence of a missing wire message. Raw
controller resets at 115.992 and 115.996 s show two replacements; the
analyzer's 1 ms seq-269 bracket assigns the first to STOP and leaves the
second unassigned. The STOP first waypoint is reached at controller
`time_from_start = 0.020 s` at sim 116.016 s, supporting the second reset
as STOP adoption. Sources: S3 rep 1 `*_upstream_chunks.json`,
`*_published_messages.json`, `*_watchdog_log.json`, `*_controller_state.csv`;
`cs04_stream_adapter.py` tick ordering.

**Confirmed stop-entry geometry; causal mechanism supported by the trace.**
The stop builder takes the latest *sampled* controller reference and puts
the first braking waypoint at `anchor_position + anchor_velocity × 0.020 s`,
with the same entry velocity. On S3 rep 1, the reference immediately before
the STOP reset (115.994 s) was wrist-3 position 0.200310468 rad and velocity
0.059999 rad/s. The STOP first waypoint is 0.201150974 rad at 116.016 s,
velocity 0.060039 rad/s. Straight continuation over those 22 ms would reach
0.201630456 rad: the waypoint is **0.0004795 rad behind**. The controller
reference velocity dipped to 0.019126 rad/s at 116.005 s, then rebounded
to 0.060039 rad/s at the waypoint. The same target deficit/dip pairing is
0.0002360 rad / 0.035931 rad/s in rep 2 and 0.0001171 rad /
0.042751 rad/s in rep 3. Cubic interpolation to a position behind continued
motion while matching its entry velocity explains the dip and rebound;
the generated brake ramp itself is monotone, but the **adoption blend is not**.
The original reportable peaks remain commanded 6.084/2.969/2.370 and measured
3.303/2.581/1.031 rad/s² versus the 1.0 rad/s² budget. Rep 1's measured
post-trip peak also rises 0.070397 to 0.070629 rad/s; gate 7 is not rescued
by its small magnitude. Sources: S3 `*_controller_state.csv`,
`*_published_messages.json`, and the preserved per-run results.

## Recovery decision

**Use the validated CS0.3 trajectory-replacement architecture for the
smoothing and zone experiments.** `CS03_RESULTS.md` records its live PASS,
15 valid runs and traceable seam response, with 1 Hz replacement and no
streaming qualification claim. Define and freeze a separately named
**CS0.4R recovery experiment contract** for the new smoothing/zone work,
including its own timing, safety and acceptance requirements; do not treat
CS0.3's PASS as proof of 50 Hz streaming or silently relax CS0.4's gates.
This is the shortest usable execution pathway before the 30 November 2026
application deadline. No new campaign is authorized by this report.

**50 Hz recovery is technically possible but not reliably qualifiable by
the deadline from this evidence alone.** It would require at least a
consistent event/clock association with a controller receipt or adoption
identity, correction of the watchdog boundary and stop-entry blend, and
new live qualification. The existing 50 Hz wall-time outliers and S0's
long latency still need causal isolation. The remaining blocker for CS0.4
is a trustworthy per-message adoption/latency measurement under the frozen
criteria, plus the confirmed S3 defects; the preserved verdict stays FAIL.
