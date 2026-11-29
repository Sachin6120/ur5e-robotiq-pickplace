# CS4R — controlled integrated qualification recovery contract

**Status: FROZEN for live evaluation.**

**Offline disposition: reviewed for one prospective live recovery attempt.**
The earlier CS4R.2 selftest failure in `CS4R_OFFLINE_RESULTS.md` remains
preserved. CS4R.3's exact optimization, new failed and passing offline
invocations, equivalence, complete paired measurements, and 244-entry
regression are reported in `CS4R3_OPTIMIZATION_RESULTS.md`. The optimized
benchmark met the official 3.0 s gate but missed the approximately 1.0 s
engineering maximum. Live execution requires separate explicit authorization.

## CS4R.3 targeted filter optimization — frozen amendment

The historical CS4R.2 failing I1 candidate and its exact timing and host
state remain **unknown**. They are not reconstructed from later measurements.
Preparation now persists completed per-candidate diagnostics before any
exception escapes: candidate identity, the unchanged filter wall latency,
process CPU time, geometry evaluation count, host snapshots, and the exact
failure reason. An offline forced timing-gate test proved the record is
durable while the exception still propagates.

The frozen CS4R.3 implementation reuses exact invariant geometry operands and
candidate-local configuration clearances keyed by the exact six-float byte
representation, with a fresh cache per candidate and no cross-zone reuse.
The committed geometry implementation is the original comparison source.
The 51 adoption states, 2 ms trajectory grid, Hermite displacement bounds,
all link capsules, 50 mm clearance margin, 0.010 rad tracking allowance,
0.5 rad/s velocity limit, and 3.0 s preparation latency gate are unchanged.
Candidate and ordered fallback semantics are unchanged. No quantized cache,
coverage reduction, gate relaxation, or hidden retry is allowed.

The freeze review retained the new profile for all five I1 candidates, every
paired original-versus-optimized benchmark repetition (including slow ones),
and exact numerical equivalence over every distinct CS3R and CS4 candidate,
rejected proposals, F1 paths, and boundary/adversarial checks. Report
minimum, median, p95, maximum, CPU time, geometry count, speedup, and
instrumentation overhead. The approximately 1.0 s maximum is an engineering
target only; the frozen acceptance gate remains 3.0 s. Required offline
validation includes CS3, CS3R, CS4, CS12R inherited selftests, the
optimization equivalence test, and the 244-entry production regression.
Any failed invocation remains recorded and is not replaced by a favorable
rerun. The reviewed offline results are preserved in
`CS4R3_OPTIMIZATION_RESULTS.md` and the exact result files it names.

The candidate-local cache is created inside each `cs3_filter.evaluate` call,
after its `perf_counter` start, and all key creation, cache lookup, missed
geometry evaluation, sample aggregation, and Hermite interval bounds remain
inside `Decision.processing_latency_s`. Keys are the exact bytes of the six
`float64` joint values; no cache is shared across candidates, zones, or
models. Cached `ConfigurationClearance` values are read only while the local
cache exists. Their per-link maps are copied into path-level aggregates, and
no code path mutates a cached value.

Reusable model initialization is outside that per-candidate filter timer when
`cs4_integration.prepare` loads its one model before candidate evaluation.
That initialization now precomputes URDF-axis Rodrigues operands and capsule
endpoints once per model; it depends on neither candidate nor zone. Candidate
construction and host snapshots also occur outside the unchanged filter
timer, as in the original preparation path. The original and optimized paired
benchmark each load their model and build the same candidates once before
their measured evaluations. The 3.0 s per-candidate gate still applies to
`Decision.processing_latency_s` without adjustment.

## Authority and preserved results

This contract inherits every acceptance criterion, validity requirement,
case definition, numerical threshold, and no-retry rule in the frozen
`CS4_INTEGRATION_CONTRACT.md`. It neither reclassifies nor edits the original
**CS4 FAIL / INCOMPLETE** verdict in `CS4_RESULTS.md` and
`PROJECT_STATUS.md`. The original raw attempt remains
`evidence/cs4_integrated_campaign_20261129_173657/`, including its frozen
contract identity, `analysis/cs4_results.json`, manifest, selftest logs,
offline gate, and production regression. No historical evidence is replaced.

CS4R.1 is diagnostic evidence, not a qualification attempt. Its complete
ten-repetition Z0 benchmark and exact source are preserved at
`results/cs4r1_z0_benchmark_20261129.json` and
`results/cs4r1_z0_benchmark.py` (copied unchanged from `/tmp`). All 60 measured
candidate evaluations were under 3.0 s; the maximum was
1.5298207589949016 s. The prior CS3R qualified maximum was
1.462883116998 s. The original 5.327 s excursion was not reproduced, and its
root cause remains unconfirmed. No algorithm optimization is justified by
these data. The benchmark's `geometry_evaluations_per_candidate` is its
reported configuration-clearance sample count; no filter algorithm was
altered by that benchmark.

## Controlled execution and instrumentation

Run on the existing native Linux host with its normal configuration, ROS 2
Jazzy workspace overlay, and no competing intentional CPU-heavy jobs. Record
the process census and host diagnostics; do not change CPU governors, affinity,
thermal controls, dependencies, or system configuration. Do not delay or
reschedule a run based on a favorable instantaneous latency. If preconditions
or a frozen gate fail, preserve the failure and abort.

For each CS4 preparation candidate, record case/index/description, the
unchanged `Decision.processing_latency_s` wall-clock metric, enclosing process
CPU time, configuration-clearance evaluation count (`clearance.samples`),
adoption-state count, decision, and host snapshots before and after. Host
snapshots contain load averages, available memory, available per-CPU frequency
readings, and available thermal-zone temperature/type readings. Missing sysfs
readings are recorded as absent, never inferred. Host reads occur outside the
filter's existing `perf_counter` boundary. The optional F1 evaluation hook
calls the same filter function and preserves fallback ordering. The original
3.0 s wall-clock gate still uses `Decision.processing_latency_s`; CPU time and
host readings are diagnostic only. Record any selftest failure and its host
context, including slow measurements. No automatic retry, exclusion,
relabeling, or second attempt after an unfavorable timing sample.

The reviewed instrumented offline result matches the frozen source for
accepted/rejected decisions, predicted clearance, published trajectory
hashes, dynamic feasibility, and smoothing results. The direct-versus-wrapped
measurement quantifies instrumentation overhead and retains all measurements.
Offline validation is not live qualification.

## One prospective qualification attempt

After this freeze, one separate explicit
authorization may permit **one** complete CS4R qualification attempt. The
recovery command is guarded by this document's exact frozen status banner.
The attempt is one indivisible campaign: preparation, all inherited mandatory
selftests (CS4, CS12R, CS3R), clean-slate assertion, preflight, all nine
original live experiments in round-robin order (`I0`, `I1`, `I2`, three
repetitions each), clean teardown, analysis, and the 244-test production
regression after clean teardown. On any frozen gate failure, record it and
abort before further runs. A failed or incomplete attempt remains failed or
incomplete. No retry until a pass appears; any later attempt requires a new
contract and separate authorization.

The original live gates remain exactly: 9/9 valid runs; matching accepted
publications and loopback waypoints with causal resets; at least 95% controller
coverage; at most 0.010 s sample gap; publication jitter within ±0.050 s;
three same-repetition I0/I1 pairs each at least 50% lower worst sampled
six-joint controller-reference acceleration in the four −0.020 to +0.300 s
replacement windows; zero detected measured zone penetration; measured
clearance strictly above 0.050 m and no lower than the accepted certified
bound; sampled reference velocity strictly below 0.5 rad/s; tracking at most
0.010 rad; three rejected I2 replacements absent from publication and
loopback; three independently validated F1 continuations reaching measured
endpoint within 0.010 rad and measured velocity within 0.001 rad/s for the
trailing 1.5 s; and production regression of 244 tests with zero errors,
failures, and skips. The 3.0 s per-candidate preparation-time bound, all
original acceleration and clearance gates, and every inherited selftest
remain mandatory. Offline model predictions cannot substitute for live data.

## Manual live procedure after freeze and separate authorization

```bash
cd /home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace
source /home/sachin/ur5e_ws/install/setup.bash
python3 scripts/chunk_safety/cs4_campaign.py --recovery
```

The runner must create a new `evidence/cs4r_integrated_campaign_*` directory.
This freeze does not itself authorize simulator execution.
