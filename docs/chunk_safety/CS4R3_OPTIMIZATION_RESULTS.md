# CS4R.3 targeted geometric-filter optimization — offline evidence

**Status: READY FOR MANUAL REVIEW / OFFLINE ONLY.** The historical CS4R.2 failing I1
candidate, exact latency, CPU time and host state are unknown. New measurements
here do not reconstruct them. No simulator or qualification attempt is used.

## Predeclared paired benchmark protocol (before the benchmark)

Load the native URDF model once and construct the five frozen I1 candidates
once. Use the committed pre-optimization geometry source at `HEAD` as the
original and the working-tree geometry as the optimized implementation. Keep
the same candidates, zone, P0, Python process, host, and filter timing boundary.
Run five alternating original/optimized pairs for each candidate, reversing
which implementation runs first on successive pairs. Do not warm or discard
slow measurements. Record all 50 decisions, process CPU time, the filter's
own wall latency, host snapshots before and after, geometry sample count,
and instrumentation outer-wall overhead. Report minimum, median, nearest-rank
p95, and maximum per variant, plus paired speedup. No host tuning, affinity,
or dependency changes. The engineering target is about 1.0 s maximum; the
official preparation gate remains 3.0 s.

The paired benchmark is diagnostic only. An original or optimized sample above
3.0 s remains in the record and is reported, never replaced or excluded.

## Additional predeclared I2 benchmark (after the observed offline failure)

The inherited CS4 selftest failed on the unsafe smoothed I2 candidate during
CS4R.3 offline qualification. Preserve that invocation and its diagnostics.
After implementing exact candidate-local memoization, run the same five
alternating original/optimized pairs for this additional candidate, preserving
all ten samples. The original path disables memoization and uses the committed
geometry; the optimized path uses exact-key candidate-local memoization and
the working-tree invariant reuse. Keep this I2 series separate from the
predeclared five-I1 summary so the added case cannot silently replace an I1
measurement. No observed slow result is excluded.

## Observed diagnostics and profiling

The historical CS4R.2 I1 failure remains unidentified. The new, explicitly
separate profile `results/cs4r3_i1_profile_20261129_215340.json` evaluated all
five I1 candidates before optimization. Inclusive component times overlap
and must not be summed.

| I1 index | Wall / CPU (s) | Samples / unique / repeats | FK calls | Capsule transforms | Segment-box calls | FK / capsule / segment time (s) |
| --- | --- | --- | ---: | ---: | ---: | --- |
| 0 | 0.679 / 0.679 | 1025 / 1025 / 0 | 1025 | 13,325 | 13,325 | 0.249 / 0.362 / 0.241 |
| 1 | 1.562 / 1.562 | 2325 / 2278 / 47 | 2325 | 30,225 | 30,225 | 0.565 / 0.824 / 0.555 |
| 2 | 1.540 / 1.539 | 2325 / 2275 / 50 | 2325 | 30,225 | 30,225 | 0.559 / 0.813 / 0.546 |
| 3 | 1.556 / 1.556 | 2325 / 2275 / 50 | 2325 | 30,225 | 30,225 | 0.558 / 0.812 / 0.562 |
| 4 | 1.533 / 1.533 | 2325 / 2276 / 49 | 2325 | 30,225 | 30,225 | 0.558 / 0.813 / 0.539 |

Exact full-configuration reuse would hit only 0–2.15% of these I1 samples.
Source-level count from the profiled original implementation: each FK call
recomputed six axis normalizations and Rodrigues `K@K` terms; each capsule
placement reconverted 13 constant endpoint pairs; each of the 13 distance
calls created a witness point even though the configuration retains only its
single limiting link's witness. Thus index 1 repeated 13,950 invariant
Rodrigues preparations, 30,225 endpoint conversions, and 30,225 witness
constructions. This count follows from the measured call counts and the
original loop structure; it is not a separate timer measurement.

The first post-optimization inherited CS4 selftest **failed**, and its
unaltered log and copied candidate diagnostics are
`results/cs4r3_20261129_220354_cs4_selftest.log` and
`results/cs4r3_20261129_220354_cs4_preparation_failure.json`. The observed
unsafe smoothed I2 candidate took **3.084725 s wall, 3.035471 s process CPU,
2,309 geometry evaluations**, exceeding the unchanged 3.0 s gate. The
diagnostic file records the exact case-level failure, host snapshots, and
all 13 completed candidate records. In that first record, the per-row
`failure_reason` field was null for `I2_unsafe_smoothed` because the name
match required exactly `I2`; that prospective diagnostic bug has been fixed.
The original failed record is preserved as written.
The failing candidate's host snapshots show load averages
3.681/3.241/2.788 before and 5.229/3.569/2.896 after, 20 frequency readings
spanning 400–1700 MHz before and 950–1000 MHz after, and nine thermal zones
spanning 20–69 °C before and 20–66 °C after. These are observations, not a
root-cause finding. A direct isolated check of the corrected persistence
helper attributed the exact I2 timing reason to `I2_unsafe_smoothed`.

The new I2 profile `results/cs4r3_i2_unsafe_profile_20261129_220959.json`
found **2,309 samples, 1,763 unique configurations, 546 exact repeats
(23.65%)**, including one configuration evaluated 500 times. It recorded
30,017 capsule transformations and distance calls and 5,862 sampled-depth
calls. Inclusive FK, capsule, distance, and sampled-depth costs were 0.355,
0.533, 0.246, and 0.327 s in that separate diagnostic run. It does not
reconstruct the failed selftest's timing.

## Implemented change and exactness

The filter now creates one exact-byte cache per candidate. Its key is the
six `float64` joint values' bytes, with no rounding or quantization. The
same zone and robot model are used for the entire candidate. Every 2 ms
sample and all 51 states for each jittered candidate still contribute to per-sample minima and
the Hermite interval bounds; an exact hit only reuses a previously computed
configuration clearance. The `Decision` records actual FK/geometry calls
and cache hits separately from sample coverage.

The geometry path precomputes constant URDF axis Rodrigues operands and
capsule endpoints once per model, uses the zone's immutable tuple bounds,
and constructs a witness only for the limiting link. The scalar segment-box
distance public API remains available. These changes alter neither the
capsules nor the computed bound. The exact A/B result is
`results/cs4r3_equivalence_20261129_221337.json`: **34/34 candidate
decisions and complete non-timing clearance records identical**, covering
CS3R, CS4, rejected proposals, F1, and three static cases on either side of
the 50 mm margin. **4/4 fallback selections identical**, including an unsafe
active trajectory; FK matrices were exact for four boundary configurations
and distance/witness exact for five adversarial segments. The three boundary
certified clearances were 0.04999999999900008, 0.05000000000000006, and
0.050000000001000036 m, with identical reject/accept/accept decisions.
CS4 plan hashes were `d03071f0…` (I0) and `181406ec…` (I1), with identical
dynamic feasibility from the same unchanged trajectories. No numerical
tolerance was used; every compared non-timing value matched exactly.

## Final paired benchmark

All 60 final paired measurements are in
`results/cs4r3_paired_benchmark_20261129_221509.json`. Each row retains
candidate, repetition, order, wall and CPU time, geometry count, exact cache
hits, host snapshots and instrumentation overhead. The summaries use all 25
I1 samples per variant and all five I2 samples per variant; nearest-rank p95.
The original arm uses committed geometry with memoization disabled; the
optimized arm uses working-tree geometry and the candidate-local cache.

| Candidate / variant | Wall min / median / p95 / max (s) | CPU median / max (s) | Geometry calls | Paired speedup median |
| --- | --- | --- | --- | ---: |
| I1 original | 0.644 / 1.560 / 3.552 / 4.121 | 1.560 / 4.093 | 1025 or 2325 | — |
| I1 optimized | 0.419 / 0.964 / 1.267 / 2.382 | 0.965 / 2.381 | 1025 or 2275–2278 | 1.538× |
| I2 unsafe original | 1.520 / 1.534 / 1.821 / 1.821 | 1.534 / 1.821 | 2309 | — |
| I2 unsafe optimized | 0.762 / 0.768 / 0.890 / 0.890 | 0.769 / 0.891 | 1763 | 1.998× |

I1 optimized cache hit rates were 0% for index 0 and 2.02–2.15% for
indices 1–4; I2 was 23.6466%. Median wrapper overhead, which includes host
snapshots outside the unchanged filter timer, was 0.0120 s original versus
0.0125 s optimized for I1, and 0.0107 versus 0.0110 s for I2. The largest
overheads were 0.0511, 0.0564, 0.0118, and 0.0126 s respectively.

**Observed host variation:** the two original I1 samples above 3.0 s had
process CPU times of 3.523 and 4.093 s. The 2.382 s optimized I1 sample had
2.381 s process CPU. Their retained host snapshots show varying load and
reported frequencies, including approximately 750–1100 MHz during the
slow sequence; these readings do not establish a cause. CPU time closely
accounts for wall time in the slow samples. The optimized maximum remained
below the official 3.0 s gate but exceeded the approximately 1.0 s
engineering target. No measurement was discarded or retried to improve it.

## Offline qualification and remaining limit

The final inherited selftest record is
`results/cs4r3_final_selftests_20261129_221658.json`, with separate full logs.
CS3, CS3R, CS4 (including the synthetic forced timing-gate persistence
assertion), and CS12R all returned **0**. The earlier CS4 timing-gate failure
and its full candidate record remain preserved in the first invocation above;
the later passing invocation followed a source change adding exact
candidate-local memoization, not a measurement retry of unchanged code.

The offline production regression is
`results/cs4r3_production_regression_20261129_222232.json` with its exact
`colcon test` and `colcon test-result --all --verbose` logs: both commands
returned **0**, and the result was **244 tests, 0 errors, 0 failures,
0 skipped**. No simulator was launched. `git diff --check` and syntax checks
are recorded in the task return.

The optimized benchmark maximum of 2.382 s satisfies the unchanged 3.0 s
preparation gate under the measured conditions. It misses the approximately
1.0 s engineering maximum, and a later host excursion remains possible.
The historical I1 latency root cause is unconfirmed. This is an offline
readiness result for manual review of the DRAFT contract, not a CS4R live
qualification or a prediction of worst-case host latency.
