# CS4R.2 offline preparation — BLOCKED

**Status: BLOCKED / OFFLINE ONLY.** The CS4R recovery contract remains DRAFT.
No Gazebo, live experiment, qualification attempt, production regression, or
system configuration change occurred in this task. The original CS4
**FAIL / INCOMPLETE** verdict and raw attempt remain intact.

## Preserved evidence

- Original CS4: `CS4_RESULTS.md`, `CS4_INTEGRATION_CONTRACT.md`,
  `PROJECT_STATUS.md`, and
  `evidence/cs4_integrated_campaign_20261129_173657/`.
- Complete CS4R.1 Z0 benchmark: `results/cs4r1_z0_benchmark_20261129.json`
  and its unchanged source `results/cs4r1_z0_benchmark.py`. Ten measured
  repetitions, 60/60 candidates within 3.0 s, maximum 1.5298207589949016 s.
  The historical 5.327 s excursion was not reproduced. Root cause remains
  unconfirmed. The earlier qualified maximum 1.462883116998 s is in
  `CS3R_RESULTS.md` and its raw campaign evidence.
- CS4R.2 single direct-versus-instrumented comparison and first inherited
  selftest invocation: `results/cs4r_offline_validation_20261129.json`,
  `results/cs4r_cs4_selftest.log`,
  `results/cs4r_cs12r_selftest.log`, and
  `results/cs4r_cs3r_selftest.log`.
- Only affected CS4 selftest recheck after repairing the new guard bug:
  `results/cs4r_cs4_selftest_after_guard_fix.log`. The original failing log
  was retained. No subsequent timing retry was made.

## Direct observations and validated comparison

The single comparison evaluated 13 direct and 13 instrumented candidates.
All non-timing report fields matched for I0, I1, and I2. Every accepted or
rejected decision, every predicted clearance structure, each published-plan
SHA-256, dynamic feasibility result, and smoothing result matched. The I2
unsafe smoothed replacement remained rejected, and F1 remained accepted.
The instrumented path recorded 24,501 configuration-clearance evaluations
over its 13 candidates. Its maximum filter wall time was 1.640816047002 s;
the direct path maximum was 1.800381123998 s. These are separate sequential
runs, so their difference is not a causal estimate of overhead.

The measured enclosing-wrapper minus unchanged filter wall time was
0.184557676002 s in total across 13 candidates, median 0.011660340999 s
and maximum 0.032856131998 s per candidate. This includes host snapshots,
process CPU clock reads, and record construction outside the original filter
timing boundary. The first snapshot contained 20 per-CPU frequency readings
and nine thermal zones. Full per-candidate wall, process CPU, geometry-count,
host-load, available-memory, frequency, and thermal readings are in the JSON.

CS12R selftest passed (return code 0). CS3R selftest passed (36 tests, one
declared skip, return code 0). The initial CS4 selftest failed immediately
because the newly added contract-path default argument captured the frozen
path and defeated the test's temporary DRAFT contract substitution. That
instrumentation guard defect was repaired without changing a gate, and only
the affected CS4 selftest was rerun. The repaired selftest then failed at
`I1: geometric preparation time exceeded` during its fail-closed check.
This is a genuine observed failure of the unchanged 3.0 s preparation-time
gate in that offline invocation. The failing test did not persist its
per-candidate latency, so the exact I1 latency in that invocation is
unavailable. It must not be inferred from the earlier comparison.

## Conclusion and next step

The wrapper preserved the checked decisions and model outputs in one
controlled offline comparison. The required inherited CS4 selftest is **not
passing**, so CS4R is **BLOCKED**. Keep the contract DRAFT. Investigate the
recorded I1 timing failure and design a separately authorized diagnostic
step before any freeze or live campaign. Do not rerun the qualification to
obtain a favorable latency sample, alter the 3.0 s gate, or reinterpret this
failure as a pass.
