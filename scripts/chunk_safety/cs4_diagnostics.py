"""Read-only CS4 candidate diagnostics around the unchanged CS3 filter.

Host probes run before and after ``evaluate``.  The authoritative latency is
still the filter's own ``Decision.processing_latency_s`` measurement.
"""

from __future__ import annotations

import os
import json
import sys
import tempfile
import time
from pathlib import Path

import cs3_filter as F


def _number(path: Path, scale: float = 1.0) -> float | None:
    try:
        return float(path.read_text().strip()) / scale
    except (OSError, ValueError):
        return None


def _string(path: Path) -> str | None:
    try:
        return path.read_text().strip()
    except OSError:
        return None


def host_snapshot() -> dict:
    """Collect available Linux host readings without changing host state."""
    try:
        load = list(os.getloadavg())
    except OSError:
        load = None
    available_kib = None
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemAvailable:"):
                available_kib = int(line.split()[1])
                break
    except (OSError, ValueError, IndexError):
        pass
    frequencies = {}
    for path in sorted(Path("/sys/devices/system/cpu").glob(
            "cpu[0-9]*/cpufreq/scaling_cur_freq")):
        frequencies[path.parent.parent.name] = _number(path, 1000.0)
    if not frequencies:
        cpu = None
        try:
            for line in Path("/proc/cpuinfo").read_text().splitlines():
                if line.startswith("processor"):
                    cpu = "cpu" + line.split(":", 1)[1].strip()
                elif line.startswith("cpu MHz") and cpu is not None:
                    frequencies[cpu] = float(line.split(":", 1)[1].strip())
        except (OSError, ValueError, IndexError):
            pass
    thermal = {}
    for path in sorted(Path("/sys/class/thermal").glob("thermal_zone[0-9]*")):
        thermal[path.name] = dict(
            type=_string(path / "type"),
            temp_c=_number(path / "temp", 1000.0))
    return dict(loadavg_1_5_15=load, mem_available_kib=available_kib,
                cpu_frequency_mhz=frequencies, thermal_zones=thermal)


def evaluate(candidate, zone, model, p0, records: list):
    """Record one evaluation; leave all filter arguments and decisions intact."""
    outer_start = time.perf_counter()
    before = host_snapshot()
    cpu_start = time.process_time()
    filter_start = time.perf_counter()
    try:
        decision = F.evaluate(candidate, zone, model, p0)
    except Exception as exc:
        records.append(dict(
            candidate_case=candidate.case, candidate_index=candidate.index,
            candidate_description=candidate.description,
            wall_processing_s=time.perf_counter() - filter_start,
            wall_measurement_source="wrapper_exception_elapsed_no_decision",
            process_cpu_s=time.process_time() - cpu_start,
            geometry_configuration_evaluations=None,
            geometry_count_unavailable_reason="filter raised before Decision",
            host_before=before, host_after=host_snapshot(),
            evaluation_exception=repr(exc)))
        raise
    cpu_s = time.process_time() - cpu_start
    after = host_snapshot()
    record = dict(
        candidate_case=candidate.case, candidate_index=candidate.index,
        candidate_description=candidate.description,
        wall_processing_s=decision.processing_latency_s,
        process_cpu_s=cpu_s,
        geometry_configuration_evaluations=decision.geometry_evaluations,
        geometry_sample_coverage=(decision.clearance.samples
                                  if decision.clearance else 0),
        exact_cache_hits=decision.cache_hits,
        adoption_states_evaluated=decision.start_states_evaluated,
        accepted=decision.accepted, reasons=list(decision.reasons),
        host_before=before, host_after=after)
    records.append(record)
    record["outer_wall_s"] = time.perf_counter() - outer_start
    record["instrumentation_outer_minus_filter_s"] = (
        record["outer_wall_s"] - decision.processing_latency_s)
    return decision


def persist_failure(records: list, reason: str, path: Path | None = None) -> Path:
    """Save all completed candidate records before a preparation failure escapes."""
    if path is None:
        descriptor, name = tempfile.mkstemp(prefix="cs4r_preparation_failure_",
                                            suffix=".json")
        os.close(descriptor)
        path = Path(name)
    else:
        path.parent.mkdir(parents=True, exist_ok=True)
    rows = [dict(row) for row in records]
    for row in rows:
        row["failure_reason"] = (reason if
            "geometric preparation time exceeded" in reason and
            (row["candidate_case"] == reason.split(":", 1)[0] or
             row["candidate_case"].startswith(reason.split(":", 1)[0] + "_")) and
            row["wall_processing_s"] > F.MAX_FILTER_S_PER_CANDIDATE
            else None)
    path.write_text(json.dumps(dict(failure_reason=reason, candidates=rows),
                               indent=2) + "\n")
    print(f"CS4 preparation diagnostics: {path}", file=sys.stderr)
    return path
