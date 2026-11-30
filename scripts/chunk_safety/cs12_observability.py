#!/usr/bin/env python3
"""Pure CS12R predicates for pre-command capture and initial reset evidence."""

from __future__ import annotations

import math

CAPTURE_READY_WALL_TIMEOUT_S = 2.0


def capture_ready(rows: list[tuple], *, capture_start_wall_s: float,
                  clock_start_s: float, clock_now_s: float,
                  publisher_count: int, joint_count: int) -> bool:
    """Require two fresh controller samples, a live publisher and advancing clock.

    A positive prior reference time_from_start makes the first reset to zero
    observable. The final row is the state to archive before publication.
    """
    if publisher_count < 1 or len(rows) < 2:
        return False
    if not all(math.isfinite(x) for x in (capture_start_wall_s, clock_start_s,
                                          clock_now_s)) or clock_now_s <= clock_start_s:
        return False
    a, b = rows[-2:]
    if not (capture_start_wall_s <= a[1] < b[1]
            and math.isfinite(a[0]) and math.isfinite(b[0])
            and 0 < a[0] < b[0] and b[0] > clock_start_s
            and math.isfinite(a[2]) and math.isfinite(b[2]) and b[2] > 0):
        return False
    return (len(b[4]) == joint_count and len(b[5]) == joint_count
            and all(math.isfinite(x) for x in (*b[4], *b[5])))


def initial_reset_index(rows: list[tuple], publish_wall_s: float,
                        next_publish_wall_s: float = math.inf) -> int | None:
    """Find a sampled time_from_start drop from a pre-command state.

    Never label the first recorded row as a transition: it needs a preceding
    controller sample, observed before the command was published.
    """
    if not math.isfinite(publish_wall_s):
        return None
    if not any(row[1] < publish_wall_s and math.isfinite(row[2])
               and row[2] > 0 for row in rows):
        return None
    for i in range(1, len(rows)):
        before, after = rows[i-1], rows[i]
        if (publish_wall_s <= after[1] < next_publish_wall_s
                and math.isfinite(before[2])
                and math.isfinite(after[2]) and after[2] < before[2] - 1e-9):
            return i
    return None
