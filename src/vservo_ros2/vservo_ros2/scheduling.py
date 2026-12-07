"""Control deadlines: wait only for unused time, never sleep after an overrun."""
import math


def next_control_deadline(previous, now, period):
    if not all(math.isfinite(v) for v in (previous, now, period)) or period <= 0:
        raise ValueError('Invalid control deadline')
    return max(previous+period, now)
