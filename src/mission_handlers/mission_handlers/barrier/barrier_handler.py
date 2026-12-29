"""A disappearing flag is not an open gate."""
import numpy as np


def barrier_state(labels):
    opened = 'barrier_open' in labels
    closed = 'barrier_closed' in labels
    if opened == closed:
        return 'unknown'
    return 'open' if opened else 'closed'


def gate_corridor_clear(points, p):
    """Check from the nose through the flag zone on a validated base_footprint scan."""
    x, y = points.T
    return not np.any((x >= .066) & (x <= p['gate_clear_m']) & (abs(y) <= p['gate_half_width_m']))
