"""A disappearing flag is not an open gate."""


def barrier_state(labels):
    opened = 'barrier_open' in labels
    closed = 'barrier_closed' in labels
    if opened == closed:
        return 'unknown'
    return 'open' if opened else 'closed'
