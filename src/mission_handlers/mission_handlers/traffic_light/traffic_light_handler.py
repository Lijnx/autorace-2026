"""Only an unambiguous green signal can authorize a start."""


def light_state(labels):
    colors = [c for c in ('red', 'yellow', 'green') if 'traffic_light_'+c in labels]
    return colors[0] if len(colors) == 1 else 'unknown'
