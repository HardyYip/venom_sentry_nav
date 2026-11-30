"""Choose a refuge for a lidar obstacle in the travel corridor."""

import numpy as np

LOOKAHEAD_M = 4.5
STATIC_CLEARANCE_M = 0.50
HULL_MARGIN_M = 0.20
GOAL_TOLERANCE_M = 0.08
REFUGE_OVERSHOOT_M = 0.12


def select_refuge(ego, goal, peer, chassis, clearance_at, resolution):
    """Pick a lateral waypoint with a straight, statically clear approach."""
    route = goal - ego
    length = np.linalg.norm(route)
    if length <= GOAL_TOLERANCE_M:
        return None
    forward = route / length
    lateral = np.array([-forward[1], forward[0]])
    peer_offset = peer - ego
    peer_along = float(peer_offset @ forward)
    peer_across = float(peer_offset @ lateral)
    chassis_radius = float(np.linalg.norm(chassis, axis=1).max())
    swept_clearance = 2 * chassis_radius + HULL_MARGIN_M
    if not 0 < peer_along < min(length, LOOKAHEAD_M) or abs(peer_across) >= swept_clearance:
        return None

    waypoints = []
    for sign in (-1, 1):
        offset = max(swept_clearance + GOAL_TOLERANCE_M + REFUGE_OVERSHOOT_M + sign * peer_across,
                     STATIC_CLEARANCE_M)
        point = ego + sign * offset * lateral
        samples = np.linspace(ego, point, int(np.ceil(offset / (resolution / 2))) + 1)
        clearance = min(clearance_at(sample) for sample in samples)
        if clearance >= STATIC_CLEARANCE_M:
            waypoints.append((offset, -clearance, point))
    if not waypoints:
        raise RuntimeError('No statically clear refuge for the occupied corridor')
    _, _, point = min(waypoints, key=lambda option: option[:2])
    return point
