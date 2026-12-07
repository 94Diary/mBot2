"""Shared settings and angle helpers."""

import math

MATCH_RADIUS_M = 1.00
PEER_TIMEOUT_SECONDS = 4.0
JUNCTION_REACHED_M = 0.20  # robot this close to its junction has arrived
JUNCTION_PASSED_M = 0.40   # ...or this far out along the branch it took
REASSIGN_MARGIN_M = 0.5  # move a reserved branch only to a robot this much closer


def leg_length(x1, x2, y1, y2):
    """Length along the lines between two points of the map, not straight across."""
    # Every line of the maze runs along x or y, so the way along the lines
    # from one point to the next is |dx| + |dy|: the same as straight for a
    # link on one line, and right for a link that turns at a corner nobody
    # reported (MapLoop1 run_p12: J31 -> J37 is 0.79 m by line, 0.56 straight).
    return abs(x1 - x2) + abs(y1 - y2)


# An arm nobody could drive onto this many times in total (any robots) is
# taken as not there: a false arm from one scan (MapLoop1 run_p12: J18 west,
# a corner, was tried 5 times by all three robots, each crossing the maze).
ARM_FAIL_LIMIT = 2
CARDINAL_DIRECTIONS = ('E', 'N', 'W', 'S')  # +X, +Y, -X, -Y in the map frame
DIRECTION_SECTORS = len(CARDINAL_DIRECTIONS)


def direction_key(heading):
    """Turn a world-frame heading into a cardinal branch key."""
    return round((heading % (2 * math.pi)) * DIRECTION_SECTORS /
                 (2 * math.pi)) % DIRECTION_SECTORS
