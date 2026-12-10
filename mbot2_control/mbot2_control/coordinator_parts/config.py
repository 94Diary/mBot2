"""Shared settings and angle helpers."""

import math

MATCH_RADIUS_M = 1.00
PEER_TIMEOUT_SECONDS = 4.0
JUNCTION_REACHED_M = 0.20  # robot this close to its junction has arrived
JUNCTION_PASSED_M = 0.40   # ...or this far out along the branch it took
REASSIGN_MARGIN_M = 0.5  # move a reserved branch only to a robot this much closer
# Quest distance is drive time written in metres. A robot that must turn round
# first (the way to the quest is behind it) pays this much more: a 180 deg spin
# (~2.6 s at 1.2 rad/s) plus finding the line again (~2 s) is ~1.5 m of
# driving; counted low so distance still decides most cases.
TURN_BACK_PENALTY_M = 0.6
# The robot that found a junction counts this much nearer to its other arms:
# it knows where it is against that junction for sure, while a teammate's
# distance comes from a pose estimate (no Gazebo ground truth on the real
# robot), so a teammate must be clearly nearer to take them.
FINDER_BONUS_M = 0.5
# A robot this close (along the lines) to its quest's junction keeps the
# quest: sending it elsewhere now only makes two robots meet in the junction.
ASSIGN_COMMIT_M = 0.40
# A robot that has lost its line this long (team clock) gets no quest: it
# cannot drive one, and holding it kept the quest from a robot that could
# (Map2 run_p24 mbot5, run_p27 mbot4 stood lost and were given quest after
# quest). It gets quests again once it reports any other state.
LOST_NO_QUEST_SECONDS = 10.0
# A robot still waiting in the start box counts as standing on the start
# node's first line (when this close to it, along the lines), so the team can
# measure how far it is from each quest and send it out when it is nearest.
START_AREA_M = 1.5
# A quest just given (or swapped) stays with its robot this long (s, team
# clock = sim time) before it can be moved again. Map1 run_p21: mbot2's quest
# flipped J47 <-> J50 with mbot1 every 1-2 s as both drove, and mbot2 kept
# turning round. Counted on the sim clock (``window_now``): the ledger's own
# ``now`` is the wall clock, and at RTF ~0.34 15 wall seconds were only ~5 sim
# seconds (Map1 run_p22: mbot3 and mbot4 still swapped two quests every 6-7 s).
# A robot a quest was taken from may not take that same quest back for twice
# as long.
ASSIGN_HOLD_SECONDS = 15.0
# Where each robot really was: the last node its POSE came this close to, and
# the way it drove off (once this far out). A robot's own trail can be stale
# (e.g. it turned back mid-corridor); when that trail contradicts the map, the
# link is made from where the robot really was instead of being dropped.
# Map1 run_p22: 5 links dropped split the map in two (61 + 48 nodes) and
# mbot2 had NO_ROUTE to the goal for 170 s.
PHYSICAL_NODE_M = 0.12
PHYSICAL_EXIT_M = 0.20
# An idle robot a teammate waits behind moves out of the way to a junction at
# most this far off (along the lines) and waits there instead.
MAKE_WAY_MAX_M = 3.0
# A robot that lost its line is told the nearest point on a line of the team
# map (a link between two known nodes) when one is this close: it drives
# there and sweeps, instead of only going back to where it last saw black.
LINE_HINT_MAX_M = 0.60
# An idle robot (no quest, nothing free to explore) waits where it is only if
# a junction with unexplored or being-explored arms is this close (along the
# lines). Otherwise it drives to the junction one before the nearest such
# junction and waits there, so it is near when new arms turn up. Each robot
# stages at a different unfinished junction. p28/p29: more than half of the
# quests went to robots over 2 m away; idle robots stood 770-940 sim s/round.
STANDBY_NEAR_M = 1.5
# Two arms one scan found closer than this (rad, 50 deg) are the same line:
# the maze's lines meet at right angles.
TWIN_ARM_RAD = math.radians(50.0)
# Two goal reports this close are the same goal area (plates are 0.25 m, the
# seed7 area 0.90 m long; a robot reports where it first sees red and may park
# at the far end). Map2's two goals are 4.8 m apart.
GOAL_MATCH_M = 1.00


def leg_length(x1, x2, y1, y2):
    """Length along the lines between two points of the map, not straight across."""
    # Every line of the maze runs along x or y, so the way along the lines
    # from one point to the next is |dx| + |dy|: the same as straight for a
    # link on one line, and right for a link that turns at a corner nobody
    # reported (MapLoop1 run_p12: J31 -> J37 is 0.79 m by line, 0.56 straight).
    return abs(x1 - x2) + abs(y1 - y2)


# An arm this many robots could not drive onto is taken as not there: a false
# arm from one scan (MapLoop1 run_p12: J18 west, a corner, was tried 5 times
# by all three robots, each crossing the maze). One robot missing twice in a
# row may just have measured the arm's angle badly (Map2 run_p16: mbot2 aimed
# 0.45 rad off the real J6 south arm twice; marked false, it cut off half the
# maze), so it takes ARM_FAIL_TOTAL misses from the same robot.
ARM_FAIL_LIMIT = 2
ARM_FAIL_TOTAL = 3
CARDINAL_DIRECTIONS = ('E', 'N', 'W', 'S')  # +X, +Y, -X, -Y in the map frame
DIRECTION_SECTORS = len(CARDINAL_DIRECTIONS)


def direction_key(heading):
    """Turn a world-frame heading into a cardinal branch key."""
    return round((heading % (2 * math.pi)) * DIRECTION_SECTORS /
                 (2 * math.pi)) % DIRECTION_SECTORS


# Maze lines meet at right angles, so an arm measured more than this far off
# its cardinal direction was misread (a sweep while the robot sat skewed):
# keep the cardinal heading instead. Map1_Walled run_p38 r2: J41's east arm
# was stored at -0.54 rad, mbot1 turned there on its route to the goal,
# drove off the line and was stuck for good (Map2 run_p16: 0.45 rad, J6).
ARM_HEADING_SNAP_RAD = 0.35


def arm_heading(heading, key):
    """Measured world heading of an arm, or its cardinal one if far off."""
    cardinal = key * 2 * math.pi / DIRECTION_SECTORS
    if heading is None:
        return cardinal
    off = (float(heading) - cardinal + math.pi) % (2 * math.pi) - math.pi
    return float(heading) if abs(off) <= ARM_HEADING_SNAP_RAD else cardinal
