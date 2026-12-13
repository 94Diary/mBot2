"""Shared settings and angle helpers."""

import math

FORWARD_SPEED = 0.55
FOLLOW_RAMP_START_SPEED = 0.22
FOLLOW_RAMP_SECONDS = 0.8
APPROACH_SPEED = 0.20
RETURN_SPEED = 0.50
JUNCTION_RETURN_SPEED = 0.20
SEARCH_SPEED = 0.18
# Far enough for the last robot in the start queue to reach the line. Map2
# run_p24: mbot5 starts at x=-4.0 and the start plate covers the line up to
# x=-2.875, so its sensors needed 1.04 m; at 1.0 m it gave up 4 cm short,
# searched round its spawn point (no line there) and stopped for good.
SEARCH_MAX_M = 1.5
REVERSE_SPEED = 0.22
REVERSE_SECONDS = 1.5
OBSTACLE_STOP_DISTANCE_M = 0.25
# A wall (no teammate in front) is a dead end only this close. Map1_Walled has
# a wall 0.18 m past every node: at 0.25 m the robot stopped 15 cm short of a
# corner, before the RGB row reached the side arm, and took it for a dead end
# (run_p17: all three robots turned round in the start corridor). The side
# arm shows on the outer sensors at ~0.20 m; at a dead-end wall that ends the
# line (Map1/Map2/MapLoop1) the RGB row is still on the line at 0.12 m.
WALL_DEAD_END_M = 0.12
YIELD_REVERSE_M = 1.20  # fallback when no junction position is known
YIELD_CLEARANCE_M = 0.65
YIELD_REAR_CLEARANCE_M = 0.45
YIELD_JUNCTION_CLEARANCE_M = 0.70
YIELD_BRANCH_CLEARANCE_M = 0.55
HEAD_ON_DETECT_M = 1.20
HEAD_ON_HEADING_RAD = 2.2
YIELD_LINE_TURN_GAIN = 0.35
YIELD_HEADING_GAIN = 0.8
GOAL_PARK_GAP_M = 0.10  # queue this close behind a teammate inside the goal area
GOAL_PARK_ENTRY_M = 0.15  # drive at least this far in before a missing line means "end"
# Parking robot off both line and red but this close to a goal the team knows
# (where the first robot saw red) is parked: a teammate on the plate can hide
# the red (Map2 run_p29: mbot2 at 0.07 m from the goal lost its line there).
GOAL_AT_KNOWN_M = 0.35
# Several goals: reports this close are one goal area (same as the team's
# GOAL_MATCH_M); a robot driving out of a goal ignores red until this far away.
GOAL_SAME_M = 1.00
GOAL_LEAVE_CLEAR_M = 0.50

TURN_GAIN = 0.5
MAX_TURN = 0.5
LINE_CORRECTION_SPEED = 0.18
LINE_CORRECTION_GAIN = 0.65
LINE_CORRECTION_MAX_TURN = 1.2
ROTATE_SPEED = 1.2  # ~7 deg per 10 Hz tick: still lands inside the ±4 deg turn window
TURN_TOLERANCE_RAD = 0.07
ALIGN_SPEED = 0.07              # เดินช้าเฉพาะเมื่อเซนเซอร์ในเริ่มเห็นเส้นแล้ว
ALIGN_TURN_GAIN = 0.50
ALIGN_MAX_TURN = 0.75
ALIGN_LOST_GRACE_SECONDS = 0.6
# Lines are 2.5 cm wide and the inner sensors sit 1 cm either side of the
# centre, so both see black only within +-2.5 mm of the line. Squared up to
# the grid (this close to a multiple of 90 deg), one inner sensor on black and
# neither outer one is enough: line following centres it while driving.
# Map1 run_p21: ALIGN_LINE took 2.07 s on average (72 times over 3 s) with
# the heading only 3 deg off. Leaving on one inner sensor without this check
# (2026-12-07) left robots up to 14 deg off and caused false junction sweeps.
ALIGN_EXIT_HEADING_RAD = 0.10
BRANCH_CAPTURE_SPEED = 0.16
BRANCH_CAPTURE_IGNORE_M = 0.03
BRANCH_CAPTURE_MAX_M = 0.24
PATH_COLOR_GRACE_M = 0.08
YIELD_PATH_GAP_M = 0.35  # front RGB can cross a broad junction while reversing
YIELD_LINE_END_M = 0.03  # black maze: two reversing ticks without black
REACQUIRE_TIMEOUT_SECONDS = 2.0
# Line search: black counts as the lost line when facing within this of the
# recorded heading (a second sweep takes any heading but straight back).
LOST_LINE_HEADING_RAD = 0.4
# The second sweep takes any line but the way back: black within this of
# straight behind. At a corner pivot the front RGB still sees the arm behind
# 0.4-0.6 rad off it (Map1 run_p15: mbot1 took the 15 cm dead-end arm back
# into the wall at 0.45 rad and stopped for good); side arms are at 1.57 rad.
LOST_LINE_BACK_RAD = 0.9
# Right after a turn: sweep only this far either side of the turn's target
# and take black only this close to it. Spinning on one way for 2 s (old
# rule) swung the robot onto the arm it came from (Map1 run_p15, corner J3:
# mbot2 and mbot3 both drove back up the start corridor).
REACQUIRE_SWEEP_RAD = 0.6
REACQUIRE_HEADING_RAD = 0.6
# A lost robot that has not moved (2 cm / 0.15 rad) for this long is stuck:
# blocked on its way back to the anchor (a teammate in front, which waits for
# it in turn) or stopped after a sweep found nothing. It backs off this far
# (only with no teammate close behind: there is no rear sensor) and sweeps
# afresh where it stands, at most LOST_RETRY_LIMIT times per lost spot.
# MapSwarm1 run_p31: mbot1 stood lost 600+ sim s facing mbot2, mbot2 waited
# for it, and two more robots queued behind mbot2.
LOST_STALL_SECONDS = 8.0
LOST_STALL_MOVE_M = 0.02
LOST_STALL_TURN_RAD = 0.15
LOST_BACK_OFF_M = 0.10
LOST_BACK_OFF_SECONDS = 3.0
LOST_RETRY_LIMIT = 3
# Lost again this many times within LOST_CYCLE_RADIUS_M of where the line
# was first lost (black found, squared up on, lost again) counts as stuck too.
LOST_CYCLE_LIMIT = 3
LOST_CYCLE_RADIUS_M = 0.20
ANCHOR_ARRIVAL_M = 0.015  # RGB footprint is only centimetres wide
ANCHOR_TRAVEL_SPEED = 0.10
ANCHOR_TURN_SPEED = 0.65
ANCHOR_SWEEP_RAD = 0.65
INNER_CONFIRM_TICKS = 2        # สองตัวในต้องเห็นดำติดต่อกันก่อนวิ่งปกติ
# Drive-over: a side counts as an arm when the outer sensor saw it this many
# times together with both inner sensors (MapLoop1 shadow run: every side
# with >= 2 was a real arm; the two false ones had 0).
DRIVEOVER_MIN_STRONG = 2
# Middle of a line the team already mapped (a link between two known nodes):
# an outer sensor that only grazed black there (no strong frame) is a wobble,
# not an arm. Run p33: strong frames were a real arm 212 times out of 213,
# weak-only 69 real / 31 false, and the false ones came after turns or line
# loss. So keep following there; a strong hit still stops and scans.
KNOWN_LINK_END_M = 0.15      # this far from every mapped node (arms sit at nodes)
KNOWN_LINK_LATERAL_M = 0.05  # the pivot lies on the mapped line
KNOWN_LINK_HEADING_RAD = 0.35  # and the robot drives along it
# At a mapped node the team's arms are trusted unless the sensors clearly see
# one more: an arm counts as mapped within this angle of the team's heading.
KNOWN_ARM_TOLERANCE_RAD = 0.6
# Planned-route turn: move the pivot from the hit to the mapped node, at most
# this far (the hit is matched to a route node within 0.15 m).
ROUTE_PIVOT_SHIFT_MAX_M = 0.15
# Goal route: a junction the plan does not list is crossed straight without
# scanning when the next planned node is at least this far straight ahead
# (closer than that it may be the planned node itself: scan as before) and
# at most this far to the side (parallel MapLoop1 lines are 0.40 m apart).
ROUTE_UNPLANNED_MIN_AHEAD_M = 0.30
ROUTE_UNPLANNED_LATERAL_M = 0.12
# On the planned route to the goal a right-angle turn is one arc round the
# node: no stop, pivot and creep onto the new line (2.5-3.5 s per turn, about
# half the time after the goals are found in p34-p38). The robot slows to
# ROUTE_TURN_APPROACH_SPEED within ROUTE_TURN_SLOW_M of a planned turn, so
# the outer sensor's hit leaves the axle ~10 cm short of the node: that is
# the arc's radius. Wheel speeds then 0.07 and 0.23 m/s: well inside what a
# real mBot2 does on a tired battery too (see toRealbot.md).
ROUTE_TURN_SLOW_M = 0.35
# The goal plan turned the robot round this many times within this much
# driving: ignore its turn_back until it has driven on that far.
GOAL_TURN_BACK_LIMIT = 3
GOAL_TURN_BACK_WINDOW_M = 1.0
# After turning round for a quest, drive at least this far before turning
# round for another quest change: the next junction routes it anyway.
QUEST_TURN_BACK_GAP_M = 1.0
ROUTE_TURN_APPROACH_SPEED = 0.25
ROUTE_ARC_SPEED = 0.15
ROUTE_ARC_RADIUS_M = 0.10
ROUTE_ARC_MIN_RADIUS_M = 0.06    # hit later than this: stop and pivot as before
ROUTE_ARC_MAX_TURN_RATE = 2.0    # rad/s; slower still on a tighter arc
ROUTE_ARC_MIN_TURN_RAD = 1.2     # only right-angle turns, give or take
ROUTE_ARC_MAX_TURN_RAD = 1.95
ROUTE_ARC_DONE_RAD = 0.07        # as square as a pivot (TURN_TOLERANCE_RAD)
ROUTE_ARC_PIVOT_REST_RAD = 0.3   # arc cut short by more: pivot the rest
# Before the goal too: arc round a junction or corner the team map knows well
KNOWN_TURN_PEER_CLEAR_M = 0.6   # no teammate this close to the node, or stop there as before
KNOWN_TURN_LATERAL_M = 0.05     # a known corner counts as ahead this close to our line
SIGNAL_STALE_SECONDS = 2.0     # ข้อมูลหายจริงจึงพักคำสั่งขับ และกลับมาทำต่อเมื่อข้อมูลมา
SEARCH_LOG_SECONDS = 10.0
JUNCTION_PAUSE_SECONDS = 1.0

# Front RGB sensor is ~8.5 cm ahead of the base centre in the robot description.
RGB_FRONT_OFFSET_M = 0.085
WHEEL_X_OFFSET_M = -0.015  # wheel axle behind base_link: the pivot when turning in place
JUNCTION_SLOW_RADIUS_M = 0.55
JUNCTION_LATERAL_TOLERANCE_M = 0.15
JUNCTION_ESCAPE_DISTANCE_M = 0.16  # พ้นปื้นเหลืองตรงกลางก่อนตรวจแยกใหม่
JUNCTION_APPROACH_MAX_M = 0.40  # yellow warning stripe starts 0.25 m before J
JUNCTION_APPROACH_ABORT_M = 0.48
RETURN_MARKER_RADIUS_M = 0.10
TRAIL_UPDATE_SECONDS = 1.0
# junction_color='black': stop on an outer-sensor hit, then sweep in place.
SCAN_LIMIT_RAD = math.radians(130)
SCAN_STRAIGHT_MAX_RAD = math.radians(40)  # |θ| ≤ 40° is the straight arm
SCAN_SIDE_MIN_RAD = math.radians(50)      # 50°..130° is a side arm
# Two scanned exits closer than this are one line whose hits fell into two
# bins (lines meet at right angles); same tolerance as the coordinator's
# TWIN_ARM_RAD. MapSwarm1 p42 J52: a corner seen as straight 35° + left 57°.
SCAN_TWIN_EXIT_RAD = math.radians(50)
CENTER_TOLERANCE_M = 0.02
# Centring on a point (before a scan or a turn) that takes longer than this
# (s, wall clock, as the loop's other timers) is given up: the robot carries
# on from where it stands. ~0.15 m at 0.18 m/s needs ~1 s of driving.
CENTER_STALL_SECONDS = 8.0
# A centring, scan or turn that moves the robot less than STUCK_MOVE_M and
# STUCK_TURN_RAD for STUCK_SECONDS (wall clock) is stuck (e.g. against a wall
# after overrunning a line end): it reverses for WALL_BACKOFF_SECONDS, then
# carries on.
STUCK_SECONDS = 6.0
STUCK_MOVE_M = 0.01
STUCK_TURN_RAD = math.radians(3.0)
WALL_BACKOFF_SECONDS = 1.0
LOOKAHEAD_M = 0.40             # ask the team this far before a known junction
KNOWN_NODE_RADIUS_M = 0.10      # pivot is within ~2 cm of a real node
UTURN_OFF_NODE_M = 0.05  # U-turn this far past the junction pivot: that junction lies ahead
UTURN_CENTER_MAX_M = 0.13  # ...and up to this far: its sensors pass it, so centre back on it
SIDE_ARM_ON_NODE_M = 0.05  # turn into a side arm instead of round only this close to the node
TEAM_MAP_FRESH_SECONDS = 1.0    # state arrives every 0.5 s
HEAD_ON_DECISION_SECONDS = 2.0  # wait this long for the team's hide order
HEAD_ON_FALLBACK_SECONDS = 5.0  # then use the old rule for this peer
# Start box: only the lead robot (nobody in front, no teammate out yet) leaves
# by itself; every other robot waits there for a quest (an unexplored branch
# the team assigns it) or for the goal. 2026-12-09: all robots used to leave
# one behind the other and crowd the first corridors.
START_LEADER_AHEAD_M = 1.0     # robot in front in the start box
START_LEADER_SIDE_M = 0.15
CLEAR_AHEAD_M = 0.40            # stop for a teammate this close in front
CLEAR_SIDE_M = 0.25
# Right of way never means driving into a teammate this close in front (seed7
# run_p17, J19: mbot2 had priority and centred onto the node into mbot1, which
# was waiting 9 cm short of it on the other arm; both were stuck for good).
CONTACT_AHEAD_M = 0.25
CONTACT_SIDE_M = 0.15
PEER_WAIT_TURN_BACK_SECONDS = 15.0  # stuck behind a teammate: go elsewhere
# A robot on its way back waits this long (s) for a lost teammate in front:
# enough for the teammate's LOST_RETRY_LIMIT back-offs and sweeps.
LOST_PEER_WAIT_SECONDS = 60.0
PEER_MOVING_M = 0.05  # a teammate that moved this far since the wait began is not stuck
BACK_OUT_SIGNAL_SECONDS = 1.5   # POSE keeps asking the robot behind to turn first
# A teammate counts as on our line (ahead, behind, head-on) only this close
# sideways: half the 0.40 m line spacing. At 0.32 m, run_p8 took a robot on the
# parallel line 0.40 m away for head-on; the explorer turned back halfway down
# its arm, the arm stayed unknown and every robot was sent back to it.
SAME_LINE_LATERAL_M = 0.20
DEAD_END_CLEAR_AT_JUNCTION_M = 0.15  # back at a junction: the dead end is no longer behind
HOLD_TIMEOUT_SECONDS = 60.0     # wall clock: the sim runs at ~1/3 speed
HIDE_DEPTH_M = 0.25             # wheels this far into the hiding branch
# Giving way head-on: hide in a side arm of the junction just behind, let the
# teammate pass, then carry on with the same job. Turning round instead drove
# robots metres back (to the previous junction, round corners) and dropped
# their job (MapSwarm1 run_p39 r1).
DODGE_MAX_BACK_M = 0.80   # junction at most this far behind the axle, on the line
DODGE_MIN_BACK_M = 0.13   # closer: the turned-round sensors are already past it
DODGE_ARM_FREE_M = 0.35   # no teammate this close to the hiding spot
DODGE_CLEAR_M = 0.35      # teammate this far from the junction, off our leg: passed
DODGE_WAIT_SECONDS = 15.0  # teammate not moving this long: come out anyway
DODGE_REPEAT_M = 1.0      # met the same teammate again this soon: turn round
DODGE_MIN_ARM_M = 0.35   # mapped arms shorter than this (dead-end stubs) are no hiding place

SEARCH = 'SEARCH'
FOLLOW = 'FOLLOW'
APPROACH_JUNCTION = 'APPROACH_JUNCTION'
JUNCTION_PAUSE = 'JUNCTION_PAUSE'
JUNCTION_SCAN = 'JUNCTION_SCAN'
CENTERING = 'CENTERING'
BRANCH_CAPTURE = 'BRANCH_CAPTURE'
TURNING = 'TURNING'
REACQUIRE = 'REACQUIRE'
ALIGN_LINE = 'ALIGN_LINE'
RETURNING = 'RETURNING'
LINE_LOST = 'LINE_LOST'
REVERSING = 'REVERSING'
YIELDING = 'YIELDING'
YIELD_RESUME = 'YIELD_RESUME'
YIELD_TURN = 'YIELD_TURN'
YIELD_ESCAPE = 'YIELD_ESCAPE'
YIELD_WAIT = 'YIELD_WAIT'
GOAL_REACHED = 'GOAL_REACHED'
HOLDING = 'HOLDING'  # stopped by the team while a teammate hides
GOAL_PARKING = 'GOAL_PARKING'  # inside the red goal area, driving in to park
# A peer stopped or turning on the spot at a junction points anywhere (a
# scan ends at -130 deg); its heading says nothing about whether it is
# coming back down this corridor.
ROUTE_ARC = 'ROUTE_ARC'  # turning onto a planned exit as one arc round the node
PIVOTING_STATES = (CENTERING, JUNCTION_SCAN, JUNCTION_PAUSE, TURNING, ROUTE_ARC)


def angle_difference(target, current):
    """Shortest signed angle from current to target."""
    return math.atan2(math.sin(target - current), math.cos(target - current))
