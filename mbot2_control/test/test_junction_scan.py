"""All-black junctions: outer-sensor trigger, in-place scan and exit choice."""

import math
import time
import unittest
from unittest import mock

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from mbot2_control import maze_solver
from mbot2_control.maze_solver import MazeSolver
from mbot2_control.modules.sensors.quad_rgb_sensor import QuadRGBArray
from mbot2_control.solver_parts.config import ROUTE_TURN_APPROACH_SPEED

BLACK = (10, 10, 10)
RED = (200, 20, 20)
WHITE = (240, 240, 240)
YELLOW = (100, 87, 0)


def image(rgb):
    msg = Image()
    msg.data = bytes(rgb)
    return msg


class SensorNode(Node):
    def __init__(self, junction_color):
        super().__init__('sensor_test')
        self.declare_parameter('junction_color', junction_color)
        self.declare_parameter('goal_color', 'red')


class BlackModeSensorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = SensorNode('black')
        self.sensors = QuadRGBArray(self.node)
        self.callbacks = [self.sensors._make_callback(i) for i in range(4)]

    def tearDown(self):
        self.node.destroy_node()

    def show(self, *colours):
        for callback, rgb in zip(self.callbacks, colours):
            callback(image(rgb))

    def test_black_mode_reports_no_junction_colour(self):
        self.show(YELLOW, YELLOW, YELLOW, YELLOW)
        self.assertEqual([False] * 4, self.sensors.yellow)

    def test_outer_hit_callback_fires_between_ticks(self):
        hits = []
        self.sensors.on_outer_hit = lambda: hits.append(True)
        self.show(WHITE, BLACK, BLACK, WHITE)
        self.assertEqual([], hits)
        self.show(BLACK, BLACK, BLACK, WHITE)  # side branch passes under sensor 1
        self.show(WHITE, BLACK, BLACK, WHITE)  # gone again before the next tick
        self.assertTrue(hits)

    def test_outer_black_without_inner_line_is_not_a_hit(self):
        hits = []
        self.sensors.on_outer_hit = lambda: hits.append(True)
        self.show(BLACK, WHITE, WHITE, WHITE)  # drifted off the line
        self.assertEqual([], hits)


SENSOR_Y = (0.030, 0.010, -0.010, -0.030)
HALF_LINE = 0.0125  # 2.5 cm lines as in mbot2_seed7_maze

INBOUND = (-1.0, 0.0, 0.5, 0.0)  # robot drives +x toward a junction at (0.5, 0)
STRAIGHT = (0.5, 0.0, 1.0, 0.0)
LEFT = (0.5, 0.0, 0.5, 0.5)
RIGHT = (0.5, 0.0, 0.5, -0.5)


def on_segment(px, py, segment):
    x1, y1, x2, y2 = segment
    dx, dy = x2 - x1, y2 - y1
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy)) <= HALF_LINE


class FloorHarness:
    """Real MazeSolver over a drawn black floor; sensors fire as callbacks."""

    SUBSTEPS = 5
    team_state_age = 0.0  # seconds since the last /maze_team/state

    def __init__(self, node, segments, clock=None, red_boxes=()):
        self.node = node
        self.clock = clock
        self.red_boxes = red_boxes  # (xmin, xmax, ymin, ymax) under the line
        self.segments = segments
        self.sent = []
        node.cmd_pub.publish = self.sent.append
        node.ultrasonic.ready = True
        node.ultrasonic.distance_m = None
        self.callbacks = [node.sensors._make_callback(i) for i in range(4)]
        self.read_floor()

    def read_floor(self):
        x, y, yaw = self.node.pose
        for callback, offset in zip(self.callbacks, SENSOR_Y):
            sx = x + 0.085 * math.cos(yaw) - offset * math.sin(yaw)
            sy = y + 0.085 * math.sin(yaw) + offset * math.cos(yaw)
            black = any(on_segment(sx, sy, s) for s in self.segments)
            red = any(a <= sx <= b and c <= sy <= d for a, b, c, d in self.red_boxes)
            callback(image(BLACK if black else RED if red else WHITE))

    def tick(self, dt=0.1):
        now = time.monotonic()
        self.node.ultrasonic.last_seen_at = now
        self.node.last_odom_at = now
        self.node.last_team_state_at = now - self.team_state_age
        self.node.tick()
        cmd = self.sent[-1]
        if self.clock is not None:
            self.clock[0] += dt
        axle = maze_solver.WHEEL_X_OFFSET_M
        for _ in range(self.SUBSTEPS):
            x, y, yaw = self.node.pose
            ax, ay = x + axle * math.cos(yaw), y + axle * math.sin(yaw)
            step = dt / self.SUBSTEPS
            yaw += cmd.angular.z * step
            ax += cmd.linear.x * step * math.cos(yaw)
            ay += cmd.linear.x * step * math.sin(yaw)
            self.node._update_pose(ax - axle * math.cos(yaw),
                                   ay - axle * math.sin(yaw), yaw)
            self.read_floor()
        return cmd


class BlackJunctionScanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        # Simulated clock: speed ramps and pauses must not depend on how fast
        # the test machine runs.
        self.clock = [1000.0]
        patcher = mock.patch.object(time, 'monotonic', lambda: self.clock[0])
        patcher.start()
        self.addCleanup(patcher.stop)
        self.node = MazeSolver(parameter_overrides=[
            Parameter('junction_color', value='black')])
        self.node._update_pose(0.0, 0.0, 0.0)
        self.reports = []

    def tearDown(self):
        self.node.destroy_node()

    def use_team(self):
        self.node.team_enabled = True
        self.node._team_report = self.reports.append

    def drive(self, segments, until, max_ticks=600, state=maze_solver.FOLLOW,
              team_state_age=0.0):
        self.robot = FloorHarness(self.node, segments, self.clock)
        self.robot.team_state_age = team_state_age
        self.node._change_state(state)
        self.scan_rotation = 0.0
        for _ in range(max_ticks):
            if until():
                return
            before = self.node.pose[2]
            scanning = self.node.state == maze_solver.JUNCTION_SCAN
            self.robot.tick()
            if scanning:
                self.scan_rotation += abs(maze_solver.angle_difference(
                    self.node.pose[2], before))
        self.fail(f'never reached the expected state; now {self.node.state}')

    def branch_requests(self):
        return [r for r in self.reports if r.get('type') == 'BRANCH_REQUEST']

    def back_on_line_after(self, x_min=None, y_min=None):
        def done():
            x, y, _ = self.node.pose
            return (self.node.state == maze_solver.FOLLOW
                    and (x_min is None or x > x_min)
                    and (y_min is None or y > y_min))
        return done

    def test_t_junction_records_left_and_straight(self):
        self.use_team()
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        node = self.node.junctions[-1]
        self.assertTrue(node['left_open'])
        self.assertTrue(node['straight_open'])
        self.assertFalse(node['right_open'])

    def test_team_is_offered_only_scanned_exits(self):
        self.use_team()
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        choices = {c['name']: c['heading']
                   for c in self.branch_requests()[-1]['choices']}
        self.assertEqual({'straight', 'left', 'back'}, set(choices))
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            choices['straight'], 0.0), delta=0.15)
        # Measured, not snapped: the hit point is the near edge of the arm and
        # the axle stops up to 2 cm short, so the arm reads nearer 73 deg.
        self.assertAlmostEqual(math.pi / 2, choices['left'], delta=0.35)
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            choices['back'], math.pi), delta=0.15)

    def test_cross_scans_both_sides_within_400_degrees(self):
        self.node.driveover_junctions = False  # the sweep itself
        self.drive([INBOUND, STRAIGHT, LEFT, RIGHT],
                   until=lambda: bool(self.node.junctions))
        node = self.node.junctions[-1]
        self.assertTrue(node['left_open'] and node['right_open'])
        self.assertLess(self.scan_rotation, math.radians(400))
        self.assertGreater(self.scan_rotation, math.radians(360))

    def test_left_hit_checks_only_the_left_side(self):
        # Sensor 1 found the arm; sensor 4 saw nothing, so no right sweep.
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: bool(self.node.junctions))
        node = self.node.junctions[-1]
        self.assertTrue(node['left_open'] and node['straight_open'])
        self.assertFalse(node['right_open'])
        self.assertLess(self.scan_rotation, math.radians(150))

    def test_right_hit_checks_only_the_right_side(self):
        self.drive([INBOUND, STRAIGHT, RIGHT],
                   until=lambda: bool(self.node.junctions))
        node = self.node.junctions[-1]
        self.assertTrue(node['right_open'] and node['straight_open'])
        self.assertFalse(node['left_open'])
        self.assertLess(self.scan_rotation, math.radians(150))

    def align_on(self, y, yaw):
        """ALIGN_LINE beside a straight line along x (y = lateral offset)."""
        self.node.pose = (0.0, y, yaw)
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node.line_search_after = maze_solver.FOLLOW
        self.node.align_guard = None
        self.node.inner_confirm_ticks = 0
        self.node._change_state(maze_solver.ALIGN_LINE)
        self.node.align_last_black_at = time.monotonic()

    def test_align_leaves_on_one_inner_sensor_when_square(self):
        # 1.2 cm off: only the right inner sensor is on the 2.5 cm line.
        self.align_on(0.012, 0.0)
        self.assertEqual([False, False, True, False], list(self.node.sensors.black))
        for _ in range(3):
            self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def test_align_keeps_squaring_up_when_turned_off_the_line(self):
        # One inner sensor on black but 14 deg off (the 2026-12-07 rollback).
        self.align_on(-0.011, 0.25)
        self.assertEqual([False, False, True, False], list(self.node.sensors.black))
        for _ in range(2):
            self.robot.tick()
        self.assertEqual(maze_solver.ALIGN_LINE, self.node.state)

    def test_corner_turns_without_asking_the_team(self):
        self.use_team()
        self.drive([INBOUND, LEFT], until=self.back_on_line_after(y_min=0.2))
        self.assertEqual([], self.node.junctions)
        self.assertEqual([], self.branch_requests())
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            self.node.pose[2], math.pi / 2), delta=0.3)

    def test_false_trigger_keeps_following_the_line(self):
        self.node.driveover_junctions = False  # a speck fools a drive-over
        speck = (0.5, 0.025, 0.5, 0.035)  # touches only the left outer sensor
        self.drive([INBOUND, STRAIGHT, speck],
                   until=self.back_on_line_after(x_min=0.75))
        self.assertEqual([], self.node.junctions)
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            self.node.pose[2], 0.0), delta=0.3)

    def test_line_end_with_crossbar_turns_back(self):
        crossbar = (0.5, -0.04, 0.5, 0.04)
        self.drive([INBOUND, crossbar],
                   until=lambda: self.node.state == maze_solver.TURNING
                   and self.node.turn_kind == 'UTURN')
        self.assertEqual([], self.node.junctions)

    def test_dead_end_reports_blocked_branch(self):
        self.use_team()
        branch = {'junction_id': 3, 'direction': 0, 'choice': 'straight',
                  'request_id': 'r1', 'previous_route_order': None}
        self.node.active_team_branch = dict(branch)
        crossbar = (0.5, -0.04, 0.5, 0.04)
        self.drive([INBOUND, crossbar],
                   until=lambda: self.node.state == maze_solver.TURNING)
        self.assertIn({'type': 'BLOCKED', **branch}, self.reports)
        self.assertIsNone(self.node.active_team_branch)

    def test_wheels_past_centre_still_find_side_branch(self):
        def overshoot():
            if self.node.junctions:
                return True
            if (self.node.state == maze_solver.CENTERING
                    and not getattr(self, 'shifted', False)):
                x, y = self.node.center_target
                self.node.center_target = (x + 0.05, y)
                self.shifted = True
            return False
        self.drive([INBOUND, STRAIGHT, LEFT], until=overshoot)
        self.assertTrue(self.shifted)
        self.assertTrue(self.node.junctions[-1]['left_open'])

    def test_solo_robot_takes_measured_side_branch(self):
        self.drive([INBOUND, STRAIGHT, RIGHT],
                   until=lambda: self.node.state == maze_solver.FOLLOW
                   and self.node.pose[1] < -0.2)
        self.assertTrue(self.node.junctions[-1]['right_open'])
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            self.node.pose[2], -math.pi / 2), delta=0.3)

    def test_yield_while_centring_drops_the_scan(self):
        self.use_team()
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.CENTERING)
        self.node.team_peers = {'mbot0': {
            'x': 0.9, 'y': 0.0, 'heading': math.pi, 'state': 'FOLLOW',
            'route_order': 0}}
        self.node._begin_yield('mbot0')
        self.assertFalse(self.node.scan_pending)
        self.assertIsNone(self.node.outer_hit_position)

    def test_return_request_uses_measured_headings(self):
        self.use_team()
        self.node.junctions = [{
            'id': 1, 'position': (0.0, 0.0), 'world_position': (0.0, 0.0),
            'heading': 0.0, 'world_heading': 0.0, 'left_open': True,
            'right_open': False, 'straight_open': True,
            'exit_headings': {'left': 1.40, 'straight': 0.05}}]
        self.node._update_pose(0.3, 0.0, math.pi)
        self.node._request_team_branch(True, False, True, (0.0, 0.0))
        headings = sorted(round(c['heading'], 2)
                          for c in self.branch_requests()[-1]['choices']
                          if not c['fallback'])
        self.assertEqual([0.05, 1.40], headings)

    def test_returning_from_a_side_branch_reaches_the_actual_junction_plane(self):
        self.node.junctions = [{'position': (0.0, 0.0), 'heading': 0.0}]
        offset = maze_solver.RGB_FRONT_OFFSET_M
        self.node._update_pose(0.0, offset + 0.10, -math.pi / 2)
        self.assertFalse(self.node._return_reached_junction())
        self.node._update_pose(0.0, offset, -math.pi / 2)
        self.assertTrue(self.node._return_reached_junction())

    def test_team_exit_heading_survives_centering_in_a_rotated_odom_frame(self):
        self.use_team()
        self.node.use_ground_truth = False
        self.node.odom_origin = (0.0, 0.0, 0.0)
        self.node.spawn_pose = (0.0, 0.0, math.pi / 2)
        for approach, exit_heading, name in (
                (0.0, math.pi / 2, 'straight'),
                (0.0, math.pi, 'left'),
                (math.pi, math.pi, 'right'),
                (math.pi, math.pi / 2, 'back')):
            with self.subTest(approach=approach, branch=name):
                self.node._update_pose(0.0, 0.0, approach)
                self.node.team_choice = {
                    'choice': name, 'heading': exit_heading, 'direction': 0,
                    'junction_id': 7, 'request_id': 'route',
                    'junction_x': 0.0, 'junction_y': 0.0,
                }
                self.assertTrue(self.node._apply_team_choice())
                # Centering can change yaw after the branch was selected.
                self.node._update_pose(0.0, 0.0, approach + 0.15)
                self.node._leave_junction_center()
                world_target = self.node.turn_target + math.pi / 2
                self.assertAlmostEqual(0.0, maze_solver.angle_difference(
                    exit_heading, world_target))

    def test_corner_while_returning_keeps_returning(self):
        self.node.returning = True
        self.drive([INBOUND, LEFT], state=maze_solver.RETURNING,
                   until=lambda: self.node.state == maze_solver.RETURNING
                   and self.node.pose[1] > 0.2)
        self.assertTrue(self.node.returning)

    def test_junction_met_while_returning_is_asked_like_the_way_out(self):
        # Returning from a dead end (behind, -x) and meeting a T: with a team
        # it is asked about as seen now, not as this robot once passed it.
        self.use_team()
        self.node.returning = True
        self.drive([INBOUND, STRAIGHT, LEFT], state=maze_solver.RETURNING,
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        self.assertFalse(self.node.returning)
        choices = self.branch_requests()[-1]['choices']
        self.assertEqual(['straight', 'left', 'back'], [c['name'] for c in choices])
        # Axle stops up to 2 cm short of the hit point, so the arm is seen
        # nearer 75° than 90°; the team still files it under the 90° sector.
        self.assertAlmostEqual(math.pi / 2, choices[1]['heading'], delta=0.35)
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            choices[2]['heading'], math.pi), delta=0.1)

    def test_return_with_a_team_ignores_its_own_junction_list(self):
        # This robot's list says nothing is open at x=0.5 (stale or wrong);
        # the team map knows west, east and north arms there.
        self.use_team()
        self.team_node('JUNCTION', math.pi, 0.0, math.pi / 2)
        self.node.junctions = [{
            'id': 1, 'position': (0.5, 0.0), 'world_position': (0.5, 0.0),
            'heading': math.pi, 'world_heading': math.pi,
            'left_open': False, 'right_open': False, 'straight_open': False}]
        self.node.returning = True
        self.drive([INBOUND, STRAIGHT, LEFT], state=maze_solver.RETURNING,
                   until=lambda: self.node.state in (
                       maze_solver.JUNCTION_PAUSE, maze_solver.TURNING))
        self.assertLess(self.scan_rotation, 0.1)  # known to the team: no sweep
        names = {c['name'] for c in self.branch_requests()[-1]['choices']}
        self.assertEqual({'straight', 'left', 'back'}, names)

    def test_solo_return_still_uses_its_own_junction_list(self):
        # No team: the robot alone backtracks by its own list (Trémaux).
        self.node.returning = True
        self.drive([INBOUND, STRAIGHT, LEFT], state=maze_solver.RETURNING,
                   until=lambda: self.node.state == maze_solver.TURNING
                   and self.node.turn_kind == 'BRANCH')
        node = self.node.junctions[-1]
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            node['heading'], math.pi), delta=0.1)  # stored as the outward pass

    def test_return_pivots_where_the_scan_pivoted(self):
        self.node.driveover_junctions = False  # the sweep pivot itself
        # Outward straight into a walled dead end, back, then into the left arm.
        saved = (maze_solver.REVERSE_SECONDS, maze_solver.JUNCTION_PAUSE_SECONDS)
        maze_solver.REVERSE_SECONDS = maze_solver.JUNCTION_PAUSE_SECONDS = 0.0
        self.addCleanup(setattr, maze_solver, 'REVERSE_SECONDS', saved[0])
        self.addCleanup(setattr, maze_solver, 'JUNCTION_PAUSE_SECONDS', saved[1])
        self.node.junction_choice = 'straight_first'
        pivots = {}

        def watch():
            node = self.node
            x, y, yaw = node.pose
            node.ultrasonic.distance_m = (
                1.23 - (x + 0.05) if abs(maze_solver.angle_difference(yaw, 0.0))
                < 0.3 and x > 0.3 else None)
            if node.state == maze_solver.JUNCTION_SCAN and 'scan' not in pivots:
                pivots['scan'] = node._axle_point(node.pose)
            if (node.state == maze_solver.TURNING and node.turn_kind == 'BRANCH'
                    and node.returning):
                pivots['return'] = node._axle_point(node.pose)
                return True
            return False
        self.drive([INBOUND, (0.5, 0.0, 1.2, 0.0), LEFT], until=watch)
        self.assertLessEqual(math.dist(pivots['scan'], pivots['return']),
                             maze_solver.CENTER_TOLERANCE_M)

    def test_yield_while_centring_keeps_current_branch(self):
        self.use_team()
        branch = {'junction_id': 3, 'direction': 0, 'choice': 'straight',
                  'request_id': 'r1', 'previous_route_order': None}
        self.node.active_team_branch = dict(branch)
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.CENTERING)
        self.node.team_peers = {'mbot0': {
            'x': 0.9, 'y': 0.0, 'heading': math.pi, 'state': 'FOLLOW',
            'route_order': 0}}
        self.node._begin_yield('mbot0')
        self.assertNotIn('CANCEL_BRANCH', [r.get('type') for r in self.reports])
        self.assertEqual(branch, self.node.active_team_branch)

    def test_yield_while_centring_resumes_before_the_side_arm(self):
        # Yield begins once the sensors are already well past the side arm.
        self.use_team()
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.CENTERING
                   and self.node.pose[0] > 0.47)
        self.node.team_peers = {'mbot0': {
            'x': 0.9, 'y': 0.0, 'heading': math.pi, 'state': 'FOLLOW',
            'route_order': 0}}
        self.node._begin_yield('mbot0')
        # YIELD_RESUME ends with base_link 6 cm short of its target.
        sensor_x = (self.node.yield_resume_target[0] - 0.06 +
                    maze_solver.RGB_FRONT_OFFSET_M)
        self.assertLess(sensor_x, 0.5 - 0.02)  # arm still ahead: hit again

    def peer(self, x, heading, state):
        self.node.team_peers = {'mbot0': {
            'x': x, 'y': 0.0, 'heading': heading, 'state': state,
            'route_order': 0}}

    def test_scanning_peer_is_not_taken_for_head_on(self):
        # A robot sweeping to +-130 deg at a junction ahead is not coming back.
        self.use_team()
        self.peer(0.6, math.radians(130), maze_solver.JUNCTION_SCAN)
        self.assertIsNone(self.node._head_on_peer())
        self.peer(0.6, math.pi, maze_solver.RETURNING)
        self.assertIsNotNone(self.node._head_on_peer())

    def test_teammate_on_parallel_line_is_not_head_on(self):
        # run_p8: mbot2 halfway down an arm turned back for mbot1 on the line
        # 0.40 m beside it, so that arm was never explored.
        self.use_team()
        self.node.team_peers = {'mbot0': {
            'x': 0.8, 'y': 0.30, 'heading': math.pi, 'state': maze_solver.FOLLOW,
            'route_order': 0}}
        self.assertIsNone(self.node._head_on_peer())
        self.node.team_peers['mbot0']['x'] = -0.3  # nor a tail that blocks a turn
        self.node.team_peers['mbot0']['heading'] = 0.0
        self.assertFalse(self.node._peer_behind_close())

    def test_head_on_still_seen_while_squaring_up_after_a_turn(self):
        # 14 deg off our own line: the teammate's heading shows it is on it.
        self.use_team()
        self.node._update_pose(0.0, 0.0, 0.25)
        self.node.team_peers = {'mbot0': {
            'x': 1.0, 'y': 0.0, 'heading': math.pi, 'state': maze_solver.FOLLOW,
            'route_order': 0}}
        self.assertEqual('mbot0', self.node._head_on_peer()[0])

    def test_peer_waiting_at_junction_after_scan_is_not_head_on(self):
        # The sweep ends at -130 deg; the robot then waits there for the team.
        self.use_team()
        for state in (maze_solver.JUNCTION_PAUSE, maze_solver.CENTERING):
            self.peer(0.6, math.radians(-130), state)
            self.assertIsNone(self.node._head_on_peer(), state)

    def test_waits_behind_scanning_peer_instead_of_yielding(self):
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.node.ultrasonic.distance_m = 0.2
        for _ in range(20):
            self.peer(self.node.pose[0] + 0.3, math.radians(130),
                      maze_solver.JUNCTION_SCAN)
            self.robot.tick()
            self.assertNotEqual(maze_solver.YIELDING, self.node.state)
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)

    def test_yield_stops_at_the_end_of_the_line(self):
        # Last robot in the start queue: the line ends just behind it.
        self.use_team()
        self.robot = FloorHarness(self.node, [(-0.10, 0.0, 1.0, 0.0)], self.clock)
        self.peer(0.6, math.pi, maze_solver.RETURNING)
        self.node._begin_yield('mbot0')
        for _ in range(100):
            # The returning robot keeps pressing in, so the yield never clears.
            self.peer(self.node.pose[0] + 0.5, math.pi, maze_solver.RETURNING)
            before = self.node.pose[2]
            self.robot.tick()
            self.assertLess(abs(maze_solver.angle_difference(
                self.node.pose[2], before)), 0.05)  # no spinning on the spot
            # Black maze: stop as soon as the RGB row leaves the line end.
            self.assertGreater(self.node._sensor_position()[0],
                               -0.10 - HALF_LINE - 0.03)
        self.assertEqual(maze_solver.YIELDING, self.node.state)
        # Black maze: stop as soon as the RGB row leaves the line end.
        sensor_x = self.node._sensor_position()[0]
        self.assertGreater(sensor_x, -0.10 - HALF_LINE - 0.02)
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        # The returning robot turns off; this one drives back without a search.
        for _ in range(200):
            self.peer(self.node.pose[0] - 1.0, math.pi, maze_solver.FOLLOW)
            self.robot.tick()
            self.assertNotEqual(maze_solver.LINE_LOST, self.node.state)
            if self.node.state == maze_solver.FOLLOW:
                break
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def test_waits_behind_peer_aligning_after_its_turn(self):
        # The leader has just turned out of a junction and is squaring up on
        # its new line; it is driving away, so the follower only waits.
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.node.ultrasonic.distance_m = 0.2
        for _ in range(20):
            self.peer(self.node.pose[0] + 0.35, -0.1, maze_solver.ALIGN_LINE)
            self.robot.tick()
            self.assertNotEqual(maze_solver.YIELDING, self.node.state)
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)

    def test_resume_drives_back_onto_line_from_just_past_its_end(self):
        # A yield left the RGB row 6 cm past the start of the line.
        self.use_team()
        self.robot = FloorHarness(self.node, [(-0.10, 0.0, 1.0, 0.0)], self.clock)
        self.node._update_pose(0.2, 0.0, 0.0)
        self.peer(0.8, math.pi, maze_solver.RETURNING)
        self.node._begin_yield('mbot0')
        self.node._update_pose(-0.16 - maze_solver.RGB_FRONT_OFFSET_M, 0.0, 0.0)
        self.robot.read_floor()
        self.node.last_path_color_distance = self.node.distance_total - 0.06
        for _ in range(200):
            self.peer(self.node.pose[0] - 1.0, math.pi, maze_solver.FOLLOW)
            self.robot.tick()
            self.assertNotEqual(maze_solver.LINE_LOST, self.node.state)
            if self.node.state == maze_solver.FOLLOW:
                break
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def wait_at_junction_facing(self, heading):
        # Scan finished: the robot waits for the team, still turned to where
        # the sweep stopped, which is not the way it will drive.
        self.use_team()
        self.robot = FloorHarness(self.node, [INBOUND, STRAIGHT, LEFT], self.clock)
        self.node._update_pose(0.5, 0.0, heading)
        self.node.junctions = [{
            'id': 1, 'position': (0.5, 0.0), 'world_position': (0.5, 0.0),
            'heading': 0.0, 'world_heading': 0.0, 'left_open': True,
            'right_open': False, 'straight_open': True}]
        self.node._change_state(maze_solver.JUNCTION_PAUSE)

    def test_waiting_at_junction_does_not_yield_along_scan_heading(self):
        heading = math.radians(-130)
        self.wait_at_junction_facing(heading)
        # A peer on another line happens to lie along the leftover heading.
        self.node.team_peers = {'mbot0': {
            'x': 0.5 + 0.6 * math.cos(heading), 'y': 0.6 * math.sin(heading),
            'heading': heading + math.pi, 'state': maze_solver.FOLLOW,
            'route_order': 0}}
        self.robot.tick()
        self.assertNotEqual(maze_solver.YIELDING, self.node.state)

    def test_waiting_at_junction_turns_away_despite_ultrasonic(self):
        self.wait_at_junction_facing(math.radians(-130))
        self.node.ultrasonic.distance_m = 0.2  # a robot parked on another line
        self.node.team_choice = {
            'choice': 'left', 'junction_id': 1, 'direction': 1,
            'request_id': 'r1', 'junction_x': 0.5, 'junction_y': 0.0,
            'heading': math.pi / 2}
        self.clock[0] += maze_solver.JUNCTION_PAUSE_SECONDS + 0.1
        self.robot.tick()
        self.assertEqual(maze_solver.TURNING, self.node.state)

    def test_line_end_without_wall_turns_back_and_reports_blocked(self):
        # The branch just stops: no wall for the ultrasonic, no crossbar.
        self.use_team()
        branch = {'junction_id': 3, 'direction': 0, 'choice': 'straight',
                  'request_id': 'r1', 'previous_route_order': None}
        self.node.active_team_branch = dict(branch)
        self.drive([INBOUND],
                   until=lambda: self.node.state == maze_solver.RETURNING)
        self.assertTrue(self.node.returning)
        self.assertIn({'type': 'BLOCKED', **branch}, self.reports)
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            self.node.pose[2], math.pi), delta=0.3)

    def test_drift_off_the_line_finds_it_again_without_turning_back(self):
        # The line runs 6 cm to the left: every sensor misses it at once.
        self.robot = FloorHarness(self.node, [(-1.0, 0.06, 1.0, 0.06)], self.clock)
        self.node.last_centered_pose = self.node.pose
        self.node._change_state(maze_solver.FOLLOW)
        for _ in range(300):
            self.robot.tick()
            self.assertNotEqual('UTURN', self.node.turn_kind)
            if (self.node.state == maze_solver.FOLLOW
                    and self.node.pose[0] > 0.4):
                break
        self.assertEqual(maze_solver.FOLLOW, self.node.state)
        self.assertEqual([], self.node.junctions)

    def test_yield_right_after_a_turn_still_backs_along_the_line(self):
        # The yield starts before the RGB row has settled back on the line
        # (e.g. mid branch capture); that is not the end of the line.
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._update_pose(0.5, 0.0, 0.0)
        self.node.last_path_color_distance = self.node.distance_total - 0.05
        self.node.sensors.black = [False] * 4
        start_x = self.node.pose[0]
        for _ in range(40):
            self.peer(self.node.pose[0] + 0.5, math.pi, maze_solver.RETURNING)
            if self.node.state != maze_solver.YIELDING:
                self.node._begin_yield('mbot0')
            self.robot.tick()
        self.assertLess(self.node.pose[0], start_x - 0.15)

    def node_reports(self, kind):
        return [r for r in self.reports
                if r.get('type') == 'NODE' and r.get('kind') == kind]

    def test_new_corner_is_reported(self):
        self.use_team()
        self.drive([INBOUND, LEFT], until=self.back_on_line_after(y_min=0.2))
        corners = self.node_reports('CORNER')
        self.assertEqual(1, len(corners))
        self.assertAlmostEqual(math.pi / 2, corners[0]['exit_heading'], delta=0.35)
        self.assertAlmostEqual(0.0, corners[0]['approach_heading'], delta=0.1)
        self.assertAlmostEqual(0.5, corners[0]['x'], delta=0.03)

    def test_corner_seen_as_two_close_exits_is_a_corner_not_asked(self):
        # MapSwarm1 p42 J52: the hits of one arm fell into the straight bin
        # (35 deg) and the left bin (57 deg). Two exits made the robot ask
        # the team and the corner became a junction for every later robot.
        self.use_team()
        self.drive([INBOUND, LEFT],
                   until=lambda: self.node.state == maze_solver.JUNCTION_SCAN)
        self.node.scan_phases = []
        self.node.scan_hits = {'straight': [math.radians(30), math.radians(40)],
                               'left': [math.radians(52), math.radians(62)],
                               'right': []}
        self.node._finish_junction_scan()
        self.assertEqual([], self.branch_requests())
        corners = self.node_reports('CORNER')
        self.assertEqual(1, len(corners))
        self.assertAlmostEqual(math.radians(57), maze_solver.angle_difference(
            corners[0]['exit_heading'], corners[0]['approach_heading']), delta=0.05)

    def test_real_straight_and_side_exits_are_not_merged(self):
        merge = maze_solver.MazeSolver._merge_twin_exits
        exits = {'straight': math.radians(3), 'left': math.radians(80)}
        self.assertEqual(exits, merge(exits, 0.0))
        self.assertEqual({'right': math.radians(-60)},
                         merge({'straight': math.radians(-35),
                                'right': math.radians(-60)}, 0.0))

    def test_false_trigger_is_not_reported(self):
        self.node.driveover_junctions = False  # a speck fools a drive-over
        self.use_team()
        speck = (0.5, 0.025, 0.5, 0.035)
        self.drive([INBOUND, STRAIGHT, speck],
                   until=self.back_on_line_after(x_min=0.75))
        self.assertEqual([], self.node_reports('CORNER'))

    def test_line_end_reports_dead_end(self):
        self.use_team()
        self.drive([INBOUND],
                   until=lambda: self.node.state == maze_solver.RETURNING)
        dead = self.node_reports('DEAD_END')
        self.assertEqual(1, len(dead))
        self.assertAlmostEqual(0.0, dead[0]['approach_heading'], delta=0.1)

    def test_last_robot_in_the_start_queue_reaches_the_line(self):
        # Map2 run_p24: mbot5's sensors had 1.04 m of start plate before black.
        self.robot = FloorHarness(self.node, [(1.125, 0.0, 2.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.SEARCH)
        for _ in range(150):
            if self.node.state != maze_solver.SEARCH:
                break
            self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def test_leaving_start_box_reports_start(self):
        self.use_team()
        self.drive([INBOUND], state=maze_solver.SEARCH,
                   until=lambda: self.node.state == maze_solver.FOLLOW)
        start = self.node_reports('START')
        self.assertEqual(1, len(start))
        self.assertAlmostEqual(0.0, start[0]['heading'], delta=0.1)

    def team_node(self, kind, *headings):
        self.node.team_nodes = [{
            'id': 7, 'kind': kind, 'x': 0.5, 'y': 0.0,
            'branches': {str(round(h / (math.pi / 2)) % 4): {
                'status': 'OPEN', 'heading': h, 'leads_to': None}
                for h in headings}}]

    def test_known_junction_is_not_scanned(self):
        self.use_team()
        self.team_node('JUNCTION', math.pi, 0.0, math.pi / 2)
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        self.assertLess(self.scan_rotation, 0.1)
        names = {c['name'] for c in self.branch_requests()[-1]['choices']}
        self.assertEqual({'straight', 'left', 'back'}, names)

    def test_known_junction_from_other_side_offers_other_branches(self):
        # Same junction, now reached down its north arm (heading south).
        self.use_team()
        self.team_node('JUNCTION', math.pi, 0.0, math.pi / 2)
        self.node._update_pose(0.5, 0.7, -math.pi / 2)
        self.drive([(0.5, 1.2, 0.5, 0.0), (-1.0, 0.0, 1.0, 0.0)],
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        self.assertLess(self.scan_rotation, 0.1)
        choices = {c['name']: c['heading']
                   for c in self.branch_requests()[-1]['choices']}
        self.assertEqual({'left', 'right', 'back'}, set(choices))
        self.assertAlmostEqual(0.0, choices['left'], delta=0.05)

    def test_known_corner_turns_without_scan(self):
        self.use_team()
        self.team_node('CORNER', math.pi, math.pi / 2)
        self.drive([INBOUND, LEFT], until=self.back_on_line_after(y_min=0.2))
        self.assertLess(self.scan_rotation, 0.1)
        self.assertEqual(1, len(self.node_reports('CORNER')))
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            self.node.pose[2], math.pi / 2), delta=0.3)

    def test_known_corner_with_a_line_straight_on_is_scanned_and_asked(self):
        # Map1_Walled p36: J104 went into the map as a corner (W, N) but the
        # line also runs straight on. The inner sensors see it: ask the team.
        self.use_team()
        self.team_node('CORNER', math.pi, math.pi / 2)
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        names = {c['name'] for c in self.branch_requests()[-1]['choices']}
        self.assertEqual({'straight', 'left', 'back'}, names)

    def test_known_corner_with_a_clear_arm_on_the_other_side_turns_there(self):
        # The map says the corner turns left (N); the floor turns right (S).
        self.use_team()
        self.team_node('CORNER', math.pi, math.pi / 2)
        self.drive([INBOUND, RIGHT],
                   until=lambda: self.node.state == maze_solver.FOLLOW
                   and self.node.pose[1] < -0.2)
        corners = self.node_reports('CORNER')
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            corners[-1]['exit_heading'], -math.pi / 2), delta=0.3)

    def test_stale_team_map_scans(self):
        self.node.driveover_junctions = False  # the sweep itself
        self.use_team()
        self.team_node('JUNCTION', math.pi, 0.0, math.pi / 2)
        self.drive([INBOUND, STRAIGHT, LEFT], team_state_age=2.0,
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        self.assertGreater(self.scan_rotation, 1.0)

    # Phase 3 shadow mode: what a drive-over would decide, next to the sweep.

    def test_driveover_guess_matches_scan_at_t_junction(self):
        self.node.driveover_junctions = False  # shadow mode: sweep and compare
        self.drive([INBOUND, STRAIGHT, LEFT], until=lambda: bool(self.node.junctions))
        record = self.node.last_driveover
        self.assertEqual({'left', 'straight'}, record['guess'])
        self.assertEqual({'left', 'straight'}, record['scan'])
        self.assertTrue(record['agree'])
        self.assertGreater(record['frames']['left'][0], 0)  # strong evidence
        self.assertEqual([0, 0], record['frames']['right'])

    def test_driveover_guess_matches_scan_at_l_corner(self):
        self.drive([INBOUND, LEFT], until=self.back_on_line_after(y_min=0.2))
        record = self.node.last_driveover
        self.assertEqual({'left'}, record['guess'])
        self.assertTrue(record['agree'])

    def test_driveover_guess_is_fooled_by_a_speck(self):
        self.node.driveover_junctions = False  # shadow mode: sweep and compare
        # Known limit: one frame cannot tell a speck from an arm. The sweep
        # still decides; the record shows the disagreement for measuring.
        speck = (0.5, 0.025, 0.5, 0.035)
        self.drive([INBOUND, STRAIGHT, speck], until=self.back_on_line_after(x_min=0.75))
        record = self.node.last_driveover
        self.assertEqual({'left', 'straight'}, record['guess'])
        self.assertEqual({'straight'}, record['scan'])
        self.assertFalse(record['agree'])

    def test_no_driveover_record_without_a_sweep(self):
        self.use_team()
        self.team_node('CORNER', math.pi, math.pi / 2)
        self.drive([INBOUND, LEFT], until=self.back_on_line_after(y_min=0.2))
        self.assertIsNone(self.node.last_driveover)

    def test_no_driveover_record_at_a_line_end(self):
        self.drive([INBOUND], until=lambda: self.node.state == maze_solver.RETURNING)
        self.assertIsNone(self.node.last_driveover)

    # Phase 3: drive-over instead of the sweep where the evidence is clear.

    def test_t_junction_with_straight_arm_is_not_swept(self):
        self.use_team()
        self.drive([INBOUND, STRAIGHT, LEFT],
                   until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        self.assertLess(self.scan_rotation, 0.1)
        choices = {c['name']: c['heading'] for c in self.branch_requests()[-1]['choices']}
        self.assertEqual({'straight', 'left', 'back'}, set(choices))
        self.assertAlmostEqual(math.pi / 2, choices['left'], delta=0.1)
        self.assertIsNone(self.node.last_driveover['scan'])  # decided without a sweep

    def test_cross_with_straight_arm_is_not_swept(self):
        self.drive([INBOUND, STRAIGHT, LEFT, RIGHT], until=lambda: bool(self.node.junctions))
        node = self.node.junctions[-1]
        self.assertTrue(node['left_open'] and node['right_open'] and node['straight_open'])
        self.assertLess(self.scan_rotation, 0.1)

    def test_corner_sweep_stops_at_the_arm(self):
        # Old sweep: out to 130 deg, then back about 40 deg to the arm.
        self.drive([INBOUND, LEFT], until=self.back_on_line_after(y_min=0.2))
        self.assertLess(self.scan_rotation, math.radians(110))
        self.assertEqual({'left'}, self.node.last_driveover['scan'])
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            self.node.pose[2], math.pi / 2), delta=0.3)

    def test_t_from_the_stem_is_still_swept(self):
        # Left and right but no straight looks like a line end with a crossbar.
        self.drive([INBOUND, LEFT, RIGHT], until=lambda: bool(self.node.junctions))
        self.assertGreater(self.scan_rotation, math.radians(360))

    def test_driveover_can_be_turned_off(self):
        self.node.driveover_junctions = False
        self.drive([INBOUND, STRAIGHT, LEFT], until=lambda: bool(self.node.junctions))
        self.assertGreater(self.scan_rotation, math.radians(120))

    # ALIGN_LINE: a 1.8 cm line never has both inner sensors (at +-1 cm) on
    # black at once. One inner sensor is not enough, even right after a turn:
    # leaving early sent 3-robot MapLoop1 runs off the line and into false
    # junction scans far more often (15-39 per run against 0-1).

    def follow_speed(self, black):
        from geometry_msgs.msg import Twist
        self.node._change_state(maze_solver.FOLLOW)
        self.node.sensors.black = list(black)
        cmd = Twist()
        self.node._follow_line(cmd, maze_solver.FORWARD_SPEED)
        return cmd.linear.x

    def test_off_centre_slows_to_correction_speed(self):
        # 0.35 m/s with one inner sensor on black lost the line in 3-robot runs.
        self.assertAlmostEqual(maze_solver.FORWARD_SPEED,
                               self.follow_speed([False, True, True, False]))
        for black in ([False, True, False, False], [False, False, True, False],
                      [True, True, False, False], [False, False, True, True]):
            self.assertAlmostEqual(0.18, self.follow_speed(black))

    def route_left_turn(self, early_hit=False):
        """Drive the planned left turn at node J7 (0.5, 0); record states and axle."""
        self.use_team()
        self.node.use_ground_truth = True
        self.node._update_pose(0.30 if early_hit else 0.0, 0.0, 0.0)
        self.node.route_steps = [{'node': 7, 'x': 0.5, 'y': 0.0,
                                  'heading': math.pi / 2, 'exit_dir': 1}]
        self.node.goal_route_active = True
        early, trace = [], []

        def done():
            if early_hit and not early:  # sensor at x=0.385, the corner line is at 0.5
                early.append(True)
                self.node.outer_hit_position = self.node._sensor_position()
                self.node.outer_hit_world = self.node._sensor_position()
                self.node.outer_hit_sides = {'left'}
            trace.append((self.node.state, self.node._axle_point(self.node.pose),
                          self.robot.sent[-1].linear.x if self.robot.sent else 0.0))
            return (self.node.state == maze_solver.FOLLOW
                    and self.node.pose[1] > 0.25)
        self.drive([INBOUND, LEFT], until=done)
        return trace

    def test_route_turn_is_one_arc_onto_the_new_line(self):
        # p34-p38: after the goals were found, stop-pivot-creep turns took
        # 2.5-3.5 s each, about half the time to the goal.
        trace = self.route_left_turn()
        states = [state for state, _, _ in trace]
        self.assertIn(maze_solver.ROUTE_ARC, states)
        for slow in (maze_solver.CENTERING, maze_solver.TURNING,
                     maze_solver.BRANCH_CAPTURE, maze_solver.LINE_LOST):
            self.assertNotIn(slow, states)
        arc = [i for i, (state, _, _) in enumerate(trace) if state == maze_solver.ROUTE_ARC]
        # Never stops on the way round.
        self.assertTrue(all(trace[i][2] > 0.05 for i in arc))
        # Ends on the new arm (x = 0.5), not beside it.
        self.assertAlmostEqual(0.5, trace[-1][1][0], delta=0.03)
        self.assertEqual(7, next(r for r in self.reports
                                 if r.get('type') == 'ROUTE_STEP')['node'])

    def test_route_slows_down_before_a_planned_turn_only(self):
        trace = self.route_left_turn()
        first_arc = next(i for i, (state, _, _) in enumerate(trace)
                         if state == maze_solver.ROUTE_ARC)
        x_before = [(axle[0], speed) for state, axle, speed in trace[:first_arc]
                    if state == maze_solver.FOLLOW]
        self.assertTrue(all(speed <= ROUTE_TURN_APPROACH_SPEED + 1e-6
                            for x, speed in x_before if x > 0.5 - 0.30))

    def test_route_turn_after_an_early_hit_drives_on_then_arcs_round_the_node(self):
        # MapLoop1: a wobble touched an outer sensor ~11 cm before a planned
        # corner; turning on that hit left the robot beside the new arm.
        trace = self.route_left_turn(early_hit=True)
        states = [state for state, _, _ in trace]
        self.assertIn(maze_solver.ROUTE_ARC, states)
        self.assertNotIn(maze_solver.LINE_LOST, states)
        self.assertAlmostEqual(0.5, trace[-1][1][0], delta=0.03)

    def test_route_turn_hit_too_late_for_an_arc_pivots_on_the_node(self):
        self.use_team()
        self.node.use_ground_truth = True
        self.node._update_pose(0.46, 0.0, 0.0)  # axle 5.5 cm short of the node
        self.node.route_steps = [{'node': 7, 'x': 0.5, 'y': 0.0,
                                  'heading': math.pi / 2, 'exit_dir': 1}]
        self.node.goal_route_active = True
        self.node._change_state(maze_solver.FOLLOW)
        self.node.outer_hit_position = self.node._sensor_position()
        self.node.outer_hit_world = self.node._sensor_position()
        self.node.outer_hit_sides = {'left'}
        self.assertEqual('turn', self.node._arrive_with_route_step())
        self.assertEqual(maze_solver.CENTERING, self.node.state)

    def test_skew_after_a_planned_turn_is_not_another_junction(self):
        # MapLoop1, 3 robots: the escape distance set at the hit was used up
        # by centring (~10 cm) and the pivot, so leaving the corner still
        # skewed, the outer sensor touched the new arm's own line 3-9 cm out
        # and the robot stopped to sweep a junction that is not there.
        self.use_team()
        self.node.use_ground_truth = True
        self.node.route_steps = [{'node': 7, 'x': 0.5, 'y': 0.0,
                                  'heading': math.pi / 2, 'exit_dir': 1}]
        self.node.goal_route_active = True
        kicked, after_turn = [], []

        def done():
            x, y, yaw = self.node.pose
            turned = abs(maze_solver.angle_difference(yaw, math.pi / 2)) < 0.4
            if turned and self.node.state == maze_solver.FOLLOW and not kicked:
                kicked.append(True)  # just squared up: drift off the line
                self.node._update_pose(x, y, math.pi / 2 - 0.25)
            if kicked:
                after_turn.append(self.node.state)
            return kicked and self.node.state == maze_solver.FOLLOW and y > 0.35
        self.drive([INBOUND, LEFT], until=done)
        self.assertNotIn(maze_solver.JUNCTION_SCAN, after_turn)
        self.assertNotIn(maze_solver.CENTERING, after_turn)

    def test_route_crosses_an_unplanned_junction_when_next_node_is_ahead(self):
        # MapLoop1 run_p11: the team map missed J49 between J37 and J40, so a
        # robot on its goal route stopped to scan a junction the plan did
        # not list. With the next planned node straight ahead it drives on.
        self.use_team()
        self.node.use_ground_truth = True
        self.node.route_steps = [{'node': 9, 'x': 1.0, 'y': 0.0,
                                  'heading': 0.0, 'exit_dir': 0}]
        self.node.goal_route_active = True
        states = set()

        def done():
            states.add(self.node.state)
            return self.node.state == maze_solver.FOLLOW and self.node.pose[0] > 0.75
        self.drive([INBOUND, STRAIGHT, LEFT, RIGHT], until=done)
        self.assertNotIn(maze_solver.JUNCTION_SCAN, states)
        self.assertNotIn(maze_solver.CENTERING, states)
        self.assertEqual([], self.branch_requests())
        self.assertEqual(1, len(self.node.route_steps))  # J9 is still ahead

    def test_route_scans_an_unplanned_junction_when_next_node_is_aside(self):
        # The next planned node is off to the side: the line may turn here,
        # so the robot stops and decides the junction as before.
        self.use_team()
        self.node.use_ground_truth = True
        self.node.route_steps = [{'node': 9, 'x': 1.0, 'y': 0.5,
                                  'heading': 0.0, 'exit_dir': 0}]
        self.node.goal_route_active = True
        self.drive([INBOUND, STRAIGHT, LEFT, RIGHT],
                   until=lambda: self.node.state in (maze_solver.JUNCTION_SCAN,
                                                     maze_solver.CENTERING,
                                                     maze_solver.JUNCTION_PAUSE))

    def test_turn_back_mid_corridor_keeps_junctions_armed(self):
        self.node.distance_total = 5.0
        self.node.trigger_resume_distance = 1.0  # last junction long behind
        self.node._start_turn(math.pi, maze_solver.RETURNING, 'UTURN')
        self.node._update_pose(0.0, 0.0, math.pi)
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)
        self.assertLessEqual(self.node.trigger_resume_distance, self.node.distance_total)

    def test_arm_met_off_centre_is_still_a_junction(self):
        # Only the outer and one inner sensor on black (a 'weak' hit): still
        # a real junction, never filtered out as a wobble.
        self.node.driveover_junctions = False
        self.node._update_pose(0.5 - 0.085 - 0.05, 0.015, 0.0)
        self.drive([INBOUND, STRAIGHT, RIGHT],
                   until=lambda: bool(self.node.junctions))
        self.assertTrue(self.node.junctions[-1]['right_open'])

    def test_known_node_needs_the_robot_at_the_node(self):
        self.use_team()
        self.team_node('CORNER', math.pi, math.pi / 2)
        self.node.last_team_state_at = time.monotonic()
        self.assertIsNone(self.node._known_node((0.3, 0.0)))
        self.assertIsNotNone(self.node._known_node((0.47, 0.0)))

    def test_line_end_near_known_corner_still_sweeps(self):
        # The line ends 18 cm short of a mapped corner: a dead end here,
        # not the corner, so the robot must not turn onto the corner's exit.
        self.use_team()
        self.team_node('CORNER', math.pi, math.pi / 2)
        self.drive([(-1.0, 0.0, 0.32, 0.0)],
                   until=lambda: self.node.state == maze_solver.RETURNING)
        self.assertEqual([], self.node_reports('CORNER'))
        self.assertEqual(1, len(self.node_reports('DEAD_END')))

    def head_on_setup(self):
        self.use_team()
        self.node.head_on_hiding = True  # C4 path
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)

    def tick_with_peer_ahead(self, ticks=1):
        for _ in range(ticks):
            self.peer(self.node.pose[0] + 0.6, math.pi, maze_solver.RETURNING)
            self.robot.tick()

    def test_head_on_reports_and_stops(self):
        self.head_on_setup()
        self.tick_with_peer_ahead(3)
        heads = [r for r in self.reports if r.get('type') == 'HEAD_ON']
        self.assertEqual([{'type': 'HEAD_ON', 'peer': 'mbot0'}], heads)
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.assertNotEqual(maze_solver.YIELDING, self.node.state)

    def test_no_answer_falls_back_to_old_yield(self):
        self.head_on_setup()
        self.tick_with_peer_ahead(25)  # 2.5 s without an order
        self.assertEqual(maze_solver.YIELDING, self.node.state)

    def order(self, kind, **extra):
        self.node._on_team_order({'type': kind, 'robot': self.node.robot_id,
                                  'encounter': 1, **extra})

    def test_hold_then_go_resumes(self):
        self.head_on_setup()
        self.tick_with_peer_ahead()
        self.order('HOLD')
        self.tick_with_peer_ahead(5)
        self.assertEqual(maze_solver.HOLDING, self.node.state)
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.order('GO')
        self.node.team_peers = {}
        self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def test_hold_times_out(self):
        self.head_on_setup()
        self.order('HOLD')
        self.robot.tick()
        self.clock[0] += maze_solver.HOLD_TIMEOUT_SECONDS + 0.5
        self.robot.read_floor()  # fresh camera frames after the jump
        self.node.team_peers = {}
        self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    # Corridor y=0 from corner C(0,0) east; C turns north to junction H(0,0.5)
    # whose east arm is free to hide in and whose north arm goes on.
    CORRIDOR = (0.0, 0.0, 1.0, 0.0)
    C_TO_H = (0.0, 0.0, 0.0, 0.5)
    H_EAST = (0.0, 0.5, 0.6, 0.5)
    H_NORTH = (0.0, 0.5, 0.0, 1.1)

    def escape_setup(self):
        self.use_team()
        self.node.head_on_hiding = True  # C4 path
        self.node.team_nodes = [
            {'id': 1, 'kind': 'CORNER', 'x': 0.0, 'y': 0.0, 'branches': {
                '0': {'status': 'OPEN', 'heading': 0.0, 'leads_to': None},
                '1': {'status': 'OPEN', 'heading': math.pi / 2,
                      'leads_to': {'node': 2, 'enter_dir': 3}}}},
            {'id': 2, 'kind': 'JUNCTION', 'x': 0.0, 'y': 0.5, 'branches': {
                '3': {'status': 'OPEN', 'heading': -math.pi / 2,
                      'leads_to': {'node': 1, 'enter_dir': 1}},
                '0': {'status': 'BLOCKED', 'heading': 0.0, 'leads_to': None},
                '1': {'status': 'OPEN', 'heading': math.pi / 2, 'leads_to': None}}}]
        self.node._update_pose(0.3, 0.0, 0.0)
        self.robot = FloorHarness(
            self.node, [self.CORRIDOR, self.C_TO_H, self.H_EAST, self.H_NORTH],
            self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.robot.tick()
        self.order('YIELD', route=[
            {'node': 1, 'exit_dir': 1, 'heading': math.pi / 2},
            {'node': 2, 'exit_dir': 0, 'heading': 0.0}],
            hide_node=2, hide_dir=0, hide_heading=0.0)

    def run_until(self, done, ticks=800):
        for _ in range(ticks):
            if done():
                return
            self.robot.tick()
        self.fail(f'stuck in {self.node.state}')

    def test_yield_turns_round_follows_route_and_hides(self):
        self.escape_setup()
        self.run_until(lambda: self.node.state == maze_solver.YIELD_WAIT)
        types = [r.get('type') for r in self.reports]
        self.assertEqual(1, types.count('HIDDEN'))
        self.assertNotIn('BRANCH_REQUEST', types)
        self.assertNotIn('NODE', types)
        ax, ay = self.node._axle_point(self.node.pose)
        self.assertAlmostEqual(maze_solver.HIDE_DEPTH_M, ax, delta=0.03)
        self.assertAlmostEqual(0.5, ay, delta=0.03)

    def test_clear_backs_out_and_asks_without_hide_branch(self):
        self.escape_setup()
        self.run_until(lambda: self.node.state == maze_solver.YIELD_WAIT)
        self.order('CLEAR')
        self.run_until(lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        ax, ay = self.node._axle_point(self.node.pose)
        self.assertLess(math.hypot(ax, ay - 0.5), 0.03)
        headings = [c['heading'] for c in self.branch_requests()[-1]['choices']]
        self.assertFalse(any(abs(maze_solver.angle_difference(h, 0.0)) < 0.3
                             for h in headings))

    def turn_back_setup(self, peer_state=maze_solver.RETURNING, peer_heading=math.pi,
                        gap=0.6):
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.gap, self.peer_state, self.peer_heading = gap, peer_state, peer_heading

    def tick_turn_back(self, ticks):
        start_x = self.node.pose[0]
        for _ in range(ticks):
            self.peer(start_x + self.gap, self.peer_heading, self.peer_state)
            self.robot.tick()

    def test_centring_it_cannot_finish_is_given_up(self):
        # Map2 run_p28: mbot3 pushed toward its centring point at the field's
        # corner for 250 s without moving. After the stall time it scans
        # from where it stands.
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node.center_target = (5.0, 0.0)  # out of reach
        self.node.center_heading = self.node.pose[2]
        self.node.center_on_axle = True
        self.node.scan_pending = True
        self.node._change_state(maze_solver.CENTERING)
        self.robot.tick()
        self.assertEqual(maze_solver.CENTERING, self.node.state)
        self.node.state_start_time -= 60.0
        self.robot.tick()
        self.assertEqual(maze_solver.JUNCTION_SCAN, self.node.state)

    def test_robot_that_cannot_move_backs_off_the_wall(self):
        # Map2 run_p29: mbot1 overran a line end into a wall and sat in
        # JUNCTION_SCAN, unable to pivot, for 660 s.
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node.center_target = (5.0, 0.0)
        self.node.center_heading = self.node.pose[2]
        self.node.center_on_axle = True
        self.node.scan_pending = True
        self.node._change_state(maze_solver.CENTERING)
        stuck = (0.0, 0.0, 0.0)
        self.node._world_pose = lambda: stuck  # pushing, but going nowhere
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)
        self.node.stuck_since = (stuck, time.monotonic() - 10.0)
        self.robot.tick()
        self.assertLess(self.robot.sent[-1].linear.x, 0.0)  # reverses
        self.assertEqual(maze_solver.CENTERING, self.node.state)  # then carries on

    def test_new_quest_behind_turns_the_robot_round_at_once(self):
        self.turn_back_setup()
        self.node.team_assignment = {'junction_id': 4, 'direction': 1, 'turn_back': True}
        self.robot.tick()
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual(4, self.node.quest_turned_for)

    def test_quest_behind_waits_until_clear_of_the_junction_just_left(self):
        self.turn_back_setup()
        self.node.trigger_resume_distance = self.node.distance_total + 0.3
        self.node.team_assignment = {'junction_id': 4, 'direction': 1, 'turn_back': True}
        self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)
        self.assertIsNone(self.node.quest_turned_for)
        while self.node.distance_total < self.node.trigger_resume_distance:
            self.robot.tick()
        self.robot.tick()
        self.assertEqual(maze_solver.TURNING, self.node.state)

    def test_quest_swapped_to_another_arm_of_the_same_junction_does_not_turn_again(self):
        # MapSwarm1 run_p39 r1: mbot4 and mbot5 swapped J82/2 and J82/3 and
        # both turned round again for the same junction.
        self.turn_back_setup()
        self.node.team_assignment = {'junction_id': 4, 'direction': 1, 'turn_back': True}
        self.robot.tick()
        self.node._change_state(maze_solver.FOLLOW)
        self.node.distance_total += 5.0
        self.node.team_assignment = {'junction_id': 4, 'direction': 2, 'turn_back': True}
        self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)

    def test_new_quest_right_after_a_quest_turn_waits_for_the_next_junction(self):
        self.turn_back_setup()
        self.node.team_assignment = {'junction_id': 4, 'direction': 1, 'turn_back': True}
        self.robot.tick()
        self.node._change_state(maze_solver.FOLLOW)
        self.node.team_assignment = {'junction_id': 9, 'direction': 1, 'turn_back': True}
        self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)
        self.node.distance_total += maze_solver.QUEST_TURN_BACK_GAP_M + 0.1
        self.robot.tick()
        self.assertEqual(maze_solver.TURNING, self.node.state)

    def test_junction_answer_with_a_quest_clears_its_stale_turn_back(self):
        # run_p39 r1: mbot5 chose 'back' at J11 toward J82, then turned round
        # again on a turn_back flag worked out before that answer.
        self.turn_back_setup()
        self.node.team_assignment = {'junction_id': 82, 'direction': 2, 'turn_back': True}
        self.node._world_pose = lambda: (0.0, 0.0, 0.0)
        self.node.team_choice = {'choice': 'back', 'junction_id': 11, 'direction': 0,
                                 'request_id': 'r9', 'junction_x': 0.0, 'junction_y': 0.0,
                                 'reason': 'TOWARD_ASSIGNED'}
        self.node._team_choice_is_stale = lambda: False
        self.assertTrue(self.node._apply_team_choice())
        self.assertEqual(82, self.node.quest_turned_for)

    def test_quest_ahead_does_not_turn_the_robot(self):
        self.turn_back_setup()
        self.node.team_assignment = {'junction_id': 4, 'direction': 1, 'turn_back': False}
        for _ in range(5):
            self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)

    def test_later_robot_turns_back(self):
        self.turn_back_setup()
        branch = {'junction_id': 3, 'direction': 0, 'choice': 'straight',
                  'request_id': 'r1', 'previous_route_order': None}
        self.node.active_team_branch = dict(branch)
        start_x = self.node.pose[0]
        for _ in range(80):  # until the turn is done and it drives back
            self.peer(start_x + self.gap, self.peer_heading, self.peer_state)
            self.robot.tick()
            if self.node.state == maze_solver.RETURNING:
                break
        self.assertIn({'type': 'RELEASE_BRANCH', **branch, 'peer': 'mbot0'}, self.reports)
        self.assertNotIn('BLOCKED', [r.get('type') for r in self.reports])
        self.assertTrue(self.node.returning)
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(
            self.node.pose[2], math.pi), delta=0.3)
        self.assertFalse(any(c.linear.x < -0.01 for c in self.robot.sent))

    # Start gate: only the lead robot leaves by itself; the others wait in
    # the start box for a quest from the team (or for the goal).
    def start_setup(self, leader=None):
        self.use_team()
        self.robot = FloorHarness(self.node, [], self.clock)
        self.node._change_state(maze_solver.SEARCH)
        self.node.team_peers = {} if leader is None else {'mbot0': leader}

    def leader(self, reached):
        return {'x': 0.25, 'y': 0.0, 'heading': 0.0, 'state': maze_solver.FOLLOW,
                'route_order': 0, 'junction_reached': reached}

    def test_start_waits_for_a_quest_not_for_the_leader(self):
        self.start_setup(self.leader(False))
        for _ in range(20):
            self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.assertEqual(0.0, self.node.pose[0])
        # The leader reaching its junction is no longer enough.
        self.node.team_peers = {'mbot0': {**self.leader(True), 'x': 1.5}}
        for _ in range(5):
            self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.node.team_assignment = {'junction_id': 3, 'direction': 1}
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_robot_waiting_in_the_start_box_never_turns_round(self):
        # Map2 run_p26: mbot5, still waiting for a quest off the line, turned
        # 180 deg for mbot4 coming back head-on, then faced out of the box,
        # found no line and stood there for the rest of the run.
        self.start_setup({**self.leader(False), 'heading': math.pi,
                          'state': maze_solver.RETURNING, 'returning': True})
        for _ in range(20):
            self.robot.tick()
        self.assertFalse(self.node.start_gate_open)
        self.node._begin_turn_back('mbot0')
        for _ in range(5):
            self.robot.tick()
        self.assertEqual(maze_solver.SEARCH, self.node.state)
        self.assertEqual(0.0, self.node.pose[2])

    def test_robot_leaving_the_start_never_turns_round(self):
        # Map2 run_p27: mbot4, just out of the box looking for the line,
        # turned for mbot2 and faced the box. The box behind counts as a dead
        # end: the teammate met head-on turns instead.
        self.start_setup()
        self.robot.tick()
        self.assertEqual('leader', self.node.start_role)
        self.assertTrue(self.node.dead_end_behind)
        self.node._begin_turn_back('mbot0')
        self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)
        peer = {'x': 0.5, 'y': 0.0, 'heading': math.pi, 'state': maze_solver.FOLLOW,
                'route_order': 0}
        self.assertFalse(self.node._should_turn_back('mbot0', peer))

    def test_start_goes_with_no_robot_in_front(self):
        self.start_setup()
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)
        self.assertEqual('leader', self.node.start_role)

    def test_start_waits_once_a_teammate_is_out(self):
        # Nobody in front, but a teammate already left: not the leader.
        self.start_setup({**self.leader(False), 'x': 2.0, 'y': 1.0})
        for _ in range(5):
            self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.assertEqual('quest', self.node.start_role)

    def test_start_keeps_waiting_when_the_leader_drops_out(self):
        self.start_setup(self.leader(False))
        self.robot.tick()
        self.node.team_peers = {}
        for _ in range(5):
            self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)

    def test_start_gate_does_not_hold_a_solo_robot(self):
        self.robot = FloorHarness(self.node, [], self.clock)
        self.node._change_state(maze_solver.SEARCH)
        self.node.team_peers = {'mbot0': self.leader(False)}
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    # Clearance (ข): do not drive into a teammate just ahead, e.g. one still
    # turning off a junction where the ultrasonic beam cannot see it.
    def clearance_setup(self, peer_x, peer_y, heading, state=maze_solver.FOLLOW, order=0):
        self.turn_back_setup()
        self.node.team_route_order = 5
        self.node.team_peers = {'mbot0': {
            'x': peer_x, 'y': peer_y, 'heading': heading, 'state': state,
            'route_order': order}}

    def test_waits_for_peer_turning_off_ahead(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.17, 0.09, math.pi / 2)
        for _ in range(10):
            self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def test_branch_capture_waits_for_peer_in_the_new_direction(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.22, 0.15, math.pi / 2, state=maze_solver.TURNING)
        self.node.junctions = [{'position': (x, 0.0)}]
        self.node.branch_capture_heading = self.node.pose[2]
        self.node.branch_capture_start_distance = self.node.distance_total
        self.node._change_state(maze_solver.BRANCH_CAPTURE)
        self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.assertEqual(maze_solver.BRANCH_CAPTURE, self.node.state)
        self.node.team_peers.clear()
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_goes_once_peer_has_cleared(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.17, 0.30, math.pi / 2)
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_parked_peer_ahead_does_not_stop_clearance(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.30, 0.0, 0.0, state=maze_solver.GOAL_REACHED)
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_crossing_robots_only_the_later_one_waits(self):
        # Each sees the other ahead; mbot0 (order 0) entered first and goes.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.20, -0.20, math.pi / 2, order=0)
        self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.node.team_route_order = 0
        self.node.team_peers['mbot0']['route_order'] = 5
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_waits_for_pivoting_peer_even_with_priority(self):
        # mbot0 got its branch last (order 9) but is still turning toward us.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, math.pi, state=maze_solver.TURNING, order=9)
        self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)

    def test_centering_robots_meeting_at_a_junction_do_not_both_wait(self):
        # Seen in sim: two robots centring on one junction from two arms each
        # treated the other as pivoting and both waited for good.
        # Its nose is on our line, though: we wait until it has turned back
        # (seed7 run_p17), and go as soon as it is out of the way.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.19, -0.08, math.pi / 2,
                             state=maze_solver.CENTERING, order=9)
        self.node.team_route_order = 0  # we entered first: we go
        self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.node.team_peers['mbot0'].update(y=-0.30, heading=-math.pi / 2,
                                             state=maze_solver.RETURNING)
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_busy_peer_does_not_run_down_the_turn_back_timer(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, 0.0, state=maze_solver.JUNCTION_PAUSE)
        for _ in range(int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20):
            self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def test_peer_waiting_for_route_allows_clear_follower_to_turn_back(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, 0.0, state=maze_solver.JUNCTION_PAUSE)
        self.node.team_peers['mbot0']['route_waiting'] = True
        ticks = int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20
        for _ in range(ticks):
            self.robot.tick()
            if self.node.state == maze_solver.TURNING:
                break
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual(maze_solver.RETURNING, self.node.turn_after)

    def test_slow_peer_driving_off_round_a_corner_is_not_left_to(self):
        # Map2 run_p16: mbot2 squared up and drove slowly off round a corner,
        # still inside mbot3's box in front; after 15 s mbot3 turned back and
        # drove all the way back to the start box.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, -math.pi / 2, state=maze_solver.ALIGN_LINE)
        ticks = int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 40
        for i in range(ticks):
            self.node.team_peers['mbot0']['y'] = -0.0012 * i  # slow, still in front
            self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)
        self.assertNotIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])

    def test_right_of_way_never_drives_into_a_close_teammate(self):
        # seed7 run_p17, J19: mbot2 (route order 16) centred onto the node
        # from the east into mbot1 (22), waiting 9 cm short of it on the south
        # arm and facing it. Both stayed jammed until the round was stopped.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.08, -0.09, 1.9, state=maze_solver.CENTERING,
                             order=22)  # mbot0 sees us in front and waits
        self.node.team_peers['mbot0']['waiting_for'] = self.node.robot_id
        for _ in range(5):
            self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.assertNotEqual(maze_solver.TURNING, self.node.state)  # we have right of way

    def test_without_right_of_way_turns_back_from_a_mutual_wait(self):
        # The other half of J19: the teammate with right of way now waits for
        # us too. It is centring (which used to restart our 15 s every tick),
        # so we leave at once instead of waiting forever.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.08, 0.09, -2.0, state=maze_solver.CENTERING,
                             order=1)
        self.node.team_peers['mbot0']['waiting_for'] = self.node.robot_id
        for _ in range(5):
            self.robot.tick()
        self.assertEqual(maze_solver.TURNING, self.node.state)

    def test_stuck_peer_ahead_clearance_turns_back(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, 0.0, state=maze_solver.LINE_LOST)
        for _ in range(int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20):
            self.robot.tick()
        self.assertNotEqual(maze_solver.FOLLOW, self.node.state)

    def test_waits_longer_for_a_peer_hiding_for_us(self):
        # seed7 p48: mbot2 dodged mbot1 into an arm of J24, lost the line on
        # the turn and stood still; mbot1 turned back after the usual wait,
        # though mbot2 was making room for it. A dodger gets the long wait.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, 0.0, state=maze_solver.LINE_LOST)
        self.node.team_peers['mbot0']['dodging_for'] = self.node.robot_id
        for _ in range(int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20):
            self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)
        for _ in range(int((maze_solver.LOST_PEER_WAIT_SECONDS
                            - maze_solver.PEER_WAIT_TURN_BACK_SECONDS) * 10) + 20):
            self.robot.tick()
        self.assertNotEqual(maze_solver.FOLLOW, self.node.state)  # stuck for good

    def test_peer_hiding_for_someone_else_gets_the_usual_wait(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, 0.0, state=maze_solver.LINE_LOST)
        self.node.team_peers['mbot0']['dodging_for'] = 'mbot7'
        for _ in range(int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20):
            self.robot.tick()
        self.assertNotEqual(maze_solver.FOLLOW, self.node.state)

    def test_head_on_with_a_dodger_only_the_dodger_turns(self):
        # Both read the same dodge flag, so both agree on who gives way.
        peer = {'x': 0.5, 'y': 0.0, 'heading': math.pi, 'state': maze_solver.FOLLOW,
                'route_order': 0, 'dodging_for': self.node.robot_id}
        self.node.team_route_order = 9  # by route order we would turn
        self.assertTrue(self.node._peer_has_priority('mbot0', peer))
        self.assertFalse(self.node._should_turn_back('mbot0', peer))
        peer.update(route_order=9, dodging_for=None)
        self.node.team_route_order = 0  # by route order the peer would turn
        self.node.escape = {'local': True, 'peer': 'mbot0'}
        self.assertTrue(self.node._should_turn_back('mbot0', peer))

    def test_returning_robot_waits_instead_of_turning_back(self):
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, 0.0, state=maze_solver.LINE_LOST)
        self.node.returning = True
        self.node._change_state(maze_solver.RETURNING)
        for _ in range(int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20):
            self.robot.tick()
        self.assertEqual(maze_solver.RETURNING, self.node.state)
        self.assertNotIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])

    # A mapped line J1(0,0)-J2(1,0) along x; the robot stops on it to scan.
    def graze_setup(self, x, frames, linked=True, team_state_age=0.0):
        self.use_team()
        self.node.team_nodes = [
            {'id': 1, 'kind': 'JUNCTION', 'x': 0.0, 'y': 0.0, 'branches': {
                '0': {'status': 'OPEN', 'heading': 0.0,
                      'leads_to': {'node': 2, 'enter_dir': 2} if linked else None}}},
            {'id': 2, 'kind': 'JUNCTION', 'x': 1.0, 'y': 0.0, 'branches': {
                '2': {'status': 'OPEN', 'heading': math.pi,
                      'leads_to': {'node': 1, 'enter_dir': 0} if linked else None}}}]
        self.node._update_pose(x - maze_solver.WHEEL_X_OFFSET_M, 0.0, 0.0)
        self.robot = FloorHarness(self.node, [(-0.5, 0.0, 1.5, 0.0)], self.clock)
        self.robot.team_state_age = team_state_age
        self.node.last_team_state_at = time.monotonic() - team_state_age
        self.node.scan_sides = {'left'}
        self.node.hit_frames = {'left': list(frames), 'right': [0, 0]}
        self.node.scan_from_line_end = False
        self.node.scan_returning = False
        self.node._change_state(maze_solver.CENTERING)
        self.node._start_junction_scan()

    def test_weak_graze_mid_known_line_keeps_following(self):
        self.graze_setup(0.5, (0, 3))
        self.assertNotEqual(maze_solver.JUNCTION_SCAN, self.node.state)
        self.run_until(lambda: self.node.state == maze_solver.FOLLOW, ticks=30)
        types = [r.get('type') for r in self.reports]
        self.assertNotIn('NODE', types)
        # Asking ahead about J2 is fine; nothing is asked about this spot.
        self.assertFalse([r for r in self.branch_requests() if r['x'] < 0.8])
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_strong_hit_mid_known_line_still_scans(self):
        self.graze_setup(0.5, (1, 3))
        self.assertEqual(maze_solver.JUNCTION_SCAN, self.node.state)

    def test_weak_graze_near_a_mapped_node_still_scans(self):
        self.graze_setup(0.87, (0, 3))
        self.assertEqual(maze_solver.JUNCTION_SCAN, self.node.state)

    def test_weak_graze_on_unmapped_line_still_scans(self):
        self.graze_setup(0.5, (0, 3), linked=False)
        self.assertEqual(maze_solver.JUNCTION_SCAN, self.node.state)

    def test_weak_graze_with_a_stale_team_map_still_scans(self):
        self.graze_setup(0.5, (0, 3), team_state_age=5.0)
        self.assertEqual(maze_solver.JUNCTION_SCAN, self.node.state)

    def test_returning_robot_leaves_a_lost_teammate_that_never_moves(self):
        # MapSwarm1 run_p31: mbot2, on its way back, waited 550 sim s behind
        # mbot1, which had lost its line; two more robots queued behind.
        x = self.node.pose[0]
        self.clearance_setup(x + 0.25, 0.0, 0.0, state=maze_solver.LINE_LOST)
        self.node.returning = True
        self.node._change_state(maze_solver.RETURNING)
        for _ in range(int(maze_solver.LOST_PEER_WAIT_SECONDS * 10) + 20):
            self.robot.tick()
            if self.node.state != maze_solver.RETURNING:
                break
        self.assertNotEqual(maze_solver.RETURNING, self.node.state)

    def test_start_goes_when_the_goal_is_known(self):
        self.start_setup({**self.leader(False), 'x': 0.6,
                          'state': maze_solver.GOAL_REACHED})
        self.robot.tick()
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.node.team_goal = {'robot': 'mbot0', 'x': 3.0, 'y': 0.0}
        self.robot.tick()
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_earlier_robot_waits(self):
        self.turn_back_setup(gap=0.3)
        self.node.team_route_order = 1  # entered first: mbot0 has order 0? no
        self.node.team_peers = {}
        self.node.ultrasonic.distance_m = 0.2
        for _ in range(20):
            self.node.team_peers = {'mbot0': {
                'x': self.node.pose[0] + 0.3, 'y': 0.0, 'heading': math.pi,
                'state': maze_solver.RETURNING, 'route_order': 5}}
            self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)
        self.assertNotIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])

    def test_lost_peer_ahead_waits(self):
        self.turn_back_setup(peer_state=maze_solver.LINE_LOST, peer_heading=0.0, gap=0.3)
        self.node.ultrasonic.distance_m = 0.2
        self.tick_turn_back(20)
        self.assertNotIn(self.node.state, (maze_solver.YIELDING, maze_solver.TURNING))
        self.assertFalse(any(c.linear.x < -0.01 for c in self.robot.sent))

    def test_returning_robot_turns_back_into_follow(self):
        self.turn_back_setup()
        # Both on their way back: the later one turns and explores on.
        self.node.returning = True
        self.node._change_state(maze_solver.RETURNING)
        start_x = self.node.pose[0]
        for _ in range(80):
            self.peer(start_x + self.gap, self.peer_heading, self.peer_state)
            self.node.team_peers['mbot0']['returning'] = True
            self.robot.tick()
            if (self.node.state == maze_solver.FOLLOW
                    and abs(maze_solver.angle_difference(self.node.pose[2], math.pi)) < 0.3):
                break
        self.assertFalse(self.node.returning)
        self.assertEqual(maze_solver.FOLLOW, self.node.state)

    def test_robot_parked_at_goal_is_not_head_on(self):
        # A teammate waiting at the goal faces any way; walk up and stop.
        self.use_team()
        self.peer(0.6, math.pi, maze_solver.GOAL_REACHED)
        self.assertIsNone(self.node._head_on_peer())

    def test_stuck_peer_ahead_makes_robot_turn_back(self):
        # The teammate ahead lost its line and never moves again.
        self.turn_back_setup(peer_state=maze_solver.LINE_LOST, peer_heading=0.0, gap=0.3)
        self.node.ultrasonic.distance_m = 0.2
        ticks = int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20
        self.tick_turn_back(ticks)
        self.assertIn(self.node.state, (maze_solver.TURNING, maze_solver.REACQUIRE,
                                        maze_solver.ALIGN_LINE, maze_solver.RETURNING))
        self.assertFalse(any(c.linear.x < -0.01 for c in self.robot.sent))

    def test_returning_robot_never_turns_back(self):
        # mbot0 has priority by order, but this robot is on its way back
        # from a dead end: the one heading into the corridor turns instead.
        self.turn_back_setup()
        self.node.returning = True
        self.node._change_state(maze_solver.RETURNING)
        self.tick_turn_back(5)
        self.assertNotIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])
        self.assertNotEqual(maze_solver.TURNING, self.node.state)

    def test_robot_turns_back_for_returning_peer_without_priority(self):
        self.turn_back_setup()
        self.node.team_route_order = 0
        for _ in range(5):
            self.node.team_peers = {'mbot0': {
                'x': self.node.pose[0] + 0.6, 'y': 0.0, 'heading': math.pi,
                'state': maze_solver.RETURNING, 'route_order': 9, 'returning': True}}
            self.robot.tick()
        self.assertIn(self.node.state, (maze_solver.TURNING,))

    def test_no_turn_back_with_teammate_close_behind(self):
        self.turn_back_setup()
        for _ in range(5):
            self.node.team_peers = {
                'mbot0': {'x': self.node.pose[0] + 0.6, 'y': 0.0, 'heading': math.pi,
                          'state': maze_solver.RETURNING, 'route_order': 0},
                'mbot9': {'x': self.node.pose[0] - 0.3, 'y': 0.0, 'heading': 0.0,
                          'state': maze_solver.FOLLOW, 'route_order': 9}}
            self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)
        self.assertTrue(self.reports[-1].get('blocked_behind', False) or any(
            r.get('blocked_behind') for r in self.reports if r.get('type') == 'POSE'))

    def test_turns_back_for_peer_blocked_behind(self):
        self.turn_back_setup()
        self.node.team_route_order = 0
        for _ in range(5):
            self.node.team_peers = {'mbot0': {
                'x': self.node.pose[0] + 0.6, 'y': 0.0, 'heading': math.pi,
                'state': maze_solver.FOLLOW, 'route_order': 9, 'blocked_behind': True}}
            self.robot.tick()
        self.assertEqual(maze_solver.TURNING, self.node.state)

    # MapLoop1, 3 robots (run_p8): mbot3 turned away from the wall of a
    # dead-end arm and met mbot1 coming in with mbot2 on its tail. mbot3 was
    # told to turn (the other had a robot behind), hit the wall, turned out,
    # met mbot1 again: for 20 minutes, with mbot1 and mbot2 waiting on it.
    def test_robot_leaving_dead_end_never_turns_back(self):
        self.turn_back_setup()
        self.node.dead_end_behind = True
        self.node.team_route_order = 9  # would lose every other rule
        for _ in range(5):
            self.node.team_peers = {'mbot0': {
                'x': self.node.pose[0] + 0.6, 'y': 0.0, 'heading': math.pi,
                'state': maze_solver.RETURNING, 'route_order': 0, 'blocked_behind': True}}
            self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)

    def test_turns_back_for_peer_leaving_dead_end(self):
        self.turn_back_setup()
        # Both on the way back and this robot has priority by order: only the
        # dead end behind the teammate decides who turns.
        self.node.returning = True
        self.node._change_state(maze_solver.RETURNING)
        self.node.team_route_order = 0
        for _ in range(5):
            self.node.team_peers = {'mbot0': {
                'x': self.node.pose[0] + 0.6, 'y': 0.0, 'heading': math.pi,
                'state': maze_solver.RETURNING, 'route_order': 9, 'returning': True,
                'dead_end_behind': True}}
            self.robot.tick()
        self.assertEqual(maze_solver.TURNING, self.node.state)

    def test_dead_end_robot_waits_instead_of_turning_back_on_timeout(self):
        self.turn_back_setup()
        self.node.dead_end_behind = True
        self.node.ultrasonic.distance_m = 0.2
        for _ in range(int(maze_solver.PEER_WAIT_TURN_BACK_SECONDS * 10) + 20):
            self.node.team_peers = {'mbot0': {
                'x': self.node.pose[0] + 0.3, 'y': 0.0, 'heading': math.pi,
                'state': maze_solver.FOLLOW, 'route_order': 0, 'blocked_behind': True}}
            self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)

    def test_blocked_robot_asks_the_one_behind_to_turn_first(self):
        self.turn_back_setup()
        for _ in range(10):
            self.node.team_peers = {
                'mbot0': {'x': self.node.pose[0] + 0.6, 'y': 0.0, 'heading': math.pi,
                          'state': maze_solver.RETURNING, 'route_order': 0,
                          'dead_end_behind': True},
                'mbot9': {'x': self.node.pose[0] - 0.3, 'y': 0.0, 'heading': 0.0,
                          'state': maze_solver.RETURNING, 'route_order': 9}}
            self.robot.tick()
        self.assertNotEqual(maze_solver.TURNING, self.node.state)
        poses = [r for r in self.reports if r.get('type') == 'POSE']
        self.assertTrue(poses[-1]['backing_out'])

    def test_turns_back_for_teammate_ahead_that_is_backing_out(self):
        # On its way back too (returning), which alone never turned it round.
        self.turn_back_setup()
        self.node.returning = True
        self.node._change_state(maze_solver.RETURNING)
        for _ in range(3):
            self.node.team_peers = {'mbot0': {
                'x': self.node.pose[0] + 0.4, 'y': 0.0, 'heading': 0.0,
                'state': maze_solver.RETURNING, 'route_order': 0, 'returning': True,
                'backing_out': True}}
            self.robot.tick()
            if self.node.state == maze_solver.TURNING:
                break
        self.assertEqual(maze_solver.TURNING, self.node.state)

    def test_teammate_ahead_backing_out_toward_us_is_not_a_reason_to_turn(self):
        # Facing us it is turning away from someone else, not waiting on us.
        self.use_team()
        self.node.team_peers = {'mbot0': {
            'x': 0.4, 'y': 0.0, 'heading': math.pi, 'state': maze_solver.RETURNING,
            'route_order': 0, 'backing_out': True}}
        self.assertIsNone(self.node._backing_out_peer_ahead())

    def test_dead_end_flag_set_at_the_wall_and_cleared_at_a_junction(self):
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.node.ultrasonic.distance_m = 0.10  # within WALL_DEAD_END_M
        self.robot.tick()
        self.assertTrue(self.node.dead_end_behind)
        self.assertEqual('UTURN', self.node.turn_kind)
        self.node.team_nodes = [{'id': 4, 'kind': 'CORNER', 'x': 0.0, 'y': 0.0,
                                 'branches': {}}]
        self.node._update_dead_end_behind()
        self.assertTrue(self.node.dead_end_behind)  # a corner gives no room
        self.node.team_nodes = [{'id': 5, 'kind': 'JUNCTION', 'x': 0.05, 'y': 0.0,
                                 'branches': {}}]
        self.node._update_dead_end_behind()
        self.assertFalse(self.node.dead_end_behind)

    def test_wall_right_after_a_junction_turn_is_not_a_dead_end(self):
        # Map1_Walled p37: still inside the junction's escape distance (not
        # square yet) the beam caught the wall beside the node.
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.node.trigger_resume_distance = self.node.distance_total + 0.16
        self.node.ultrasonic.distance_m = 0.10
        self.robot.tick()
        self.assertFalse(self.node.dead_end_behind)
        self.assertNotIn('DEAD_END', [r.get('kind') for r in self.reports])
        self.node._change_state(maze_solver.ALIGN_LINE)
        self.node.trigger_resume_distance = 0.0
        self.robot.tick()
        self.assertNotIn('DEAD_END', [r.get('kind') for r in self.reports])

    def test_wall_with_teammate_behind_turns_without_reversing(self):
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.node.ultrasonic.distance_m = 0.2
        self.node.team_peers = {'mbot9': {
            'x': -0.3, 'y': 0.0, 'heading': 0.0, 'state': maze_solver.FOLLOW,
            'route_order': 9}}
        self.robot.tick()
        self.assertNotEqual(maze_solver.REVERSING, self.node.state)
        self.assertFalse(any(c.linear.x < -0.01 for c in self.robot.sent))

    def test_wall_in_short_stub_turns_in_place_and_follows_back(self):
        # MapLoop1 (-1.4, -0.6): one-cell arm, wall 40 cm from the junction.
        # A timed reverse put the robot past the crossing line, off the floor
        # line, and its line search gave up. Turning in place keeps it on the
        # arm, so it simply follows the arm back to the junction.
        stub = [(-1.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 0.4)]
        self.node._update_pose(0.0, 0.05, math.pi / 2)
        states = []

        def watch():
            node = self.node
            x, y, yaw = node.pose
            facing_wall = abs(maze_solver.angle_difference(yaw, math.pi / 2)) < 0.3
            node.ultrasonic.distance_m = 0.415 - (y + 0.05) if facing_wall else None
            states.append((node.state, node.turn_kind))
            # Done once the RGB row is back over the crossing line.
            return (node.state != maze_solver.TURNING
                    and y + 0.085 * math.sin(yaw) < 0.0)
        self.drive(stub, until=watch, max_ticks=300)
        self.assertIn((maze_solver.TURNING, 'UTURN'), states)
        self.assertNotIn(maze_solver.REVERSING, [s for s, _ in states])
        self.assertNotIn(maze_solver.LINE_LOST, [s for s, _ in states])
        self.assertFalse(any(c.linear.x < -0.01 for c in self.robot.sent))
        self.assertLess(abs(self.node.pose[0]), 0.03)  # came back along the arm

    def test_walled_corner_is_a_corner_not_a_dead_end(self):
        # Map1_Walled run_p17: the start corridor turns south at a node with a
        # wall 0.18 m past it. The ultrasonic (0.078 m ahead of the centre)
        # read 0.25 m 15 cm before the node: all three robots took the corner
        # for a dead end and turned round into the start box.
        self.use_team()
        corner = [(-1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.4)]
        wall_x = 0.18
        states = []

        def watch():
            node = self.node
            x, y, yaw = node.pose
            facing_wall = abs(maze_solver.angle_difference(yaw, 0.0)) < 0.3
            node.ultrasonic.distance_m = (
                wall_x - (x + 0.078) if facing_wall else None)
            states.append((node.state, node.turn_kind))
            return node.state == maze_solver.FOLLOW and y > 0.15
        self.node._update_pose(-0.6, 0.0, 0.0)
        self.drive(corner, until=watch, max_ticks=400)
        self.assertNotIn((maze_solver.TURNING, 'UTURN'), states)
        self.assertFalse(any(r.get('kind') == 'DEAD_END' for r in self.reports))
        self.assertFalse(self.node.dead_end_behind)

    def test_turn_back_while_centring_cancels_the_fresh_choice(self):
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node.active_team_branch = {
            'junction_id': 4, 'direction': 1, 'choice': 'left', 'request_id': 'r9',
            'previous_route_order': 3}
        self.node.center_start = self.node.pose[:2]
        self.node.center_heading = 0.0
        self.node._change_state(maze_solver.CENTERING)
        self.node.junction_needs_request = True
        self.node._begin_turn_back('mbot0')  # not asked yet: still in its corridor
        self.assertFalse(self.node.junction_needs_request)
        self.node.junction_needs_request = False
        self.node.active_team_branch = {
            'junction_id': 4, 'direction': 1, 'choice': 'left', 'request_id': 'r9',
            'previous_route_order': 3}
        self.node._change_state(maze_solver.CENTERING)
        self.node._begin_turn_back('mbot0')
        self.assertIn({'type': 'CANCEL_BRANCH', 'request_id': 'r9'}, self.reports)
        self.assertEqual(3, self.node.team_route_order)

    def test_robot_parked_at_goal_never_triggers_turn_back(self):
        self.turn_back_setup(peer_state=maze_solver.GOAL_REACHED, gap=0.3)
        self.node.ultrasonic.distance_m = 0.2
        self.tick_turn_back(5)
        self.assertNotEqual(maze_solver.TURNING, self.node.state)

    # Goal area: red box x 0.05..0.95, line runs through it and ends at 0.8.
    GOAL_BOX = (0.05, 0.95, -0.15, 0.15)

    def goal_setup(self):
        self.use_team()
        self.node.sensors.goal_color = 'red'
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 0.8, 0.0)], self.clock,
                                  red_boxes=[self.GOAL_BOX])
        self.node._change_state(maze_solver.FOLLOW)

    def goals(self):
        return [r for r in self.reports if r.get('type') == 'GOAL']

    def test_parks_at_line_end_inside_area(self):
        self.goal_setup()
        self.run_until(lambda: self.node.state == maze_solver.GOAL_REACHED)
        self.assertEqual(1, len(self.goals()))
        self.assertTrue(self.node.sensors.any_green())
        self.assertGreater(self.node.pose[0], 0.55)

    def test_parks_behind_teammate(self):
        self.goal_setup()
        rear = 0.55  # back of a teammate parked further in
        for _ in range(300):
            if self.node.state == maze_solver.GOAL_REACHED:
                break
            self.node.team_peers = {'mbot0': {
                'x': rear + 0.1, 'y': 0.0, 'heading': 0.0,
                'state': maze_solver.GOAL_REACHED, 'route_order': 0}}
            gap = rear - (self.node.pose[0] + 0.1)
            self.node.ultrasonic.distance_m = gap if gap < 0.4 else None
            self.robot.tick()
        self.assertEqual(maze_solver.GOAL_REACHED, self.node.state)
        self.assertLess(self.node.pose[0] + 0.1, rear)  # never touched it

    def test_parking_ignores_peer_ahead_head_on(self):
        self.goal_setup()
        self.run_until(lambda: self.node.state == maze_solver.GOAL_PARKING)
        for _ in range(10):
            self.peer(self.node.pose[0] + 0.5, math.pi, maze_solver.RETURNING)
            self.robot.tick()
            self.assertNotEqual(maze_solver.TURNING, self.node.state)
        self.assertNotIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])

    def test_near_goal_without_red_is_not_arrived(self):
        self.use_team()
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 1.0, 0.0)], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.node.team_goal = {'robot': 'mbot0', 'x': 0.3, 'y': 0.0}
        for _ in range(5):
            self.robot.tick()
        self.assertNotEqual(maze_solver.GOAL_REACHED, self.node.state)

    def test_goal_route_turns_robot_back(self):
        self.turn_back_setup()
        self.node.team_peers = {}
        branch = {'junction_id': 3, 'direction': 0, 'choice': 'straight',
                  'request_id': 'r1', 'previous_route_order': None}
        self.node.active_team_branch = dict(branch)
        self.robot.tick()
        self.order('GOAL_ROUTE', turn_back=True)
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual('UTURN', self.node.turn_kind)
        self.assertIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])

    def test_goal_plan_turning_round_again_and_again_is_ignored(self):
        # MapSwarm1 run_p38 r2: a plan made from a stale trail turned mbot5
        # round 30 times in 80 s on one leg. After 3 within 1 m it drives on.
        self.turn_back_setup()
        self.node.team_peers = {}
        self.node.goal_plan = {'phase': 'ROUTE', 'plan_id': 1, 'route': [],
                               'turn_back': True, 'assumed_returning': False}
        turned = []
        for _ in range(maze_solver.GOAL_TURN_BACK_LIMIT + 1):
            self.node.returning = False
            self.node._change_state(maze_solver.FOLLOW)
            self.node.goal_turn_hold_until = 0.0
            self.node.distance_total += 0.1
            self.node._apply_goal_plan(time.monotonic())
            turned.append(self.node.state == maze_solver.TURNING)
        self.assertEqual([True] * maze_solver.GOAL_TURN_BACK_LIMIT + [False], turned)
        # Driven on past the window: the plan is obeyed again.
        self.node.distance_total += maze_solver.GOAL_TURN_BACK_WINDOW_M + 0.1
        self.node._apply_goal_plan(time.monotonic())
        self.assertEqual(maze_solver.TURNING, self.node.state)

    def t_junction_turn_back(self, arms):
        self.use_team()
        self.node.use_ground_truth = True
        self.node.team_peers = {}
        self.node.team_nodes = [{'id': 44, 'kind': 'JUNCTION', 'x': 0.0, 'y': 0.0,
                                 'branches': {str(k): {'status': 'OPEN',
                                                       'heading': k * math.pi / 2}
                                              for k in arms}}]
        self.node.last_team_state_at = time.monotonic()
        # Axle on the node, facing north (the way it chose to leave).
        self.node._update_pose(0.0, -maze_solver.WHEEL_X_OFFSET_M, math.pi / 2)
        self.node._change_state(maze_solver.ALIGN_LINE)
        self.node._begin_turn_back('mbot3')

    T_ARM_FLOOR = [(-0.4, 0.0, 0.4, 0.0), (0.0, 0.0, 0.0, 0.4)]  # T: W, E, N at (0, 0)

    def turn_back_up_the_arm(self, depth, mapped=True):
        """Arrive from the east, take the north arm, meet a teammate depth m up it."""
        self.use_team()
        self.node.use_ground_truth = True
        self.node.team_peers = {}
        self.robot = FloorHarness(self.node, self.T_ARM_FLOOR, self.clock)
        self.node._update_pose(0.35, 0.0, math.pi)
        self.node._change_state(maze_solver.FOLLOW)
        self.worst_off_line = 0.0
        self.lost_line = False
        turned = False
        for _ in range(900):
            pending = self.node.pending_team_request
            if pending is not None and self.node.team_choice is None:
                name, key = ('straight', 2) if turned else ('right', 1)
                self.node.team_choice = {
                    'choice': name, 'junction_id': 44, 'direction': key,
                    'request_id': pending['request_id'], 'junction_x': 0.0,
                    'junction_y': 0.0, 'heading': key * math.pi / 2}
            x, y, _ = self.node.pose
            if not turned and y > depth:
                if mapped:
                    self.node.team_nodes = [{'id': 44, 'kind': 'JUNCTION', 'x': 0.0, 'y': 0.0,
                                             'branches': {str(k): {'status': 'OPEN',
                                                                   'heading': k * math.pi / 2}
                                                          for k in (0, 1, 2)}}]
                self.node.team_peers = {'mbot2': {'x': 0.0, 'y': 0.6, 'heading': -math.pi / 2,
                                                  'state': 'FOLLOW', 'route_order': 0}}
                self.node._begin_turn_back('mbot2')
                self.node.team_peers = {}
                turned = True
            self.robot.tick()
            x, y, _ = self.node.pose
            off = min(abs(y) if -0.4 <= x <= 0.4 else 9.0, abs(x) if 0.0 <= y <= 0.4 else 9.0)
            self.worst_off_line = max(self.worst_off_line, off)
            self.lost_line |= self.node.state == maze_solver.LINE_LOST
            if (turned and len(self.branch_requests()) >= 2
                    and self.node.state == maze_solver.FOLLOW and x < -0.1):
                return
        self.fail(f'never left J44 westward; now {self.node.state} at {self.node.pose}')

    def test_turning_back_just_up_an_arm_finds_the_junction_it_left(self):
        # MapSwarm1 p40: mbot4 turned for mbot2 0.16 m into J44's north arm.
        # The junction lay inside the escape distance of its own turn there:
        # it drove across the T, arced 0.4 m over bare floor and mapped arms
        # at J41 and J44 that are not there; three robots then tried them.
        self.turn_back_up_the_arm(0.15)
        ask = self.branch_requests()[-1]
        self.assertAlmostEqual(0.0, ask['x'], delta=0.04)
        self.assertAlmostEqual(0.0, ask['y'], delta=0.04)
        self.assertLess(self.worst_off_line, 0.05)
        self.assertFalse(self.lost_line)
        self.assertEqual(2, len(self.branch_requests()))

    def test_turning_back_a_few_cm_up_an_arm_centres_back_on_the_junction(self):
        # Turned round there, its sensors already lie past the junction:
        # it drives its axle back onto it and decides there.
        for index, (depth, mapped) in enumerate(((0.06, True), (0.10, True), (0.08, False))):
            with self.subTest(depth=depth, mapped=mapped):
                if index:
                    self.node.destroy_node()
                    self.setUp()  # a fresh robot for each depth
                self.turn_back_up_the_arm(depth, mapped)
                ask = self.branch_requests()[-1]
                self.assertAlmostEqual(0.0, ask['x'], delta=0.04)
                self.assertAlmostEqual(0.0, ask['y'], delta=0.04)
                self.assertLess(self.worst_off_line, 0.05)
                self.assertFalse(self.lost_line)
                self.assertEqual(2, len(self.branch_requests()))

    def test_returning_in_a_black_maze_never_steers_at_a_junction_it_passed(self):
        # The yellow-maze rule "no black near my saved junction: steer at it"
        # swung robots that had driven past it round in an arc off every
        # line (MapSwarm1 p40: mbot1 and mbot4).
        self.use_team()
        self.node.use_ground_truth = True
        self.robot = FloorHarness(self.node, [(0.0, 0.0, 0.6, 0.0), (0.0, 0.0, 0.0, 0.4)],
                                  self.clock)
        self.node._update_pose(0.14, 0.0, math.pi)
        self.node.junctions = [{'id': 9, 'position': (0.14, 0.0), 'world_position': (0.14, 0.0),
                                'heading': math.pi, 'world_heading': math.pi,
                                'left_open': False, 'right_open': False}]
        self.node.returning = True
        self.node.trigger_resume_distance = (self.node.distance_total +
                                             maze_solver.JUNCTION_ESCAPE_DISTANCE_M)
        self.node._change_state(maze_solver.RETURNING)
        worst = 0.0
        for _ in range(300):
            self.robot.tick()
            x, y, _ = self.node.pose
            worst = max(worst, min(abs(y) if 0.0 <= x <= 0.6 else 9.0,
                                   abs(x) if 0.0 <= y <= 0.4 else 9.0))
            if self.node.state == maze_solver.RETURNING and y > 0.25:
                break
        else:
            self.fail(f'never went on up the corner; now {self.node.state}')
        self.assertLess(worst, 0.05)

    def test_turning_round_on_a_t_junction_with_no_line_behind_takes_a_side_arm(self):
        # MapSwarm1 run_p38 r2: mbot1 on T-junction J44 (E, W, N), leaving
        # north, met mbot3 and turned round to face bare floor south: lost
        # the line and swept twice while mbot3 waited for it.
        self.t_junction_turn_back((0, 1, 2))
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual('BRANCH', self.node.turn_kind)
        side = maze_solver.angle_difference(self.node.turn_target, math.pi / 2)
        self.assertAlmostEqual(math.pi / 2, abs(side), places=6)
        self.assertFalse(self.node.returning)

    def test_turning_round_on_a_junction_with_a_line_behind_still_u_turns(self):
        self.t_junction_turn_back((0, 1, 3))
        self.assertEqual('UTURN', self.node.turn_kind)

    # J5 at (0.5, 0): west (explored), east (this robot's job), north.
    DODGE_FLOOR = [(-1.0, 0.0, 0.5, 0.0), (0.5, 0.0, 2.5, 0.0), (0.5, 0.0, 0.5, 0.5)]

    def dodge_setup(self, x=0.9, north='BLOCKED', kind='JUNCTION'):
        self.use_team()
        self.node.use_ground_truth = True
        self.node.team_route_order = 1  # the teammate (0) has right of way
        self.node.active_team_branch = {'junction_id': 5, 'direction': 0,
                                        'choice': 'straight', 'request_id': 'r5',
                                        'previous_route_order': None}
        self.node.team_nodes = [{'id': 5, 'kind': kind, 'x': 0.5, 'y': 0.0, 'branches': {
            '0': {'status': 'CLAIMED', 'owner': 'robot', 'heading': 0.0},
            '1': {'status': north, 'heading': math.pi / 2,
                  'leads_to': {'node': 41, 'enter_dir': 3}},
            '2': {'status': 'OPEN', 'heading': math.pi,
                  'leads_to': {'node': 9, 'enter_dir': 0}}}},
            {'id': 41, 'kind': 'DEAD_END', 'x': 0.5, 'y': 0.5, 'branches': {}}]
        self.set_dodge_peer(1.9, 0.0, math.pi)
        self.node.last_team_state_at = time.monotonic()
        self.node._update_pose(x, 0.0, 0.0)

    def set_dodge_peer(self, x, y, heading, state=maze_solver.FOLLOW):
        self.node.team_peers = {'mbot3': {'x': x, 'y': y, 'heading': heading,
                                          'state': state, 'route_order': 0}}

    def dodge_into_hiding(self):
        self.dodge_setup()
        self.drive(self.DODGE_FLOOR, max_ticks=400,
                   until=lambda: self.node.state == maze_solver.YIELD_WAIT)

    def test_head_on_hides_in_the_side_arm_just_behind_instead_of_turning_round(self):
        # MapSwarm1 run_p39 r1: giving way meant turning round and driving
        # back to the previous junction, and the job was dropped.
        self.dodge_into_hiding()
        ax, ay = self.node._axle_point(self.node.pose)
        self.assertAlmostEqual(0.5, ax, delta=0.04)  # in the north arm, off the leg
        self.assertGreater(ay, maze_solver.HIDE_DEPTH_M - 0.02)
        self.assertNotIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])
        self.assertNotIn('HIDDEN', [r.get('type') for r in self.reports])
        self.assertIsNotNone(self.node.active_team_branch)

    def test_dodging_robot_tells_the_team_who_it_hides_for(self):
        # So the teammate waits for it instead of turning back (seed7 p48).
        self.dodge_into_hiding()
        for _ in range(6):  # POSE goes out every 0.5 s
            self.robot.tick()
        poses = [r for r in self.reports if r.get('type') == 'POSE']
        self.assertEqual('mbot3', poses[-1]['dodging_for'])

    def test_after_the_teammate_passes_the_robot_carries_on_its_way(self):
        self.dodge_into_hiding()
        for _ in range(20):  # the teammate is still coming: stay hidden
            self.robot.tick()
        self.assertEqual(maze_solver.YIELD_WAIT, self.node.state)
        self.set_dodge_peer(0.0, 0.0, math.pi)  # through J5 and away west
        self.run_until(lambda: (self.node.state == maze_solver.FOLLOW
                                and self.node.pose[0] > 0.9), ticks=300)
        self.assertIsNone(self.node.escape)
        self.assertAlmostEqual(0.0, self.node.pose[1], delta=0.03)
        self.assertFalse(self.node.returning)
        self.assertEqual('r5', self.node.active_team_branch['request_id'])
        self.assertNotIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])

    def test_teammate_turning_into_the_hiding_arm_lets_the_robot_drive_on(self):
        self.dodge_into_hiding()
        ax, ay = self.node._axle_point(self.node.pose)
        self.set_dodge_peer(0.5, ay - 0.30, math.pi / 2)  # behind us, facing north
        self.robot.tick()
        self.assertEqual(maze_solver.FOLLOW, self.node.state)
        self.assertIsNone(self.node.escape)
        self.assertIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])

    def test_teammate_that_stops_coming_is_not_waited_for_ever(self):
        self.dodge_into_hiding()
        for _ in range(int(maze_solver.DODGE_WAIT_SECONDS / 0.1) - 5):
            self.robot.tick()
        self.assertFalse(self.node.escape_cleared)  # still worth waiting
        for _ in range(10):
            self.robot.tick()
        self.assertTrue(self.node.escape_cleared or self.node.escape is None)
        self.run_until(lambda: self.node.state == maze_solver.FOLLOW, ticks=300)

    def test_head_on_on_the_junction_hides_straight_into_the_side_arm(self):
        self.dodge_setup(x=0.5 - maze_solver.WHEEL_X_OFFSET_M)
        self.node._change_state(maze_solver.ALIGN_LINE)
        self.node._begin_turn_back('mbot3', dodge=True)
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual(maze_solver.YIELD_ESCAPE, self.node.turn_after)
        self.assertAlmostEqual(math.pi / 2, self.node.turn_target, places=3)

    def test_dodge_prefers_a_dead_end_arm(self):
        self.dodge_setup()
        self.node.team_nodes[0]['branches']['1']['status'] = 'OPEN'
        self.node.team_nodes[0]['branches']['3'] = {'status': 'BLOCKED',
                                                    'heading': -math.pi / 2,
                                                    'leads_to': {'node': 42, 'enter_dir': 1}}
        self.node.team_nodes.append({'id': 42, 'kind': 'DEAD_END', 'x': 0.5, 'y': -0.45,
                                     'branches': {}})
        self.assertEqual('3', self.node._dodge_plan()[1])

    def test_dodge_skips_a_dead_end_stub_too_short_to_hide_in(self):
        # MapSwarm1 p41: J17's dead end was 0.24 m long; mbot5 hid there,
        # the wall stopped it 0.12 m in, still in mbot4's way.
        self.dodge_setup()
        self.node.team_nodes[1]['y'] = 0.24
        self.assertEqual('2', self.node._dodge_plan()[1])

    def test_dodge_skips_a_blocked_arm_of_unknown_length(self):
        # Blocked by failed tries with no far end: maybe no line there at all.
        self.dodge_setup()
        del self.node.team_nodes[0]['branches']['1']['leads_to']
        self.assertEqual('2', self.node._dodge_plan()[1])

    def test_dodge_into_a_short_arm_hides_at_its_wall(self):
        # An unmapped arm that turns out short: the wall, not a teammate.
        self.dodge_setup()
        self.node.team_nodes[0]['branches']['1'] = {'status': 'OPEN', 'heading': math.pi / 2}
        del self.node.team_nodes[0]['branches']['2']['leads_to']  # tie: the side arm wins
        self.drive(self.DODGE_FLOOR, max_ticks=400,
                   until=lambda: self.node.state == maze_solver.YIELD_ESCAPE
                   and self.node.escape['hiding']
                   and self.node._axle_point(self.node.pose)[1] > 0.08)
        self.node.ultrasonic.distance_m = 0.20
        self.robot.tick()
        self.assertEqual(maze_solver.YIELD_ESCAPE, self.node.state)  # on, to the wall
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)
        self.node.ultrasonic.distance_m = 0.10
        self.robot.tick()
        self.assertEqual(maze_solver.YIELD_WAIT, self.node.state)

    def test_no_junction_close_behind_still_turns_round(self):
        self.dodge_setup(x=1.6)  # J5 1.1 m behind
        self.node._change_state(maze_solver.FOLLOW)
        self.node._begin_turn_back('mbot3', dodge=True)
        self.assertIsNone(self.node.escape)
        self.assertEqual('UTURN', self.node.turn_kind)

    def test_corner_behind_still_turns_round(self):
        self.dodge_setup(kind='CORNER')
        self.node._change_state(maze_solver.FOLLOW)
        self.node._begin_turn_back('mbot3', dodge=True)
        self.assertIsNone(self.node.escape)
        self.assertEqual('UTURN', self.node.turn_kind)

    def test_meeting_the_same_teammate_again_soon_turns_round(self):
        self.dodge_setup()
        self.node._change_state(maze_solver.FOLLOW)
        self.node.dodge_last = {'peer': 'mbot3', 'at': self.node.distance_total - 0.3}
        self.node._begin_turn_back('mbot3', dodge=True)
        self.assertIsNone(self.node.escape)
        self.assertEqual('UTURN', self.node.turn_kind)

    def test_goal_route_ignored_when_returning(self):
        self.turn_back_setup()
        self.node.team_peers = {}
        self.node.returning = True
        self.node._change_state(maze_solver.RETURNING)
        self.robot.tick()
        self.order('GOAL_ROUTE', turn_back=True)
        self.assertEqual(maze_solver.RETURNING, self.node.state)

    def test_goal_reported_once(self):
        self.goal_setup()
        self.run_until(lambda: self.node.state == maze_solver.GOAL_REACHED)
        self.node._change_state(maze_solver.FOLLOW)  # e.g. knocked off and back
        self.robot.tick()
        self.assertEqual(1, len(self.goals()))

    def test_first_of_two_goals_is_reported_and_left_to_help(self):
        # Map2 has two goals: the finder of the first does not park; it turns
        # round and helps find the other one.
        self.goal_setup()
        self.node.goal_count = 2
        self.node.active_team_branch = {'junction_id': 3, 'direction': 0,
                                        'choice': 'straight', 'request_id': 'r1',
                                        'previous_route_order': None}
        self.run_until(lambda: self.node.state == maze_solver.TURNING)
        self.assertEqual(1, len(self.goals()))
        self.assertEqual('UTURN', self.node.turn_kind)
        self.assertEqual(maze_solver.RETURNING, self.node.turn_after)
        self.assertTrue(self.node.dead_end_behind)
        self.assertIn('RELEASE_BRANCH', [r.get('type') for r in self.reports])
        for _ in range(60):  # turns round on the red area: no second report
            self.robot.tick()
        self.assertNotIn(self.node.state, (maze_solver.GOAL_PARKING,
                                           maze_solver.GOAL_REACHED))
        self.assertEqual(1, len(self.goals()))

    def test_last_of_two_goals_is_where_the_robot_parks(self):
        self.goal_setup()
        self.node.goal_count = 2
        self.node.team_goals = [{'robot': 'mbot0', 'x': -3.0, 'y': 2.0}]  # found already
        self.run_until(lambda: self.node.state == maze_solver.GOAL_REACHED)
        self.assertEqual(1, len(self.goals()))

    def test_line_vanishing_just_before_the_goal_area_is_not_a_dead_end(self):
        # Map2 run_p17: the RGB reading dropped out a few cm before the red,
        # the line-end sweep found no black (red was ignored while sweeping),
        # and mbot1 turned round 10 cm from the goal, again and again.
        self.use_team()
        self.node.sensors.goal_color = 'red'
        self.node._update_pose(-0.5, 0.0, 0.0)
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 0.0, 0.0)], self.clock,
                                  red_boxes=[(0.07, 0.32, -0.125, 0.125)])
        self.node._change_state(maze_solver.FOLLOW)
        states = []

        def parked():
            states.append((self.node.state, self.node.turn_kind))
            return self.node.state == maze_solver.GOAL_REACHED
        self.run_until(parked, ticks=400)
        self.assertNotIn((maze_solver.TURNING, 'UTURN'), states)
        self.assertEqual(1, len(self.goals()))
        self.assertFalse(any(r.get('type') == 'BLOCKED' for r in self.reports))

    def test_parking_entered_off_line_creeps_in(self):
        # Entering the area 5 cm beside the line: no sensor sees black yet.
        self.goal_setup()
        self.node._update_pose(0.1, 0.05, 0.0)
        self.robot.read_floor()
        self.robot.tick()
        self.assertEqual(maze_solver.GOAL_PARKING, self.node.state)
        self.assertGreater(self.robot.sent[-1].linear.x, 0.0)

    def test_parking_without_red_or_line_recovers(self):
        self.goal_setup()
        self.node._update_pose(0.1, 0.05, 0.0)
        self.robot.read_floor()
        self.robot.tick()  # parking, creeping
        self.node._update_pose(1.2, 0.5, 0.0)  # pushed off everything
        self.robot.read_floor()
        for _ in range(30):
            self.robot.tick()
            if self.node.state != maze_solver.GOAL_PARKING:
                break
        self.assertNotEqual(maze_solver.GOAL_PARKING, self.node.state)
        self.assertNotEqual(maze_solver.GOAL_REACHED, self.node.state)

    def test_parking_off_line_at_a_known_goal_is_parked(self):
        # Map2 run_p29: mbot2 lost line and red at the plate's edge, 0.07 m
        # from the goal the team knew (mbot4 parked on it), and never parked.
        self.goal_setup()
        self.node._update_pose(0.1, 0.05, 0.0)
        self.robot.read_floor()
        self.robot.tick()  # parking, creeping
        self.node._update_pose(1.2, 0.5, 0.0)  # off everything...
        self.node.team_goals = [{'x': 1.2, 'y': 0.45}]  # ...but at a known goal
        self.robot.read_floor()
        for _ in range(30):
            self.robot.tick()
            if self.node.state != maze_solver.GOAL_PARKING:
                break
        self.assertEqual(maze_solver.GOAL_REACHED, self.node.state)

    def test_queued_outside_area_creeps_up_and_arrives(self):
        # The area is full: the last robot queues on the line before it.
        self.use_team()
        self.node.sensors.goal_color = 'red'
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 0.8, 0.0)], self.clock,
                                  red_boxes=[(0.5, 0.95, -0.15, 0.15)])
        self.node._change_state(maze_solver.FOLLOW)
        rear = 0.37
        for _ in range(300):
            if self.node.state == maze_solver.GOAL_REACHED:
                break
            self.node.team_peers = {'mbot0': {
                'x': rear + 0.08, 'y': 0.0, 'heading': 0.0,
                'state': maze_solver.GOAL_REACHED, 'route_order': 0}}
            gap = rear - (self.node.pose[0] + 0.1)
            self.node.ultrasonic.distance_m = gap if gap < 0.4 else None
            self.robot.tick()
        self.assertEqual(maze_solver.GOAL_REACHED, self.node.state)
        self.assertLess(self.node.pose[0] + 0.1, rear)

    def test_leaves_junction_as_soon_as_team_answers(self):
        self.wait_at_junction_facing(0.0)
        self.node.team_choice = {
            'choice': 'left', 'junction_id': 1, 'direction': 1,
            'request_id': 'r1', 'junction_x': 0.5, 'junction_y': 0.0,
            'heading': math.pi / 2}
        self.robot.tick()  # answer already in: no fixed one-second pause
        self.assertEqual(maze_solver.TURNING, self.node.state)

    # C2 stage 1: ask ahead at known junctions -------------------------------

    def mapped_ahead_junction(self, *headings):
        self.team_node('JUNCTION', *headings)
        for key, branch in self.node.team_nodes[0]['branches'].items():
            branch['leads_to'] = {'node': 8 + int(key), 'enter_dir': (int(key) + 2) % 4}

    def ahead_setup(self):
        self.use_team()
        self.mapped_ahead_junction(math.pi, 0.0, math.pi / 2)
        self.robot = FloorHarness(self.node, [INBOUND, STRAIGHT, LEFT], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.states = []

    def tick_ahead(self, ticks, answer=None, until=None):
        for _ in range(ticks):
            if until is not None and until():
                return
            pending = self.node.pending_team_request
            if answer and pending is not None and self.node.team_choice is None:
                name, heading, key = answer
                self.node.team_choice = {
                    'choice': name, 'junction_id': 7, 'direction': key,
                    'request_id': pending['request_id'], 'junction_x': 0.5,
                    'junction_y': 0.0, 'heading': heading}
            self.robot.tick()
            self.states.append(self.node.state)

    def test_asks_ahead_for_known_junction(self):
        self.ahead_setup()
        self.tick_ahead(100, until=lambda: bool(self.branch_requests()))
        self.assertEqual(1, len(self.branch_requests()))
        self.assertEqual(maze_solver.FOLLOW, self.node.state)
        self.assertLess(self.node._sensor_position()[0], 0.5)

    def test_does_not_ask_ahead_for_a_junction_with_no_arm_toward_us(self):
        # Map1_Walled p37: J63 lay 0.4 m ahead past a dead end and a wall;
        # it has no arm facing the robot, so the line does not reach it.
        self.use_team()
        self.mapped_ahead_junction(0.0, math.pi / 2)
        self.robot = FloorHarness(self.node, [INBOUND, STRAIGHT, LEFT], self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.states = []
        self.tick_ahead(100, until=lambda: self.node._sensor_position()[0] > 0.45)
        self.assertEqual([], self.branch_requests())

    def test_unknown_exit_is_requested_only_on_reaching_the_junction(self):
        self.ahead_setup()
        self.node.team_nodes[0]['branches']['1']['leads_to'] = None
        self.tick_ahead(200, until=lambda: bool(self.branch_requests()))

        self.assertEqual(maze_solver.JUNCTION_PAUSE, self.node.state)
        self.assertAlmostEqual(0.5, self.node._axle_point(self.node.pose)[0], delta=0.04)
        self.assertIsNone(self.node.ahead_request)
        self.assertIn('left', {choice['name'] for choice in self.branch_requests()[-1]['choices']})

    def test_passes_straight_without_stopping(self):
        self.ahead_setup()
        self.tick_ahead(200, answer=('straight', 0.0, 0),
                        until=lambda: self.node.pose[0] > 0.75)
        for state in (maze_solver.CENTERING, maze_solver.JUNCTION_PAUSE,
                      maze_solver.JUNCTION_SCAN, maze_solver.TURNING):
            self.assertNotIn(state, self.states)
        self.assertEqual(1, len(self.branch_requests()))
        self.assertAlmostEqual(0.5, self.node.junctions[-1]['world_position'][0], delta=0.05)
        self.assertIsNotNone(self.node.active_team_branch)

    def test_new_map_revision_cancels_straight_ahead_choice_before_using_it(self):
        self.ahead_setup()
        self.mapped_ahead_junction(math.pi, 0.0)
        self.tick_ahead(100, until=lambda: bool(self.branch_requests()))
        rid = self.branch_requests()[-1]['request_id']
        self.node.team_choice = {
            'choice': 'straight', 'junction_id': 7, 'direction': 0,
            'request_id': rid, 'junction_x': 0.5, 'junction_y': 0.0,
            'heading': 0.0, 'routing_revision': 1,
        }
        self.team_node('JUNCTION', math.pi, 0.0, math.pi / 2)
        self.node.team_nodes[0]['branches']['1']['leads_to'] = {'node': 8, 'enter_dir': 3}
        self.node.team_routing_revision = 2
        self.tick_ahead(200, until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)

        self.assertIn({'type': 'CANCEL_BRANCH', 'request_id': rid}, self.reports)
        self.assertNotEqual(rid, self.branch_requests()[-1]['request_id'])
        self.assertIn({'name': 'left', 'heading': math.pi / 2},
                      self.branch_requests()[-1]['choices'])
        self.assertEqual(maze_solver.JUNCTION_PAUSE, self.node.state)

    def test_turns_at_known_junction_without_scan_or_wait(self):
        # Every arm mapped and the answer in before arrival: one arc onto
        # the way out, no stop to centre or square up (user request
        # 2026-12-10: as on the route to the goal).
        self.ahead_setup()
        worst = 0.0
        for _ in range(400):
            self.tick_ahead(1, answer=('left', math.pi / 2, 1))
            x, y, _ = self.node.pose
            worst = max(worst, min(abs(y) if x <= 1.0 else 9.0,
                                   abs(x - 0.5) if 0.0 <= y <= 0.5 else 9.0))
            if self.node.state == maze_solver.FOLLOW and y > 0.2:
                break
        else:
            self.fail(f'never went on up the left arm; now {self.node.state}')
        self.assertIn(maze_solver.ROUTE_ARC, self.states)
        for state in (maze_solver.CENTERING, maze_solver.TURNING,
                      maze_solver.JUNCTION_SCAN, maze_solver.JUNCTION_PAUSE):
            self.assertNotIn(state, self.states)
        self.assertLess(worst, 0.06)
        self.assertIsNotNone(self.node.active_team_branch)

    def test_known_junction_with_a_teammate_near_stops_and_pivots(self):
        # Meeting a teammate needs the robot squared up on the node.
        self.ahead_setup()
        self.node.team_peers = {'mbot3': {'x': 0.5, 'y': -0.4, 'heading': math.pi / 2,
                                          'state': 'JUNCTION_PAUSE', 'route_order': 0}}
        self.tick_ahead(400, answer=('left', math.pi / 2, 1),
                        until=lambda: self.node.state == maze_solver.FOLLOW
                        and self.node.pose[1] > 0.2)
        self.assertIn(maze_solver.TURNING, self.states)
        self.assertNotIn(maze_solver.ROUTE_ARC, self.states)

    CORNER_FLOOR = [(-1.0, 0.0, 0.5, 0.0), (0.5, 0.0, 0.5, 0.5)]  # corner at (0.5, 0): W, N

    def known_corner(self, linked=True):
        self.use_team()
        self.node.use_ground_truth = True
        self.node.team_nodes = [{'id': 7, 'kind': 'CORNER', 'x': 0.5, 'y': 0.0, 'branches': {
            '2': {'status': 'OPEN', 'heading': math.pi,
                  'leads_to': {'node': 6, 'enter_dir': 0}},
            '1': {'status': 'OPEN', 'heading': math.pi / 2,
                  'leads_to': {'node': 8, 'enter_dir': 3} if linked else None}}}]

    def drive_round_corner(self, state=maze_solver.FOLLOW):
        self.robot = FloorHarness(self.node, self.CORNER_FLOOR, self.clock)
        self.node._update_pose(-0.3, 0.0, 0.0)
        self.node._change_state(state)
        self.states, self.speeds, worst = [], [], 0.0
        for _ in range(500):
            self.robot.tick()
            self.states.append(self.node.state)
            x, y, _ = self.node.pose
            self.speeds.append((x, self.robot.sent[-1].linear.x))
            worst = max(worst, min(abs(y) if x <= 0.5 else 9.0,
                                   abs(x - 0.5) if 0.0 <= y <= 0.5 else 9.0))
            if self.node.state in (maze_solver.FOLLOW, maze_solver.RETURNING) and y > 0.25:
                return worst
        self.fail(f'never went on round the corner; now {self.node.state}')

    def test_known_corner_is_rounded_in_one_arc(self):
        self.known_corner()
        worst = self.drive_round_corner()
        self.assertIn(maze_solver.ROUTE_ARC, self.states)
        for state in (maze_solver.CENTERING, maze_solver.TURNING, maze_solver.JUNCTION_SCAN):
            self.assertNotIn(state, self.states)
        self.assertLess(worst, 0.06)
        nodes = [r for r in self.reports if r.get('type') == 'NODE']
        self.assertEqual(['CORNER'], [r['kind'] for r in nodes])
        self.assertAlmostEqual(math.pi / 2, nodes[0]['exit_heading'], delta=0.01)
        # Slowed down for the arc, from full speed further back.
        self.assertTrue(all(v <= ROUTE_TURN_APPROACH_SPEED + 1e-9
                            for x, v in self.speeds if 0.2 <= x <= 0.4))
        self.assertTrue(any(v > ROUTE_TURN_APPROACH_SPEED
                            for x, v in self.speeds if x < 0.1))

    def test_known_corner_on_the_way_back_keeps_returning(self):
        self.known_corner()
        self.node.returning = True
        self.drive_round_corner(maze_solver.RETURNING)
        self.assertIn(maze_solver.ROUTE_ARC, self.states)
        self.assertTrue(self.node.returning)
        self.assertEqual(maze_solver.RETURNING, self.node.state)

    def test_corner_with_an_arm_the_map_lacks_is_scanned(self):
        # Both outer sensors lit at a mapped corner: really a junction (Map1_Walled
        # p36 J104 hid the way to the goal). Stop and sweep as before.
        self.known_corner()
        self.CORNER_FLOOR = self.CORNER_FLOOR + [(0.5, 0.0, 0.5, -0.5)]
        self.robot = FloorHarness(self.node, self.CORNER_FLOOR, self.clock)
        self.node._update_pose(-0.3, 0.0, 0.0)
        self.node._change_state(maze_solver.FOLLOW)
        states = []
        for _ in range(300):
            self.robot.tick()
            states.append(self.node.state)
            if self.node.state in (maze_solver.JUNCTION_SCAN, maze_solver.JUNCTION_PAUSE):
                break
        self.assertNotIn(maze_solver.ROUTE_ARC, states)
        self.assertIn(maze_solver.CENTERING, states)

    def test_corner_with_an_unmapped_end_is_still_checked_standing(self):
        self.known_corner(linked=False)
        self.drive_round_corner()
        self.assertNotIn(maze_solver.ROUTE_ARC, self.states)
        self.assertIn(maze_solver.CENTERING, self.states)

    def test_waits_when_answer_late_without_second_request(self):
        self.ahead_setup()
        self.tick_ahead(200, until=lambda: self.node.state == maze_solver.JUNCTION_PAUSE)
        self.assertEqual(maze_solver.JUNCTION_PAUSE, self.node.state)
        ids = {r['request_id'] for r in self.branch_requests()}
        self.assertEqual(1, len(ids))

    def test_turn_back_cancels_ahead_request(self):
        self.ahead_setup()
        self.tick_ahead(100, until=lambda: bool(self.branch_requests()))
        rid = self.branch_requests()[-1]['request_id']
        self.node._begin_turn_back('mbot0')
        self.assertIn({'type': 'CANCEL_BRANCH', 'request_id': rid}, self.reports)
        self.assertIsNone(self.node.ahead_request)

    def test_stale_ahead_request_dropped(self):
        self.ahead_setup()
        self.tick_ahead(100, until=lambda: bool(self.branch_requests()))
        rid = self.branch_requests()[-1]['request_id']
        self.node._update_pose(1.0, 0.0, 0.0)  # e.g. relocated past the junction
        self.robot.read_floor()
        self.robot.tick()
        self.assertIsNone(self.node.ahead_request)
        self.assertIn({'type': 'CANCEL_BRANCH', 'request_id': rid}, self.reports)

    def test_hit_short_of_asked_junction_cancels_ahead_request(self):
        # A corner the map does not know sits 0.2 m before the junction asked about.
        self.use_team()
        self.mapped_ahead_junction(math.pi, 0.0, math.pi / 2)
        self.robot = FloorHarness(self.node, [(-1.0, 0.0, 0.3, 0.0), (0.3, 0.0, 0.3, 0.5)],
                                  self.clock)
        self.node._change_state(maze_solver.FOLLOW)
        self.states = []
        self.tick_ahead(100, until=lambda: bool(self.branch_requests()))
        rid = self.branch_requests()[-1]['request_id']
        self.tick_ahead(100, until=lambda: self.node.state == maze_solver.CENTERING)
        self.assertIn({'type': 'CANCEL_BRANCH', 'request_id': rid}, self.reports)
        self.assertIsNone(self.node.ahead_request)

    def test_turn_back_while_waiting_for_ahead_answer_releases_current_branch(self):
        self.ahead_setup()
        branch = {'junction_id': 3, 'direction': 0, 'choice': 'straight',
                  'request_id': 'rA', 'previous_route_order': 2}
        self.node.active_team_branch = dict(branch)
        self.tick_ahead(200, until=lambda: self.node.state == maze_solver.CENTERING)
        rid = self.node.pending_team_request['request_id']
        self.node._begin_turn_back('mbot0')
        self.assertIn({'type': 'RELEASE_BRANCH', **branch, 'peer': 'mbot0'}, self.reports)
        self.assertNotIn({'type': 'CANCEL_BRANCH', 'request_id': 'rA'}, self.reports)
        self.assertIn({'type': 'CANCEL_BRANCH', 'request_id': rid}, self.reports)


if __name__ == '__main__':
    unittest.main()
