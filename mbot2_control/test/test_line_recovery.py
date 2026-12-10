"""State-machine checks for junction reading and line recovery, without Gazebo."""

import math
import time
import unittest

import rclpy

from mbot2_control import maze_solver
from mbot2_control.maze_solver import MazeSolver
from mbot2_control.solver_parts.config import LOST_CYCLE_LIMIT, REACQUIRE_SWEEP_RAD


class SolverHarness:
    """Drive a real MazeSolver with fake sensor readings and simple kinematics."""

    def __init__(self, node):
        self.node = node
        self.sent = []
        node.cmd_pub.publish = self.sent.append
        node.ultrasonic.ready = True
        node.ultrasonic.distance_m = None
        node.sensors.seen = [True] * 4

    def set_colours(self, black=(False,) * 4, junction=(False,) * 4):
        self.node.sensors.black = list(black)
        self.node.sensors.yellow = list(junction)

    def tick(self, dt=0.1):
        now = time.monotonic()
        self.node.sensors.last_seen_at = [now] * 4
        self.node.ultrasonic.last_seen_at = now
        self.node.last_odom_at = now
        self.node.last_team_state_at = now
        self.node.tick()
        cmd = self.sent[-1]
        x, y, yaw = self.node.pose
        # Differential drive pivots on the wheel axle, behind base_link.
        axle = maze_solver.WHEEL_X_OFFSET_M if hasattr(
            maze_solver, 'WHEEL_X_OFFSET_M') else 0.0
        ax, ay = x + axle * math.cos(yaw), y + axle * math.sin(yaw)
        yaw += cmd.angular.z * dt
        ax += cmd.linear.x * dt * math.cos(yaw)
        ay += cmd.linear.x * dt * math.sin(yaw)
        self.node._update_pose(ax - axle * math.cos(yaw),
                               ay - axle * math.sin(yaw), yaw)
        return cmd


class LineRecoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = MazeSolver()
        self.node._update_pose(0.0, 0.0, 0.0)
        self.robot = SolverHarness(self.node)

    def tearDown(self):
        self.node.destroy_node()

    def test_reacquire_returns_to_last_known_line_after_timeout(self):
        anchor = (-0.2, 0.0, 0.0)
        self.node.last_centered_pose = anchor
        self.node.line_search_after = maze_solver.FOLLOW
        self.node._change_state(maze_solver.REACQUIRE)
        self.node.state_start_time -= 3.0
        self.robot.set_colours()
        cmd = self.robot.tick()
        self.assertEqual(maze_solver.LINE_LOST, self.node.state)
        self.assertEqual(anchor, self.node.line_lost_anchor)
        self.assertEqual(0.0, cmd.angular.z)

    def test_outer_sensor_on_junction_colour_confirms_side_branch(self):
        # New map: side arms near a junction are painted junction colour,
        # so the outer sensor sees that colour instead of black.
        self.node._change_state(maze_solver.APPROACH_JUNCTION)
        self.node.approach_start_distance = self.node.distance_total
        self.robot.set_colours(junction=(True, True, True, False))
        for _ in range(3):
            self.robot.tick()
        self.assertEqual(1, len(self.node.junctions))
        self.assertTrue(self.node.junctions[-1]['left_open'])
        self.assertFalse(self.node.junctions[-1]['right_open'])

    def use_team(self):
        self.reports = []
        self.node.team_enabled = True
        self.node._team_report = self.reports.append

    def confirm_junction_with_left_branch(self):
        self.node._change_state(maze_solver.APPROACH_JUNCTION)
        self.node.approach_start_distance = self.node.distance_total
        self.robot.set_colours(junction=(True, True, True, False))
        for _ in range(3):
            self.robot.tick()

    def drive_to_centre(self, ahead=(False,) * 4):
        """Wheels reach the junction centre while RGB reads the floor ahead."""
        self.robot.set_colours(junction=ahead)
        for _ in range(100):
            if self.node.state != maze_solver.CENTERING:
                return
            self.robot.tick()

    def branch_requests(self):
        return [r for r in self.reports if r.get('type') == 'BRANCH_REQUEST']

    def test_junction_request_waits_until_wheels_reach_centre(self):
        self.use_team()
        self.confirm_junction_with_left_branch()
        self.assertEqual(maze_solver.CENTERING, self.node.state)
        self.assertEqual([], self.branch_requests())

    def test_no_straight_offered_when_floor_ahead_is_blank(self):
        self.use_team()
        self.confirm_junction_with_left_branch()
        self.drive_to_centre()
        self.assertEqual(maze_solver.JUNCTION_PAUSE, self.node.state)
        names = [c['name'] for c in self.branch_requests()[-1]['choices']]
        self.assertNotIn('straight', names)
        self.assertIn('left', names)
        self.assertFalse(self.node.junctions[-1]['straight_open'])

    def test_straight_offered_when_junction_colour_ahead(self):
        self.use_team()
        self.confirm_junction_with_left_branch()
        self.drive_to_centre(ahead=(False, True, True, False))
        names = [c['name'] for c in self.branch_requests()[-1]['choices']]
        self.assertIn('straight', names)
        self.assertTrue(self.node.junctions[-1]['straight_open'])

    def test_return_trip_omits_missing_straight(self):
        self.use_team()
        self.node.junctions = [{
            'id': 1, 'position': (0.0, 0.0), 'world_position': (0.0, 0.0),
            'heading': 0.0, 'world_heading': 0.0, 'left_open': True,
            'right_open': False, 'straight_open': False}]
        self.node._update_pose(0.3, 0.0, math.pi)
        self.node._request_team_branch(True, False, True, (0.0, 0.0))
        forward = [c for c in self.branch_requests()[-1]['choices']
                   if not c['fallback'] and abs(maze_solver.angle_difference(
                       c['heading'], 0.0)) < 0.1]
        self.assertEqual([], forward)

    def test_yield_during_centering_sends_no_cancel(self):
        self.use_team()
        self.confirm_junction_with_left_branch()
        self.node.team_peers = {'mbot0': {
            'x': 0.5, 'y': 0.0, 'heading': math.pi, 'state': 'FOLLOW',
            'route_order': 0}}
        self.node._begin_yield('mbot0')
        self.assertNotIn('CANCEL_BRANCH', [r.get('type') for r in self.reports])
        self.assertFalse(self.node.junction_needs_request)

    def test_solo_robot_turns_when_straight_closed(self):
        self.node.junction_choice = 'straight_first'
        self.confirm_junction_with_left_branch()
        self.drive_to_centre()
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertGreater(self.node.branch_angle, 0.0)

    def lose_line_here(self):
        self.node.last_centered_pose = self.node.pose
        self.node._begin_line_recovery(maze_solver.FOLLOW)
        self.robot.set_colours()

    def run_recovery(self, max_ticks=1500, nudge_every=None, black_behind=False,
                     stop_when_done=True):
        """Tick a lost robot; black_behind puts the line only behind the anchor."""
        rotation = 0.0
        scan_ticks = 0
        for _ in range(max_ticks):
            if stop_when_done and self.node.state != maze_solver.LINE_LOST:
                break
            if self.node.line_lost_phase == 'SCAN_AT_ANCHOR':
                scan_ticks += 1
                if nudge_every and scan_ticks % nudge_every == 0:
                    # Wheel slip while pivoting moves the robot off its anchor.
                    x, y, yaw = self.node.pose
                    self.node._update_pose(x, y + 0.03, yaw)
            behind = black_behind and abs(maze_solver.angle_difference(
                self.node.pose[2], math.pi)) < 0.3
            self.robot.set_colours(black=(behind,) * 4)
            before = self.node.pose[2]
            self.robot.tick()
            rotation += abs(maze_solver.angle_difference(self.node.pose[2], before))
        return rotation

    def test_dead_end_scan_finishes_within_one_revolution(self):
        self.lose_line_here()
        rotation = self.run_recovery(black_behind=True)
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual('UTURN', self.node.turn_kind)
        self.assertLess(rotation, 2 * math.pi + 0.5)

    def test_scan_count_survives_drifting_off_the_anchor(self):
        self.lose_line_here()
        self.run_recovery(nudge_every=50, black_behind=True)
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual('UTURN', self.node.turn_kind)

    def test_lost_line_reports_retry_not_blocked(self):
        self.use_team()
        branch = {'junction_id': 3, 'direction': 0, 'choice': 'straight',
                  'request_id': 'r1', 'previous_route_order': None}
        self.node.active_team_branch = dict(branch)
        self.lose_line_here()
        self.run_recovery(black_behind=True)
        types = [r.get('type') for r in self.reports]
        self.assertIn({'type': 'RETRY_BRANCH', **branch}, self.reports)
        self.assertNotIn('BLOCKED', types)
        self.assertIsNone(self.node.active_team_branch)

    def test_scan_without_any_black_stops_instead_of_spinning(self):
        self.lose_line_here()
        rotation = self.run_recovery(stop_when_done=False)
        self.assertLess(rotation, 2 * math.pi + 0.5)
        self.assertEqual(0.0, self.robot.sent[-1].angular.z)
        self.assertEqual(0.0, self.robot.sent[-1].linear.x)

    def stall(self):
        """Pretend the lost robot has stood still for the stall time."""
        self.node.lost_progress_pose = self.node.pose
        self.node.lost_progress_at -= maze_solver.LOST_STALL_SECONDS + 1.0

    def test_lost_robot_blocked_on_its_way_back_backs_off_and_sweeps_there(self):
        # MapSwarm1 run_p31: mbot1 lost its line facing mbot2 and could not
        # drive back to the spot it last saw the line; it stood for 600 s.
        self.node.last_centered_pose = (0.3, 0.0, 0.0)
        self.node._begin_line_recovery(maze_solver.FOLLOW)
        self.robot.set_colours()
        self.node.ultrasonic.distance_m = 0.10  # teammate right in front
        for _ in range(5):
            cmd = self.robot.tick()
        self.assertEqual((0.0, 0.0), (cmd.linear.x, cmd.angular.z))
        self.stall()
        cmd = self.robot.tick()
        self.assertLess(cmd.linear.x, 0.0)  # backs off
        self.assertEqual(1, self.node.lost_retries)
        for _ in range(60):
            if self.node.line_lost_phase == 'SCAN_AT_ANCHOR':
                break
            self.robot.tick()
        self.assertEqual('SCAN_AT_ANCHOR', self.node.line_lost_phase)
        self.assertAlmostEqual(-0.10, self.node.pose[0], delta=0.02)
        self.assertEqual(self.node.pose[:2], self.node.line_lost_anchor[:2])
        # The sweep there takes a line off to the side at once.
        for _ in range(40):
            side = abs(maze_solver.angle_difference(self.node.pose[2], math.pi / 2)) < 0.2
            self.robot.set_colours(black=(side,) * 4)
            self.robot.tick()
            if self.node.state != maze_solver.LINE_LOST:
                break
        self.assertEqual(maze_solver.ALIGN_LINE, self.node.state)

    def test_lost_robot_that_gave_up_tries_again_then_stops_for_good(self):
        self.lose_line_here()
        self.run_recovery(stop_when_done=False)
        self.assertTrue(self.node.line_search_given_up)
        for attempt in range(1, maze_solver.LOST_RETRY_LIMIT + 1):
            self.stall()
            self.assertLess(self.robot.tick().linear.x, 0.0)
            self.assertEqual(attempt, self.node.lost_retries)
            self.run_recovery(max_ticks=400, stop_when_done=False)
            self.assertTrue(self.node.line_search_given_up)
        self.stall()
        cmd = self.robot.tick()
        self.assertEqual((0.0, 0.0), (cmd.linear.x, cmd.angular.z))
        self.assertEqual(maze_solver.LOST_RETRY_LIMIT, self.node.lost_retries)

    def test_lost_robot_with_a_teammate_behind_sweeps_without_backing(self):
        self.use_team()
        self.node._peer_behind_close = lambda: True
        self.lose_line_here()
        self.run_recovery(stop_when_done=False)
        self.stall()
        self.robot.tick()
        self.assertFalse(any(c.linear.x < -0.01 for c in self.robot.sent))
        self.assertEqual('SCAN_AT_ANCHOR', self.node.line_lost_phase)
        self.assertFalse(self.node.line_search_given_up)

    def test_stuck_lost_robot_heads_for_the_nearest_line_on_the_team_map(self):
        self.use_team()
        self.node.use_ground_truth = True  # world = local frame
        self.node.team_line_hint = {'x': 0.0, 'y': 0.3, 'heading': math.pi, 'distance': 0.3}
        self.lose_line_here()
        self.run_recovery(stop_when_done=False)
        self.stall()
        self.robot.tick()
        self.assertEqual(1, self.node.lost_retries)
        self.assertEqual('RETURN_TO_ANCHOR', self.node.line_lost_phase)
        x, y, yaw = self.node.line_lost_anchor
        # Facing east (the hint's heading flipped to suit the robot), with
        # the RGB array on the hinted point.
        self.assertAlmostEqual(0.0, maze_solver.angle_difference(yaw, 0.0), places=6)
        self.assertAlmostEqual(0.0 - maze_solver.RGB_FRONT_OFFSET_M, x, places=6)
        self.assertAlmostEqual(0.3, y, places=6)
        self.assertFalse(any(c.linear.x < -0.01 for c in self.robot.sent))

    def test_losing_the_line_again_and_again_at_one_spot_counts_as_stuck(self):
        # Map1_Walled run_p38 r2: at corner J41 mbot1 found black (the other
        # arm, crosswise under the array), squared up on it, lost it, and so
        # on for 100+ s: each loss restarted the stall timer, and the one
        # retry moved the anchor, so retries never passed 1/3.
        self.node.last_centered_pose = self.node.pose
        for _ in range(LOST_CYCLE_LIMIT + 1):
            self.node._begin_line_recovery(maze_solver.FOLLOW)
        self.robot.set_colours(black=(True,) * 4)  # the crosswise line
        cmd = self.robot.tick()
        self.assertEqual(1, self.node.lost_retries)
        self.assertEqual(maze_solver.LINE_LOST, self.node.state)  # not ALIGN_LINE
        self.assertLess(cmd.linear.x, 0.0)  # backs off first, black or not
        self.assertEqual(0, self.node.lost_cycles)

    def test_losing_the_line_somewhere_else_starts_a_new_count(self):
        self.node.last_centered_pose = self.node.pose
        for _ in range(LOST_CYCLE_LIMIT):
            self.node._begin_line_recovery(maze_solver.FOLLOW)
        self.node.lost_retries = 2
        self.node.pose = (self.node.pose[0] + 0.5, self.node.pose[1], self.node.pose[2])
        self.node.last_centered_pose = self.node.pose
        self.node._begin_line_recovery(maze_solver.FOLLOW)
        self.assertEqual(0, self.node.lost_cycles)
        self.assertEqual(0, self.node.lost_retries)

    def test_line_end_while_returning_turns_round_to_explore(self):
        # Map1 run_p15: mbot3 turned round for a teammate in the start
        # corridor, drove back to the end of the line at the start box and
        # stopped there for good. Only the way back: turn round, explore on.
        self.node.returning = True
        self.node.last_centered_pose = self.node.pose
        self.node._begin_line_recovery(maze_solver.RETURNING)
        rotation = self.run_recovery(black_behind=True)
        self.assertLess(rotation, 2 * math.pi + 0.5)
        self.assertFalse(self.node.line_search_given_up)
        self.assertEqual(maze_solver.TURNING, self.node.state)
        self.assertEqual(maze_solver.FOLLOW, self.node.turn_after)
        self.assertFalse(self.node.returning)
        self.assertTrue(self.node.dead_end_behind)

    def turn_left_at_corner(self, line_at):
        """Turn 90 deg left from heading 0; line_at(yaw) says if RGB sees black."""
        self.node.last_centered_pose = self.node.pose
        self.node._start_turn(math.pi / 2, maze_solver.FOLLOW, 'CORNER')
        self.node.align_last_side = 1  # last line error pulled left: spin CCW
        headings, states = [], []
        for _ in range(80):
            self.robot.set_colours(black=(line_at(self.node.pose[2]),) * 4)
            self.robot.tick()
            headings.append(self.node.pose[2])
            states.append(self.node.state)
        return headings, states

    def test_search_after_a_corner_turn_never_takes_the_arm_it_came_from(self):
        # Map1 run_p15, corner J3: after a left turn no sensor was on the new
        # arm, REACQUIRE spun one way for 2 s onto the arm the robot had just
        # come along, and it drove back up the corridor into its teammate.
        came_from = math.pi  # the inbound arm, behind the old heading
        headings, states = self.turn_left_at_corner(
            lambda yaw: abs(maze_solver.angle_difference(yaw, came_from)) < 0.3)
        self.assertNotIn(maze_solver.ALIGN_LINE, states)
        sweep = [h for h, s in zip(headings, states) if s == maze_solver.REACQUIRE]
        self.assertTrue(sweep)
        for yaw in sweep:
            self.assertLess(abs(maze_solver.angle_difference(yaw, math.pi / 2)),
                            REACQUIRE_SWEEP_RAD + 0.15)
        self.node.state_start_time -= 3.0
        self.robot.tick()
        self.assertEqual(maze_solver.LINE_LOST, self.node.state)
        self.assertLess(abs(maze_solver.angle_difference(
            self.node.line_lost_anchor[2], math.pi / 2)), 0.1)

    def test_search_after_a_corner_turn_finds_an_arm_a_little_off(self):
        # The new arm is 0.4 rad clockwise of the turn's target.
        target = math.pi / 2 - 0.4
        headings, states = self.turn_left_at_corner(
            lambda yaw: abs(maze_solver.angle_difference(yaw, target)) < 0.15)
        self.assertIn(maze_solver.ALIGN_LINE, states)
        self.assertLess(abs(maze_solver.angle_difference(headings[-1], target)), 0.3)

    def test_search_after_a_u_turn_keeps_the_new_heading(self):
        # MapLoop1 run_p12/p13: after turning round for a teammate with no
        # sensor on black, the search used the pose from before the turn and
        # aimed the robot back at the teammate, off its line.
        self.node.last_centered_pose = self.node.pose
        self.node._start_turn(math.pi, maze_solver.RETURNING, 'UTURN')
        self.robot.set_colours()
        for _ in range(200):
            if self.node.state == maze_solver.REACQUIRE:
                break
            self.robot.tick()
        self.assertEqual(maze_solver.REACQUIRE, self.node.state)
        self.node.state_start_time -= 3.0
        self.robot.tick()
        self.assertEqual(maze_solver.LINE_LOST, self.node.state)
        self.assertLess(abs(maze_solver.angle_difference(
            self.node.line_lost_anchor[2], math.pi)), 0.1)

    def test_line_seen_only_off_heading_is_taken_on_a_second_sweep(self):
        # MapLoop1 run_p13: mbot1, returning, swept a full turn 6 cm from a
        # corner; the line under it ran across its recorded heading, so it
        # gave up and stood still for the rest of the run.
        self.node.last_centered_pose = self.node.pose
        self.node._begin_line_recovery(maze_solver.RETURNING)
        for _ in range(1500):
            if self.node.state != maze_solver.LINE_LOST:
                break
            side = abs(maze_solver.angle_difference(self.node.pose[2], math.pi / 2)) < 0.2
            self.robot.set_colours(black=(side,) * 4)
            self.robot.tick()
        self.assertFalse(self.node.line_search_given_up)
        self.assertEqual(maze_solver.ALIGN_LINE, self.node.state)
        self.assertLess(abs(maze_solver.angle_difference(self.node.pose[2], math.pi / 2)), 0.3)

    def test_second_sweep_at_a_corner_skips_the_short_arm_behind(self):
        # Map1 run_p15: mbot1 turned round at the wall of a 15 cm dead-end
        # arm, right on its corner, facing west where there is no line. The
        # second sweep took the arm behind (seen 0.45 rad off straight back)
        # into the wall again instead of the corner's south arm.
        self.node.last_centered_pose = (0.0, 0.0, math.pi)
        self.node._begin_line_recovery(maze_solver.RETURNING)
        self.node.line_lost_turn_direction = -1  # clockwise: east arm first
        self.node.align_last_side = -1

        def black(yaw):
            behind = abs(maze_solver.angle_difference(yaw, 0.0)) < 0.6
            south = abs(maze_solver.angle_difference(yaw, -math.pi / 2)) < 0.2
            return behind or south
        for _ in range(1500):
            if self.node.state != maze_solver.LINE_LOST:
                break
            self.robot.set_colours(black=(black(self.node.pose[2]),) * 4)
            self.robot.tick()
        self.assertEqual(maze_solver.ALIGN_LINE, self.node.state)
        self.assertLess(abs(maze_solver.angle_difference(
            self.node.pose[2], -math.pi / 2)), 0.3)

    def test_inbound_arm_off_centre_is_not_a_side_branch(self):
        # Offset >= 1.75 cm on the 2.5 cm inbound green arm: one outer sensor
        # touches the arm while an inner sensor is already off it.
        self.node._change_state(maze_solver.APPROACH_JUNCTION)
        self.node.approach_start_distance = self.node.distance_total
        self.robot.set_colours(junction=(True, True, False, False))
        for _ in range(3):
            self.robot.tick()
        self.assertEqual([], self.node.junctions)


if __name__ == '__main__':
    unittest.main()
