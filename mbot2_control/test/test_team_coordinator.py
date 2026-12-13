"""Small deterministic checks for the multi-robot branch ledger."""

import math
import unittest

from mbot2_control.team_coordinator import TeamLedger


def request(robot, token, x=-2.0, y=0.0):
    return {
        'robot': robot, 'request_id': token, 'x': x, 'y': y,
        'choices': [
            {'name': 'straight', 'heading': 0.0},
            {'name': 'left', 'heading': math.pi / 2},
        ],
    }


class TeamLedgerTest(unittest.TestCase):
    def setUp(self):
        self.ledger = TeamLedger()
        self.ledger.update_pose({'robot': 'mbot1', 'x': -2, 'y': 0}, 10.0)
        self.ledger.update_pose({'robot': 'mbot2', 'x': -2, 'y': 0}, 10.0)

    def test_two_robots_choose_distinct_branches(self):
        first = self.ledger.request_branch(request('mbot1', 'a'), 10.0)
        second = self.ledger.request_branch(request('mbot2', 'b', -2.1), 10.0)
        self.assertEqual('straight', first['choice'])
        self.assertEqual('left', second['choice'])
        self.assertEqual(first['junction_id'], second['junction_id'])
        self.assertEqual(first['junction_x'], second['junction_x'])
        self.assertEqual(first['junction_y'], second['junction_y'])

    def test_decision_names_world_entry_and_exit_directions(self):
        report = request('mbot1', 'cardinal')
        report['approach_heading'] = -math.pi / 2
        report['choices'] = [{'name': 'left', 'heading': 2 * math.pi}]

        result = self.ledger.request_branch(report, 10.0)

        self.assertEqual('S', result['approach_cardinal'])
        self.assertEqual('E', result['exit_cardinal'])
        self.assertIsNone(result['next_node_id'])

    def test_snapshot_passes_on_dead_end_and_back_out_flags(self):
        # Teammates read these from /maze_team/state to settle head-on meetings.
        self.ledger.update_pose({'robot': 'mbot1', 'x': -2, 'y': 0,
                                 'dead_end_behind': True, 'backing_out': True}, 11.0)
        robots = self.ledger.snapshot(11.0)['robots']
        self.assertTrue(robots['mbot1']['dead_end_behind'])
        self.assertTrue(robots['mbot1']['backing_out'])
        self.assertFalse(robots['mbot2']['dead_end_behind'])
        self.assertFalse(robots['mbot2']['backing_out'])

    def test_snapshot_passes_on_who_a_robot_dodges_for(self):
        # The robot dodged for waits longer instead of turning back (seed7 p48).
        self.ledger.update_pose({'robot': 'mbot1', 'x': -2, 'y': 0,
                                 'dodging_for': 'mbot2'}, 11.0)
        robots = self.ledger.snapshot(11.0)['robots']
        self.assertEqual('mbot2', robots['mbot1']['dodging_for'])
        self.assertIsNone(robots['mbot2']['dodging_for'])

    def test_duplicate_request_is_idempotent(self):
        first = self.ledger.request_branch(request('mbot1', 'a'), 10.0)
        repeat = self.ledger.request_branch(request('mbot1', 'a'), 11.0)
        self.assertEqual(first, repeat)

    def test_late_camera_detection_still_matches_same_junction(self):
        first = self.ledger.request_branch(
            request('mbot1', 'near', -2.0, 3.05), 10.0)
        second = self.ledger.request_branch(
            request('mbot2', 'late', -2.0, 3.82), 10.0)
        self.assertEqual(first['junction_id'], second['junction_id'])

    def test_grid_map_keeps_neighbouring_junctions_apart(self):
        # mbot2_seed7_maze has junctions on a 0.5 m grid.
        ledger = TeamLedger(match_radius=0.25)
        ledger.update_pose({'robot': 'mbot1', 'x': -1.25, 'y': -1.25}, 10.0)
        first = ledger.request_branch(
            request('mbot1', 'a', -1.25, -1.25), 10.0)
        second = ledger.request_branch(
            request('mbot1', 'b', -0.75, -1.25), 10.0)
        self.assertNotEqual(first['junction_id'], second['junction_id'])
        self.assertAlmostEqual(-0.75, second['junction_x'])

    def test_blocked_branch_is_not_assigned_again(self):
        first = self.ledger.request_branch(request('mbot1', 'a'), 10.0)
        self.ledger.block_branch({'robot': 'mbot1',
                                  'junction_id': first['junction_id'],
                                  'direction': first['direction']})
        second = self.ledger.request_branch(request('mbot2', 'b'), 10.0)
        self.assertEqual('left', second['choice'])

    def test_disconnected_goal_allows_exploration_without_heading_bias(self):
        self.ledger.set_goal({'robot': 'mbot3', 'x': -2, 'y': 5})
        result = self.ledger.request_branch(request('mbot1', 'a'), 10.0)
        self.assertEqual('straight', result['choice'])
        self.assertEqual('EXPLORE_GOAL_CONNECTION', result['reason'])

    def test_stale_claim_can_be_reused(self):
        self.ledger.request_branch(request('mbot1', 'a'), 10.0)
        result = self.ledger.request_branch(request('mbot2', 'b'), 20.0)
        self.assertEqual('straight', result['choice'])

    def test_peer_state_is_shared_for_yield_priority(self):
        self.ledger.update_pose({
            'robot': 'mbot1', 'x': -2.0, 'y': 2.5,
            'heading': math.pi / 2, 'state': 'YIELDING'}, 12.0)
        peer = self.ledger.snapshot(12.0)['robots']['mbot1']
        self.assertEqual('YIELDING', peer['state'])
        self.assertAlmostEqual(math.pi / 2, peer['heading'])


class ArmHeadingTest(unittest.TestCase):
    def test_arm_far_off_its_cardinal_direction_is_stored_cardinal(self):
        # Map1_Walled run_p38 r2: J41's east arm stored at -0.54 rad sent
        # mbot1 off the line on its route to the goal.
        node = {'branches': {}}
        self.assertEqual(0.0, TeamLedger._branch(node, 0, -0.54)['heading'])
        south = TeamLedger._branch(node, 3, -math.pi / 2 - 0.5)['heading']
        self.assertAlmostEqual(0.0, math.sin(south) + 1.0)  # straight south

    def test_arm_close_to_its_cardinal_direction_keeps_the_measure(self):
        node = {'branches': {}}
        self.assertEqual(0.2, TeamLedger._branch(node, 0, 0.2)['heading'])
        self.assertEqual(math.pi - 0.3, TeamLedger._branch(node, 2, math.pi - 0.3)['heading'])


if __name__ == '__main__':
    unittest.main()
