"""Start-box leader from the launch parameter, and the wall-clock POSE heartbeat."""

import unittest
from unittest import mock

import rclpy
from rclpy.parameter import Parameter

from mbot2_control import maze_solver
from mbot2_control.maze_solver import MazeSolver

PEER_AHEAD = {'mbot1': {'x': -1.95, 'y': -1.25, 'state': maze_solver.SEARCH}}


class StartLeaderTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def make(self, start_leader=None):
        overrides = [Parameter('junction_color', value='black'),
                     Parameter('team_enabled', value=True)]
        if start_leader is not None:
            overrides.append(Parameter('start_leader', value=start_leader))
        node = MazeSolver(parameter_overrides=overrides)
        self.addCleanup(node.destroy_node)
        node._update_pose(-2.2, -1.25, 0.0)
        node.use_ground_truth = True
        return node

    def test_param_false_waits_even_when_team_map_shows_no_peer(self):
        node = self.make(False)
        node.team_peers = {}  # mbot1 dropped out of the team state
        self.assertTrue(node._start_gate_closed())
        self.assertEqual('quest', node.start_role)

    def test_param_true_leads_even_with_a_peer_ahead(self):
        node = self.make(True)
        node.team_peers = dict(PEER_AHEAD)
        self.assertFalse(node._start_gate_closed())
        self.assertEqual('leader', node.start_role)

    def test_unset_keeps_the_team_map_heuristic(self):
        node = self.make()
        node.team_peers = {}
        self.assertFalse(node._start_gate_closed())
        node = self.make()
        node.team_peers = dict(PEER_AHEAD)
        self.assertTrue(node._start_gate_closed())

    def test_param_still_decides_after_a_reset(self):
        node = self.make(False)
        node.team_peers = {}
        node._start_gate_closed()
        node._on_team_reset(mock.Mock(data='{"phase":"stop","reset_id":"a"}'))
        self.assertIsNone(node.start_role)
        node._update_pose(-2.2, -1.25, 0.0)
        node.team_peers = {}
        self.assertTrue(node._start_gate_closed())
        self.assertEqual('quest', node.start_role)

    def test_heartbeat_sends_pose_on_wall_clock_without_ticks(self):
        node = self.make()
        sent = []
        node._team_report = sent.append
        node.last_team_pose_at = 0.0
        node._pose_heartbeat()
        self.assertEqual(['POSE'], [m['type'] for m in sent])
        node._pose_heartbeat()  # within 0.5 s: no second report
        self.assertEqual(1, len(sent))

    def test_heartbeat_silent_while_resting(self):
        node = self.make()
        sent = []
        node._team_report = sent.append
        node.last_team_pose_at = 0.0
        node.resting = True
        node._pose_heartbeat()
        self.assertEqual([], sent)
