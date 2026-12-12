"""Sim reset (R1-R5) without Gazebo: state clearing, protocol and sim_reset node."""

import ast
import inspect
import json
import textwrap
import time
import unittest
from unittest import mock

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from std_msgs.msg import String

from mbot2_control.maze_solver import MazeSolver
from mbot2_control.sim_reset import SimReset
from mbot2_control.team_coordinator import TeamCoordinator, TeamLedger

_UNSET = object()
# Per-run fields that legitimately differ between two fresh nodes.
_VOLATILE = {'run_id', 'state_start_time'}
# Fields that are not per-run state: protocol bookkeeping, parameters, ROS handles.
_NOT_RUN_STATE = {
    'resting', 'rest_reset_id', 'rest_since', 'rest_go_at', 'rest_warned',
    'handled_resets', 'team_run_id', 'ignore_run_id', 'ignore_until',
    'goal_count', 'driveover_junctions', 'team_enabled', 'use_ground_truth',
    'head_on_hiding', 'spawn_pose', 'robot_id', 'junction_choice', 'team_pub',
    'cmd_pub', 'trail_pub', 'timer', 'sensors', 'black_mode', 'ultrasonic',
    'encoder', 'start_leader', 'pose_heartbeat',
}


def run_state_names():
    source = textwrap.dedent(inspect.getsource(MazeSolver._init_run_state))
    return {n.attr for n in ast.walk(ast.parse(source))
            if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)
            and isinstance(n.value, ast.Name) and n.value.id == 'self'}


def msg(payload):
    m = String()
    m.data = json.dumps(payload)
    return m


class LedgerResetTest(unittest.TestCase):
    def test_new_ledger_after_stop_equals_fresh_ledger(self):
        ledger = TeamLedger(0.2, 30.0, 2)
        ledger.update_pose({'robot': 'mbot1', 'x': 1.0, 'y': 2.0, 'heading': 0.0}, 5.0)
        ledger.set_goal({'robot': 'mbot1', 'x': 3.0, 'y': 3.0})
        self.assertNotEqual(TeamLedger(0.2, 30.0, 2).snapshot(9.0), ledger.snapshot(9.0))
        self.assertEqual(TeamLedger(0.2, 30.0, 2).snapshot(9.0),
                         TeamLedger(0.2, 30.0, 2).snapshot(9.0))


class CoordinatorResetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_stop_gives_new_run_id_and_empty_ledger_once(self):
        node = TeamCoordinator()
        published = []
        node._publish = lambda pub, payload: published.append(payload)
        try:
            node._on_report(msg({'type': 'POSE', 'robot': 'mbot1', 'x': 1.0, 'y': 1.0,
                                 'heading': 0.0}))
            self.assertIn('mbot1', node.ledger.robots)
            old = node.run_id
            node._on_reset(msg({'phase': 'stop', 'reset_id': 'r1'}))
            self.assertNotEqual(old, node.run_id)
            self.assertEqual({}, node.ledger.robots)
            self.assertEqual(node.run_id, published[-1]['run_id'])
            new = node.run_id
            node._on_reset(msg({'phase': 'stop', 'reset_id': 'r1'}))  # duplicate
            node._on_reset(msg({'phase': 'go', 'reset_id': 'r1'}))
            node._on_reset(msg({'phase': 'stop'}))  # malformed
            self.assertEqual(new, node.run_id)
        finally:
            node.destroy_node()


class SolverResetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def make(self):
        node = MazeSolver(parameter_overrides=[Parameter('junction_color', value='black')])
        self.addCleanup(node.destroy_node)
        return node

    def test_every_instance_field_is_run_state_or_listed(self):
        node = self.make()
        plain = Node.__new__(Node)
        Node.__init__(plain, 'plain_node_for_test')
        self.addCleanup(plain.destroy_node)
        unknown = set(vars(node)) - run_state_names() - _NOT_RUN_STATE - set(vars(plain))
        self.assertEqual(set(), unknown)

    def test_every_field_assigned_anywhere_is_cleared_by_reset(self):
        import glob
        import os
        import mbot2_control
        root = os.path.dirname(mbot2_control.__file__)
        stored = set()
        for path in glob.glob(os.path.join(root, 'solver_parts', '*.py')) + [
                os.path.join(root, 'maze_solver.py')]:
            with open(path) as handle:
                for n in ast.walk(ast.parse(handle.read())):
                    if (isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)
                            and isinstance(n.value, ast.Name) and n.value.id == 'self'):
                        stored.add(n.attr)
        self.assertEqual(set(), stored - run_state_names() - _NOT_RUN_STATE)

    def test_reset_after_dirty_run_equals_fresh_node(self):
        node = self.make()
        fresh = self.make()
        names = run_state_names()
        for name in names:
            setattr(node, name, _UNSET)
        node.resting = False
        node._on_team_reset(msg({'phase': 'stop', 'reset_id': 'a'}))
        diff = {n for n in names - _VOLATILE
                if getattr(node, n) != getattr(fresh, n)}
        self.assertEqual(set(), diff)
        self.assertNotEqual(node.run_id, fresh.run_id)
        self.assertTrue(node.resting)

    def test_rest_publishes_zero_and_go_waits_release_delay(self):
        node = self.make()
        sent = []
        node.cmd_pub = mock.Mock(publish=sent.append)
        clock = [100.0]
        with mock.patch.object(time, 'monotonic', lambda: clock[0]):
            node._on_team_reset(msg({'phase': 'stop', 'reset_id': 'a'}))
            self.assertTrue(node._reset_rest_tick())
            node._on_team_reset(msg({'phase': 'go', 'reset_id': 'zzz',
                                     'release_delay_s': {node.robot_id: 0.0}}))
            self.assertTrue(node._reset_rest_tick())  # wrong id ignored
            node._on_team_reset(msg({'phase': 'go', 'reset_id': 'a',
                                     'release_delay_s': {node.robot_id: 8.0}}))
            clock[0] += 7.9
            self.assertTrue(node._reset_rest_tick())
            clock[0] += 0.2
            self.assertFalse(node._reset_rest_tick())
            self.assertFalse(node.resting)
        self.assertTrue(sent)
        self.assertTrue(all(t.linear.x == 0.0 and t.angular.z == 0.0 for t in sent))

    def test_no_go_keeps_resting(self):
        node = self.make()
        clock = [100.0]
        with mock.patch.object(time, 'monotonic', lambda: clock[0]):
            node._on_team_reset(msg({'phase': 'stop', 'reset_id': 'a'}))
            clock[0] += 120.0
            self.assertTrue(node._reset_rest_tick())
            self.assertTrue(node.resting)

    def test_old_run_id_state_dropped_new_accepted(self):
        node = self.make()
        node._on_team_state(msg({'run_id': 'old', 'goal': None, 'junctions': [{'id': 1}]}))
        self.assertEqual([{'id': 1}], node.team_nodes)
        node._on_team_reset(msg({'phase': 'stop', 'reset_id': 'a'}))
        self.assertEqual([], node.team_nodes)
        node._on_team_state(msg({'run_id': 'old', 'junctions': [{'id': 1}]}))
        self.assertEqual([], node.team_nodes)
        node._on_team_state(msg({'run_id': 'new', 'junctions': [{'id': 9}]}))
        self.assertEqual([{'id': 9}], node.team_nodes)


class FakeClient:
    def __init__(self, outcomes, node):
        self.outcomes = list(outcomes)
        self.calls = []
        self.node = node

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.calls.append(request.entity.name)
        future = Future()
        outcome = self.outcomes.pop(0)
        if outcome == 'ok':
            future.set_result(mock.Mock(success=True))
        elif outcome == 'fail':
            future.set_result(mock.Mock(success=False))
        return future  # 'hang': never completes


class SimResetNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def make(self, outcomes):
        node = SimReset.__new__(SimReset)
        Node.__init__(node, 'sim_reset_under_test')
        self.addCleanup(node.destroy_node)
        from rclpy.callback_groups import ReentrantCallbackGroup
        node.group = ReentrantCallbackGroup()
        node.names = ['mbot1', 'mbot2', 'mbot3']
        node.spawns = {n: (float(i), 0.0, 0.0) for i, n in enumerate(node.names)}
        node.spawn_z = 0.06
        node.release_delay = {'mbot1': 0.0, 'mbot2': 8.0, 'mbot3': 16.0}
        node.busy = False
        node.steady = Clock(clock_type=ClockType.STEADY_TIME)
        node.published = []
        node.listeners = 4  # three solvers + the coordinator
        node.reset_pub = mock.Mock(
            publish=lambda m: node.published.append(json.loads(m.data)),
            get_subscription_count=lambda: node.listeners)
        node.client = FakeClient(outcomes, node)
        return node

    def call(self, node, timeout=8.0):
        """Run the async handler on a MultiThreadedExecutor like the real node."""
        results = []

        async def go():
            response = mock.Mock()
            results.append(await node._on_reset(mock.Mock(), response))

        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        task = executor.create_task(go())
        deadline = time.monotonic() + timeout
        while not task.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        executor.shutdown()
        self.assertTrue(task.done(), 'handler did not finish')
        return results[0]

    def test_success_moves_last_robot_first_then_go(self):
        node = self.make(['ok', 'ok', 'ok'])
        response = self.call(node)
        self.assertTrue(response.success)
        self.assertEqual(['mbot3', 'mbot2', 'mbot1'], node.client.calls)
        self.assertEqual(['stop', 'go'], [p['phase'] for p in node.published])
        self.assertEqual(node.published[0]['reset_id'], node.published[1]['reset_id'])
        self.assertEqual({'mbot1': 0.0, 'mbot2': 8.0, 'mbot3': 16.0},
                         node.published[1]['release_delay_s'])
        self.assertFalse(node.busy)

    def test_one_failure_publishes_no_go(self):
        node = self.make(['ok', 'fail'])
        response = self.call(node)
        self.assertFalse(response.success)
        self.assertEqual('set_pose mbot2 ไม่สำเร็จ', response.message)
        self.assertEqual(['stop'], [p['phase'] for p in node.published])
        self.assertFalse(node.busy)

    def test_timeout_publishes_no_go(self):
        node = self.make(['hang'])
        with mock.patch('mbot2_control.sim_reset.SET_POSE_TIMEOUT_SECONDS', 0.3):
            response = self.call(node)
        self.assertFalse(response.success)
        self.assertEqual(['stop'], [p['phase'] for p in node.published])

    def test_second_call_while_busy_is_rejected(self):
        node = self.make([])
        node.busy = True
        response = self.call(node)
        self.assertFalse(response.success)
        self.assertEqual('busy', response.message)
        self.assertEqual([], node.published)

    def test_waits_use_steady_clock_not_sim_time(self):
        node = self.make(['ok', 'ok', 'ok'])
        clocks = []
        real = node.create_timer

        def spy(*args, **kwargs):
            clocks.append(kwargs.get('clock'))
            return real(*args, **kwargs)

        node.create_timer = spy
        self.assertTrue(self.call(node).success)
        self.assertTrue(clocks)
        self.assertTrue(all(c is not None and c.clock_type == ClockType.STEADY_TIME
                            for c in clocks))

    def test_real_node_uses_steady_clock(self):
        node = SimReset()
        self.addCleanup(node.destroy_node)
        self.assertEqual(ClockType.STEADY_TIME, node.steady.clock_type)

    def test_total_deadline_exceeded_publishes_no_go(self):
        node = self.make(['ok', 'ok', 'ok'])
        with mock.patch('mbot2_control.sim_reset.TOTAL_DEADLINE_SECONDS', 0.2):
            response = self.call(node)  # settle (0.5 s) alone overruns it
        self.assertFalse(response.success)
        self.assertEqual(['stop'], [p['phase'] for p in node.published])
        self.assertEqual([], node.client.calls)
        self.assertFalse(node.busy)

    def test_missing_listener_refuses_before_stopping_anything(self):
        node = self.make([])
        node.listeners = 3  # the last solver has not started yet
        response = self.call(node)
        self.assertFalse(response.success)
        self.assertEqual('หุ่นยังออกไม่ครบ', response.message)
        self.assertEqual([], node.published)
        self.assertEqual([], node.client.calls)
        self.assertFalse(node.busy)
