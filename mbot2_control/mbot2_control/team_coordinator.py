"""Coordinate branch reservations and goal announcements for a small robot team.

The wire format is JSON in std_msgs/String. The ledger is deliberately free of
ROS imports so its decisions can be unit-tested without Gazebo or ROS running.
"""

import json
import time
import uuid
from datetime import datetime, timezone

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


from .coordinator_parts.config import (  # noqa: F401 - public constants for callers
    MATCH_RADIUS_M,
    PEER_TIMEOUT_SECONDS,
    JUNCTION_REACHED_M,
    JUNCTION_PASSED_M,
    REASSIGN_MARGIN_M,
    DIRECTION_SECTORS,
    direction_key,
)


from .coordinator_parts.map_assignments import MapAssignmentsMixin
from .coordinator_parts.branch_routes import BranchRoutesMixin
from .coordinator_parts.encounters import EncountersMixin
from .coordinator_parts.goal_state import GoalStateMixin
from .coordinator_parts.goal_plan import GoalPlanMixin, SHORTCUT_SECONDS


class TeamLedger(MapAssignmentsMixin, BranchRoutesMixin, EncountersMixin, GoalStateMixin,
                 GoalPlanMixin):
    """Shared, observation-based junction/branch ledger; no preloaded maze."""

    def __init__(self, match_radius=MATCH_RADIUS_M, shortcut_seconds=SHORTCUT_SECONDS,
                 goal_count=1):
        self.match_radius = match_radius
        # The world has this many goals. Every goal found is kept in ``goals``;
        # ``goal`` stays None (the team keeps exploring) until all are found.
        # Then each robot is routed to the goal nearest to it along the lines.
        self.goal_count = max(1, int(goal_count))
        self.goals = []
        # After the goal: how long each robot looks for a shortcut first.
        self.shortcut_seconds = shortcut_seconds
        self.goal_found_at = None
        # Clock for the post-goal shortcut window (see goal_plan.py); None = use now.
        self.window_now = None
        self.plans = {}
        self.junctions = {}
        self.next_junction_id = 1
        self.next_route_order = 1
        self.robots = {}
        self.goal = None
        self._routing_revision = 0
        self._routing_signature = None
        self.decisions = {}
        # Shared map: where each robot left its last node, and links that
        # contradicted an earlier one (kept out of the map, reported).
        self.trails = {}
        self.link_conflicts = []
        # Head-on encounters: who hides where, and who waits for whom.
        self.encounters = {}
        self.next_encounter_id = 1
        # Corridors a robot gave up to a teammate it met head-on.
        self.avoid = {}
        # (Junction ID, direction) of the unknown branch a robot is heading toward.
        self.frontier_claims = {}
        # Trail before each granted request, restored if it is cancelled.
        self.request_trails = {}
        # Quests: unexplored branch the team reserved for each idle robot
        # (robots in the start box leave only once they have one).
        self.assignments = {}
        # Idle robots waiting near unfinished junctions (TOWARD_STANDBY):
        # robot -> (unfinished junction ID, junction ID it waits at).
        self.standby_claims = {}
        # Robots that have stood at a junction: the next one may leave START.
        self.junction_reached = set()


class TeamCoordinator(Node):
    def __init__(self):
        super().__init__('maze_team_coordinator')
        self.run_id = uuid.uuid4().hex
        self.run_started_at = datetime.now(timezone.utc).isoformat()
        self.declare_parameter('junction_match_radius', MATCH_RADIUS_M)
        self.declare_parameter('shortcut_explore_seconds', SHORTCUT_SECONDS)
        self.declare_parameter('goal_count', 1)
        self.ledger = self._new_ledger()
        self.handled_resets = set()
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.decision_pub = self.create_publisher(String, '/maze_team/decision', qos)
        self.state_pub = self.create_publisher(String, '/maze_team/state', qos)
        self.create_subscription(String, '/maze_team/report', self._on_report, 50)
        reset_qos = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/maze_team/reset', self._on_reset, reset_qos)
        # Wall clock even with use_sim_time: robots judge the team map fresh
        # by wall time (TEAM_MAP_FRESH_SECONDS = 1.0), and at 0.36x real time
        # a sim-time 0.5 s timer would publish only every ~1.4 s.
        self.create_timer(0.5, self._publish_state,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Team coordinator ready: branch reservations and shared goal')

    def _new_ledger(self):
        return TeamLedger(
            float(self.get_parameter('junction_match_radius').value),
            float(self.get_parameter('shortcut_explore_seconds').value),
            int(self.get_parameter('goal_count').value))

    def _on_reset(self, msg):
        """Sim reset: `stop` starts a new run (empty ledger, new run_id)."""
        try:
            data = json.loads(msg.data)
            phase = data['phase']
            key = (str(data['reset_id']), phase)
        except (ValueError, TypeError, KeyError):
            return
        if phase != 'stop' or key in self.handled_resets:
            return  # `go` needs nothing here; a repeated stop is not redone
        self.handled_resets.add(key)
        self.ledger = self._new_ledger()
        self.run_id = uuid.uuid4().hex
        self.run_started_at = datetime.now(timezone.utc).isoformat()
        self._publish_state()
        self.get_logger().info(f'รีเซ็ต {key[0]}: เริ่มรอบใหม่ run_id={self.run_id}')

    def _publish_orders(self, orders):
        for order in orders:
            self._publish(self.decision_pub, order)
            self.get_logger().info(
                f"{order['type']} -> {order['robot']} (encounter {order['encounter']})")
        if orders:
            self._publish_state()

    def _publish(self, publisher, payload):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        publisher.publish(msg)

    def _on_report(self, msg):
        try:
            report = json.loads(msg.data)
            kind = report['type']
            now = time.monotonic()
            self.ledger.window_now = self._window_now()
            if kind == 'POSE':
                self.ledger.update_pose(report, now)
                self._publish_orders(self.ledger.check_clear(now))
            elif kind == 'HEAD_ON':
                self._publish_orders(
                    self.ledger.head_on(report['robot'], report['peer'], now))
            elif kind == 'HIDDEN':
                self._publish_orders(self.ledger.hidden(report['robot']))
            elif kind == 'RELEASE_BRANCH':
                self.ledger.release_branch(report, now)
                self._publish_state()
            elif kind == 'BRANCH_REQUEST':
                result = self.ledger.request_branch(report, now)
                self._publish(self.decision_pub, {
                    **result,
                    'run_id': self.run_id,
                    'run_started_at': self.run_started_at,
                })
                self.get_logger().debug(
                    f"{result['robot']} at J{result['junction_id']}: "
                    f"{result['choice']} (shared={result.get('shared', False)})")
                self._publish_state()
            elif kind == 'BLOCKED':
                self.ledger.block_branch(report)
                self._publish_state()
            elif kind == 'RETRY_BRANCH':
                self.ledger.retry_branch(report)
                self._publish_state()
            elif kind == 'CANCEL_BRANCH':
                self.ledger.cancel_branch(report)
                self._publish_state()
            elif kind == 'NODE':
                conflicts = len(self.ledger.link_conflicts)
                self.ledger.report_node(report, now)
                for line in self.ledger.link_conflicts[conflicts:]:
                    self.get_logger().warning(f'map link ignored: {line}')
                self._publish_state()
            elif kind == 'ROUTE_STEP':
                self.ledger.route_step(report)
            elif kind == 'GOAL':
                first = self.ledger.goal is None
                self.ledger.set_goal(report)
                if first:
                    # Every robot explores briefly for a shortcut, then gets
                    # its own route in /maze_team/state (goal_plans).
                    self.ledger.begin_goal_plans(now)
                self._publish_state()
                self.get_logger().info(
                    f"Goal reported by {report['robot']}: "
                    f"{len(self.ledger.goals)}/{self.ledger.goal_count} found")
        except (KeyError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f'Ignoring malformed team report: {exc}')

    def _window_now(self):
        # ROS clock: sim time when launched with use_sim_time, wall time otherwise.
        return self.get_clock().now().nanoseconds / 1e9

    def _publish_state(self):
        now = time.monotonic()
        self.ledger.window_now = self._window_now()
        before = {robot: (plan['phase'], plan['plan_id'])
                  for robot, plan in self.ledger.plans.items()}
        self.ledger.update_goal_plans(now)
        for robot, plan in self.ledger.plans.items():
            if before.get(robot) != (plan['phase'], plan['plan_id']):
                nodes = ' -> '.join(f"J{step['node']}" for step in plan['route'])
                self.get_logger().info(
                    f"goal plan {robot}: {plan['phase']} ({plan['reason']}) "
                    f"turn_back={plan.get('turn_back', False)} route: {nodes or '-'}")
        self._publish(self.state_pub, {
            **self.ledger.snapshot(time.monotonic()),
            'map_frame': {'east': '+x', 'north': '+y', 'distance_unit': 'm'},
            'run_id': self.run_id,
            'run_started_at': self.run_started_at,
        })


def main(args=None):
    rclpy.init(args=args)
    node = TeamCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
