"""After the goal: shortcut window, then one planned route per robot."""

import math
import unittest

from mbot2_control.team_coordinator import direction_key, TeamLedger

EAST, NORTH, WEST, SOUTH = (direction_key(a) for a in
                            (0.0, math.pi / 2, math.pi, -math.pi / 2))
HEADING = {EAST: 0.0, NORTH: math.pi / 2, WEST: math.pi, SOUTH: -math.pi / 2}


class GoalPlanTest(unittest.TestCase):
    def setUp(self):
        self.ledger = TeamLedger(match_radius=0.25, shortcut_seconds=15.0)
        self.tokens = 0

    def node(self, x, y, kind='JUNCTION'):
        return self.ledger._junction(float(x), float(y), kind)

    def arm(self, node, key):
        return self.ledger._branch(node, key, HEADING[key])

    def join(self, a, ka, b, kb):
        self.arm(a, ka)['leads_to'] = {'node': b['id'], 'enter_dir': kb}
        self.arm(b, kb)['leads_to'] = {'node': a['id'], 'enter_dir': ka}

    def pose(self, robot, x, y, now=10.0, **extra):
        self.ledger.update_pose({'robot': robot, 'x': x, 'y': y, **extra}, now)

    def ask(self, robot, node, approach, keys, now=10.0):
        self.tokens += 1
        return self.ledger.request_branch({
            'robot': robot, 'request_id': f't{self.tokens}',
            'x': node['x'], 'y': node['y'], 'approach_heading': approach,
            'choices': [{'name': f'k{k}', 'heading': HEADING[k]} for k in keys]}, now)

    def tree(self):
        """S -> A (junction) -> B -> GOAL; mbot1 explores A's north arm."""
        s, a = self.node(-1, 0, 'START'), self.node(0, 0)
        b, goal = self.node(1, 0), self.node(2, 0, 'GOAL')
        self.join(s, EAST, a, WEST)
        self.join(a, EAST, b, WEST)
        self.join(b, EAST, goal, WEST)
        self.arm(a, NORTH)
        self.pose('mbot2', 2.0, 0.0)
        self.pose('mbot1', 0.0, 0.5)
        self.ledger.trails['mbot1'] = (a['id'], NORTH)   # 0.5 m up an unknown arm
        self.ledger.goal = {'robot': 'mbot2', 'x': 2.0, 'y': 0.0}
        return s, a, b, goal

    def tick(self, now, **changes):
        """Re-send every robot's POSE at time now (keeps them alive)."""
        for robot, pose in list(self.ledger.robots.items()):
            fields = {'state': pose['state'], 'returning': pose['returning']}
            fields.update(changes.get(robot, {}))
            x, y = fields.pop('xy', (pose['x'], pose['y']))
            self.pose(robot, x, y, now=now, **fields)
        self.ledger.update_goal_plans(now)

    def plan(self, robot):
        return self.ledger.goal_plan_snapshot(100.0).get(robot)

    def test_window_first_then_route_back_the_way_it_came(self):
        s, a, b, goal = self.tree()
        self.ledger.begin_goal_plans(10.0)
        self.assertEqual('EXPLORE', self.plan('mbot1')['phase'])
        self.assertIsNone(self.plan('mbot2'))  # the finder parks; no plan
        self.pose('mbot1', 0.0, 0.6, now=26.0)
        self.ledger.update_goal_plans(26.0)
        plan = self.plan('mbot1')
        self.assertEqual('ROUTE', plan['phase'])
        self.assertEqual('EXPLORE_TIME_UP', plan['reason'])
        self.assertTrue(plan['turn_back'])  # ahead is unknown
        self.assertEqual([(a['id'], EAST), (b['id'], EAST)],
                         [(step['node'], step['exit_dir']) for step in plan['route']])
        self.assertAlmostEqual(2.6, plan['distance'], places=2)

    def stale_trail_map(self):
        """W -east- J, J -south- D (dead end), J -north- GOAL; trail still W->J."""
        w, j = self.node(-0.8, 0, 'CORNER'), self.node(0, 0)
        d, goal = self.node(0, -0.8, 'DEAD_END'), self.node(0, 0.8, 'GOAL')
        self.join(w, EAST, j, WEST)
        self.join(j, SOUTH, d, NORTH)
        self.join(j, NORTH, goal, SOUTH)
        self.pose('mbot2', 0.0, 0.8)
        self.ledger.goal = {'robot': 'mbot2', 'x': 0.0, 'y': 0.8}
        self.ledger.trails['mbot1'] = (w['id'], EAST)  # never moved on at J
        return w, j, d, goal

    def test_plan_comes_from_the_leg_the_robot_is_on_not_a_stale_trail(self):
        # MapSwarm1 run_p38 r2: mbot5 drove J28-J41 (north-south) with its
        # trail still on J27-J28 (east-west); heading square to that leg
        # flipped its plan with every wobble: 30 turn-backs in 80 s.
        w, j, d, goal = self.stale_trail_map()
        plans = []
        for heading in (-math.pi / 2 + 0.07, -math.pi / 2 - 0.07):
            self.pose('mbot1', 0.0, -0.4, state='FOLLOW', heading=heading)
            best = self.ledger.best_goal_route('mbot1', 10.0)
            plans.append((best['route'][0]['node'], best['turn_back']))
        # Driving south toward the dead end: back north through J, always.
        self.assertEqual([(j['id'], True)] * 2, plans)

    def test_no_turn_back_when_heading_is_square_to_the_leg(self):
        w, j, d, goal = self.stale_trail_map()
        # On the W-J leg its trail names, but facing across it (a sweep).
        self.pose('mbot1', -0.4, 0.0, state='FOLLOW', heading=math.pi / 2 + 0.1)
        self.assertFalse(self.ledger.best_goal_route('mbot1', 10.0)['turn_back'])

    def test_route_uses_merged_map_of_all_robots(self):
        # mbot3 mapped a loop A-north -> C -> D -> goal the finder never drove.
        s, a, b, goal = self.tree()
        c, d = self.node(0, 1), self.node(2, 1)
        self.join(a, NORTH, c, SOUTH)
        self.join(c, EAST, d, WEST)
        self.join(d, SOUTH, goal, NORTH)
        self.pose('mbot3', 1.0, 1.0)
        self.ledger.trails['mbot3'] = (c['id'], EAST)
        self.ledger.begin_goal_plans(10.0)
        self.tick(30.0)
        plan = self.ledger.plans['mbot3']
        # Along the lines from halfway C-D: on via D (1 + 1 m) beats back
        # via C, A, B (1 + 1 + 1 + 1 m).
        self.assertFalse(plan['turn_back'])
        self.assertEqual([d['id']], [step['node'] for step in plan['route']])

    def test_shortcut_found_during_window_ends_it_early(self):
        # Known way to the goal from A is long (A -> B -> E -> goal, 6 m).
        s, a = self.node(-1, 0, 'START'), self.node(0, 0)
        b, e, goal = self.node(0, -2), self.node(2, -2), self.node(2, 0, 'GOAL')
        self.join(s, EAST, a, WEST)
        self.join(a, SOUTH, b, NORTH)
        self.join(b, EAST, e, WEST)
        self.join(e, NORTH, goal, SOUTH)
        self.arm(a, NORTH)
        self.pose('mbot2', 2.0, 0.0)
        self.pose('mbot1', 0.0, 0.5)
        self.ledger.trails['mbot1'] = (a['id'], NORTH)
        self.ledger.goal = {'robot': 'mbot2', 'x': 2.0, 'y': 0.0}
        self.ledger.begin_goal_plans(10.0)
        self.assertEqual('EXPLORE', self.ledger.plans['mbot1']['phase'])
        # mbot1 drives on north and finds C, which links straight to the goal.
        c = self.node(0, 1)
        self.join(a, NORTH, c, SOUTH)
        self.join(c, EAST, goal, NORTH)
        self.tick(12.0, mbot1={'xy': (0.0, 0.8)})
        plan = self.ledger.plans['mbot1']
        self.assertEqual('ROUTE', plan['phase'])
        self.assertEqual('SHORTCUT_FOUND', plan['reason'])
        self.assertFalse(plan['turn_back'])
        self.assertEqual([c['id']], [step['node'] for step in plan['route']])

    def test_explore_window_prefers_new_branch_toward_goal(self):
        s, a, b, goal = self.tree()
        d = self.node(0, 2)
        self.arm(d, EAST)
        self.arm(d, WEST)
        self.join(a, NORTH, d, SOUTH)
        self.ledger.begin_goal_plans(10.0)
        result = self.ask('mbot1', d, math.pi / 2, [EAST, WEST, SOUTH], now=11.0)
        self.assertEqual('EXPLORE_SHORTCUT', result['reason'])
        self.assertEqual(EAST, result['direction'])  # east points at the goal

    def test_no_new_branch_here_ends_window_and_routes_to_goal(self):
        s, a, b, goal = self.tree()
        self.ledger.trails['mbot1'] = (s['id'], EAST)
        self.ledger.begin_goal_plans(10.0)
        result = self.ask('mbot1', b, 0.0, [EAST, WEST], now=11.0)
        # The window ends here and the plan's exit is the answer (same way).
        self.assertIn(result['reason'], ('ROUTE_TO_GOAL', 'PLANNED_ROUTE'))
        self.assertEqual(EAST, result['direction'])
        self.assertEqual('ROUTE', self.ledger.plans['mbot1']['phase'])
        self.assertEqual('NO_SHORTCUT_HERE', self.ledger.plans['mbot1']['reason'])

    def test_route_step_moves_trail_and_replans_from_next_node(self):
        s, a, b, goal = self.tree()
        self.ledger.trails['mbot1'] = (s['id'], EAST)
        self.pose('mbot1', -0.5, 0.0)
        self.ledger.begin_goal_plans(10.0)
        self.tick(30.0)
        first = self.ledger.plans['mbot1']
        self.assertEqual([a['id'], b['id']], [step['node'] for step in first['route']])
        plan_id = first['plan_id']
        self.ledger.route_step({'robot': 'mbot1', 'node': a['id'], 'exit_dir': EAST})
        self.tick(31.0, mbot1={'xy': (0.5, 0.0)})
        plan = self.ledger.plans['mbot1']
        self.assertEqual([b['id']], [step['node'] for step in plan['route']])
        self.assertEqual(plan_id, plan['plan_id'])  # same plan, one step shorter

    def test_pivoting_robot_is_never_told_to_turn_back(self):
        self.tree()
        self.pose('mbot1', 0.0, 0.5, state='JUNCTION_SCAN')
        self.ledger.begin_goal_plans(10.0)
        self.tick(30.0)
        self.assertFalse(self.ledger.plans['mbot1']['turn_back'])

    def routed(self, robot, x, y, heading, returning):
        fields = {'heading': heading, 'returning': returning, 'state': 'RETURNING'}
        self.pose(robot, x, y, **fields)
        self.ledger.begin_goal_plans(10.0)
        self.tick(30.0, **{robot: fields})
        return self.ledger.plans[robot]

    def test_robot_driving_out_of_a_dead_end_is_not_turned_back(self):
        # run_p30 mbot3: out of the dead end below J91 with returning=True,
        # the team took it as driving INTO the dead end and turned it round.
        s, a, b, goal = self.tree()
        dead = self.node(1, -0.6, 'DEAD_END')
        self.join(b, SOUTH, dead, NORTH)
        b['branches'][SOUTH]['status'] = 'BLOCKED'
        self.ledger.trails['mbot1'] = (dead['id'], NORTH)
        plan = self.routed('mbot1', 1.0, -0.3, math.pi / 2, True)
        self.assertFalse(plan['turn_back'])
        self.assertEqual([b['id']], [step['node'] for step in plan['route']])

    def test_robot_driving_into_a_dead_end_is_turned_back(self):
        s, a, b, goal = self.tree()
        dead = self.node(1, -0.6, 'DEAD_END')
        self.join(b, SOUTH, dead, NORTH)
        self.ledger.trails['mbot1'] = (dead['id'], NORTH)
        self.assertTrue(self.routed('mbot1', 1.0, -0.3, -math.pi / 2, True)['turn_back'])

    def test_robot_past_a_corner_turns_back_by_heading_not_flag(self):
        # run_p30 mbot4: west past corner J12 (returning=True) while the goal
        # lies back east through J12: it must turn round; heading east it
        # must not, whatever the flag says.
        s, a, b, goal = self.tree()
        corner = self.node(1, 1, 'CORNER')
        self.join(b, NORTH, corner, SOUTH)
        top = self.node(0, 1)
        self.join(corner, WEST, top, EAST)
        self.ledger.trails['mbot1'] = (corner['id'], WEST)
        self.assertTrue(self.routed('mbot1', 0.5, 1.0, math.pi, True)['turn_back'])
        self.assertFalse(self.routed('mbot1', 0.5, 1.0, 0.0, True)['turn_back'])

    def test_unconnected_robot_gets_no_route_until_map_joins(self):
        s, a, b, goal = self.tree()
        lone = self.node(-3, -3)
        self.ledger.trails['mbot1'] = (lone['id'], NORTH)
        self.pose('mbot1', -3.0, -2.5)
        self.ledger.begin_goal_plans(10.0)
        self.tick(30.0)
        plan = self.ledger.plans['mbot1']
        self.assertEqual('NO_ROUTE', plan['reason'])
        self.assertEqual([], plan['route'])

    def test_parked_robot_drops_its_plan(self):
        self.tree()
        self.ledger.begin_goal_plans(10.0)
        self.pose('mbot1', 1.9, 0.0, now=11.0, state='GOAL_PARKING')
        self.ledger.update_goal_plans(11.0)
        self.assertNotIn('mbot1', self.ledger.plans)

    def test_plans_are_published_in_state(self):
        self.tree()
        self.ledger.begin_goal_plans(10.0)
        state = self.ledger.snapshot(11.0)
        self.assertEqual('EXPLORE', state['goal_plans']['mbot1']['phase'])
        self.assertAlmostEqual(14.0, state['goal_plans']['mbot1']['explore_left'])

    def test_default_window_is_ten_seconds(self):
        self.ledger = TeamLedger(match_radius=0.25)
        self.tree()
        self.ledger.begin_goal_plans(10.0)
        self.tick(19.0)
        self.assertEqual('EXPLORE', self.ledger.plans['mbot1']['phase'])
        self.tick(20.5)
        self.assertEqual('EXPLORE_TIME_UP', self.ledger.plans['mbot1']['reason'])

    def test_window_counts_the_ros_clock_not_the_ledger_clock(self):
        # Sim runs at ~0.4x real time: 15 wall seconds were only ~6 sim
        # seconds of driving (run_p11). The window follows window_now.
        self.tree()
        self.ledger.window_now = 500.0  # sim time; ledger clock is wall time
        self.ledger.begin_goal_plans(10.0)
        self.ledger.window_now = 510.0
        self.tick(40.0)  # 30 wall seconds later, only 10 sim seconds
        self.assertEqual('EXPLORE', self.ledger.plans['mbot1']['phase'])
        self.ledger.window_now = 516.0
        self.tick(41.0)
        self.assertEqual('EXPLORE_TIME_UP', self.ledger.plans['mbot1']['reason'])

    def test_only_way_given_up_to_a_teammate_is_still_routed(self):
        # MapLoop1 run_p11: mbot3 gave way to mbot1 in the only corridor to
        # the goal; the avoided corridor left mbot3 with NO_ROUTE, standing.
        s, a, b, goal = self.tree()
        self.ledger.trails['mbot1'] = (a['id'], EAST)
        self.pose('mbot1', 0.5, 0.0)
        self.ledger.release_branch({'robot': 'mbot1', 'junction_id': a['id'],
                                    'direction': EAST, 'peer': 'mbot3'}, 10.0)
        self.ledger.begin_goal_plans(10.0)
        self.tick(31.0)
        plan = self.ledger.plans['mbot1']
        self.assertNotEqual('NO_ROUTE', plan['reason'])
        self.assertEqual([b['id']], [step['node'] for step in plan['route']])
        # Still avoided for choices where another way exists.
        self.assertTrue(self.ledger._avoided('mbot1', a['id'], EAST, 31.0))

    def test_turning_back_for_the_goal_does_not_block_the_corridor(self):
        s, a, b, goal = self.tree()
        self.ledger.release_branch({'robot': 'mbot1', 'junction_id': a['id'],
                                    'direction': NORTH, 'peer': None}, 10.0)
        self.assertFalse(self.ledger._avoided('mbot1', a['id'], NORTH, 11.0))


class DeadEndNodeTest(unittest.TestCase):
    def test_wall_dead_end_near_corner_is_its_own_node(self):
        ledger = TeamLedger(match_radius=0.2)
        ledger.report_node({'robot': 'r', 'kind': 'START', 'x': 0.0, 'y': 0.0,
                            'approach_heading': 0.0, 'heading': 0.0}, 1.0)
        corner = ledger.report_node({'robot': 'r', 'kind': 'CORNER', 'x': 0.4, 'y': 0.0,
                                     'approach_heading': 0.0,
                                     'exit_heading': math.pi / 2}, 2.0)
        # The robot meets a wall and stops 0.13 m up the new arm.
        dead = ledger.report_node({'robot': 'r', 'kind': 'DEAD_END', 'x': 0.4, 'y': 0.13,
                                   'approach_heading': math.pi / 2}, 3.0)
        self.assertNotEqual(corner['id'], dead['id'])
        self.assertEqual(dead['id'], corner['branches'][NORTH]['leads_to']['node'])
        self.assertEqual(2, len(corner['branches']))  # no phantom arm


class MissedJunctionTest(unittest.TestCase):
    """Seen in Gazebo on Map1: a robot drove straight past a known T junction."""

    def setUp(self):
        self.ledger = TeamLedger(match_radius=0.2)
        led = self.ledger
        led.report_node({'robot': 'r1', 'kind': 'START', 'x': 0.2, 'y': 0.6,
                         'approach_heading': -math.pi / 2, 'heading': -math.pi / 2}, 1.0)
        self.corner = led.report_node({'robot': 'r1', 'kind': 'CORNER', 'x': 0.2, 'y': -0.2,
                                       'approach_heading': -math.pi / 2,
                                       'exit_heading': -math.pi / 2}, 2.0)
        # r1 found T junction J at (0.2, -1.0): N (arrival), E and S arms.
        led.request_branch({'robot': 'r1', 'request_id': 'a', 'x': 0.2, 'y': -1.0,
                            'approach_heading': -math.pi / 2,
                            'choices': [{'name': 'left', 'heading': 0.0},
                                        {'name': 'straight', 'heading': -math.pi / 2}]}, 3.0)
        self.junction = led._junction(0.2, -1.0)

    def test_link_runs_on_through_the_unseen_junction(self):
        led = self.ledger
        led.trails['r2'] = (self.corner['id'], SOUTH)  # r2 leaves the corner southward
        # r2 misses J entirely and next reports a corner 0.8 m further south.
        far = led.report_node({'robot': 'r2', 'kind': 'CORNER', 'x': 0.2, 'y': -1.8,
                               'approach_heading': -math.pi / 2, 'exit_heading': 0.0}, 4.0)
        self.assertEqual([], led.link_conflicts)
        south = self.junction['branches'][SOUTH]
        self.assertEqual(far['id'], south['leads_to']['node'])
        self.assertIn('r2', south['visited_by'])
        # The arm is explored now: nobody gets sent down it again.
        self.assertFalse(led._is_task(self.junction, SOUTH, None, 4.0))

    def test_no_bridge_after_a_turn(self):
        led = self.ledger
        led.trails['r2'] = (self.corner['id'], SOUTH)
        led.report_node({'robot': 'r2', 'kind': 'CORNER', 'x': 0.6, 'y': -1.8,
                         'approach_heading': 0.0, 'exit_heading': -math.pi / 2}, 4.0)
        self.assertEqual(1, len(led.link_conflicts))


class MultiGoalTest(unittest.TestCase):
    """A world with goal_count goals: find all, then each to its nearest."""

    def setUp(self):
        self.ledger = TeamLedger(match_radius=0.25, shortcut_seconds=15.0, goal_count=2)

    def goal(self, robot, x, y, heading=0.0):
        self.ledger.set_goal({'robot': robot, 'x': x, 'y': y, 'approach_heading': heading})

    def test_first_goal_does_not_end_the_search(self):
        self.goal('mbot1', 2.0, 0.0)
        self.assertIsNone(self.ledger.goal)  # one of two: everyone keeps exploring
        self.ledger.begin_goal_plans(10.0)
        self.assertEqual({}, self.ledger.plans)
        state = self.ledger.snapshot(10.0)
        self.assertEqual(2, state['goal_count'])
        self.assertEqual(1, len(state['goals']))

    def test_same_goal_twice_counts_once(self):
        self.goal('mbot1', 2.0, 0.0)
        self.goal('mbot2', 2.2, 0.1)  # first saw it a little further in
        self.assertIsNone(self.ledger.goal)
        self.assertEqual(1, len(self.ledger.goals))
        kinds = [n['kind'] for n in self.ledger.junctions.values()]
        self.assertEqual(1, kinds.count('GOAL'))

    def test_last_goal_found_starts_routing(self):
        self.goal('mbot1', 2.0, 0.0)
        self.goal('mbot2', -2.0, 0.0, heading=math.pi)
        self.assertEqual('mbot2', self.ledger.goal['robot'])  # it parks there
        kinds = [n['kind'] for n in self.ledger.junctions.values()]
        self.assertEqual(2, kinds.count('GOAL'))

    def test_finder_leaving_a_goal_comes_out_the_way_it_went_in(self):
        a = self.ledger._junction(1.0, 0.0)
        self.ledger._branch(a, EAST, 0.0)
        self.ledger.trails['mbot1'] = (a['id'], EAST)
        self.goal('mbot1', 2.0, 0.0, heading=0.0)
        goal = next(n for n in self.ledger.junctions.values() if n['kind'] == 'GOAL')
        self.assertEqual((goal['id'], WEST), self.ledger.trails['mbot1'])
        self.assertEqual(goal['id'], a['branches'][EAST]['leads_to']['node'])

    def test_each_robot_is_routed_to_its_nearest_goal(self):
        # G1 - A - B - C - G2 on one line; mbot3 near A, mbot1 near C.
        led = self.ledger
        nodes = [led._junction(float(x), 0.0) for x in (-1, 0, 1)]
        g1 = led._junction(-2.0, 0.0, 'GOAL')
        g2 = led._junction(2.0, 0.0, 'GOAL')
        chain = [g1] + nodes + [g2]
        for left, right in zip(chain, chain[1:]):
            led._branch(left, EAST, 0.0)['leads_to'] = {'node': right['id'], 'enter_dir': WEST}
            led._branch(right, WEST, math.pi)['leads_to'] = {'node': left['id'],
                                                             'enter_dir': EAST}
        led.goals = [{'robot': 'mbot2', 'x': -2.0, 'y': 0.0},
                     {'robot': 'mbot2', 'x': 2.0, 'y': 0.0}]
        led.goal = dict(led.goals[1])
        led.update_pose({'robot': 'mbot3', 'x': -0.9, 'y': 0.0, 'state': 'FOLLOW'}, 10.0)
        led.update_pose({'robot': 'mbot1', 'x': 0.9, 'y': 0.0, 'state': 'FOLLOW'}, 10.0)
        led.trails['mbot3'] = (nodes[1]['id'], WEST)   # driving west from B
        led.trails['mbot1'] = (nodes[1]['id'], EAST)   # driving east from B
        led.begin_goal_plans(10.0)
        for robot in ('mbot1', 'mbot3'):
            led.plans[robot]['explore_until'] = 0.0
        led.update_goal_plans(11.0)
        self.assertEqual(g1['id'], self._end(led.plans['mbot3']))
        self.assertEqual(g2['id'], self._end(led.plans['mbot1']))
        self.assertAlmostEqual(1.1, led.plans['mbot3']['distance'], places=2)

    def _end(self, plan):
        last = plan['route'][-1]
        node = self.ledger.junctions[last['node']]
        return node['branches'][last['exit_dir']]['leads_to']['node']


if __name__ == '__main__':
    unittest.main()
