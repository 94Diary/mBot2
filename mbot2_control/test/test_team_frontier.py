"""Released corridors and steering toward unexplored branches or the goal."""

import math
import unittest

from mbot2_control.team_coordinator import direction_key, TeamLedger

EAST, NORTH, WEST, SOUTH = (direction_key(a) for a in
                            (0.0, math.pi / 2, math.pi, -math.pi / 2))
HEADING = {EAST: 0.0, NORTH: math.pi / 2, WEST: math.pi, SOUTH: -math.pi / 2}


class TeamFrontierTest(unittest.TestCase):
    def setUp(self):
        self.ledger = TeamLedger(match_radius=0.25)
        for robot in ('mbot1', 'mbot2'):
            self.ledger.update_pose({'robot': robot, 'x': 0.0, 'y': 0.0}, 10.0)
        self.tokens = 0

    def node(self, x, y, kind='JUNCTION'):
        return self.ledger._junction(float(x), float(y), kind)

    def arm(self, node, key, visited=(), status='OPEN'):
        branch = self.ledger._branch(node, key, HEADING[key])
        branch['visited_by'] = list(visited)
        branch['status'] = status
        return branch

    def join(self, a, ka, b, kb):
        self.arm(a, ka)['leads_to'] = {'node': b['id'], 'enter_dir': kb}
        self.arm(b, kb)['leads_to'] = {'node': a['id'], 'enter_dir': ka}

    def ask(self, robot, node, approach, keys, now=10.0):
        self.tokens += 1
        return self.ledger.request_branch({
            'robot': robot, 'request_id': f't{self.tokens}',
            'x': node['x'], 'y': node['y'], 'approach_heading': approach,
            'choices': [{'name': f'k{k}', 'heading': HEADING[k]} for k in keys]}, now)

    # Task 1 ---------------------------------------------------------------

    def release(self, robot, node, key, peer='mbot2', now=10.0):
        self.ledger.release_branch({'robot': robot, 'junction_id': node['id'],
                                    'direction': key, 'peer': peer}, now)

    def test_idle_moves_to_newer_known_junction_then_waits(self):
        start = self.node(-1, 0, 'START')
        near, far = self.node(0, 0), self.node(1, 0)
        self.join(start, EAST, near, WEST)
        self.join(near, EAST, far, WEST)
        result = self.ask('mbot1', near, 0.0, [WEST, EAST])
        self.assertEqual('TOWARD_WAITING_JUNCTION', result['reason'])
        self.assertEqual(EAST, result['direction'])
        result = self.ask('mbot1', far, 0.0, [WEST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])
        self.assertIsNone(result['choice'])

    def test_idle_does_not_route_back_via_start(self):
        near = self.node(0, 0)
        start = self.node(-1, 0, 'START')
        far = self.node(-2, 0)
        self.join(start, EAST, near, WEST)
        self.join(start, WEST, far, EAST)
        self.assertIsNone(self.ask('mbot1', near, 0.0, [WEST])['choice'])

    def test_release_keeps_visited(self):
        j = self.node(0, 0)
        first = self.ask('mbot1', j, 0.0, [EAST, NORTH])
        self.release('mbot1', j, first['direction'])
        branch = j['branches'][first['direction']]
        self.assertIsNone(branch['owner'])
        self.assertEqual('OPEN', branch['status'])
        self.assertIn('mbot1', branch['visited_by'])

    def test_released_branch_avoided(self):
        j = self.node(0, 0)
        self.arm(j, NORTH, visited=['mbot2'])
        self.release('mbot1', j, EAST)
        result = self.ask('mbot1', j, math.pi, [EAST, NORTH])
        self.assertEqual(NORTH, result['direction'])

    def test_waits_if_only_branch_is_temporarily_avoided(self):
        j = self.node(0, 0)
        self.release('mbot1', j, EAST)
        result = self.ask('mbot1', j, math.pi, [EAST])
        self.assertIsNone(result['choice'])

    def test_release_keeps_teammates_claim(self):
        j = self.node(0, 0)
        branch = self.arm(j, EAST, visited=['mbot2'])
        branch['owner'], branch['status'] = 'mbot2', 'CLAIMED'
        self.release('mbot1', j, EAST)
        self.assertEqual('mbot2', branch['owner'])
        self.assertEqual('CLAIMED', branch['status'])

    def test_avoid_cleared_when_peer_moves_on(self):
        j, k = self.node(0, 0), self.node(1, 0)
        self.ledger.trails['mbot2'] = (k['id'], WEST)
        self.arm(j, NORTH, visited=['mbot2'])
        self.release('mbot1', j, EAST)
        self.ledger.trails['mbot2'] = (j['id'], SOUTH)  # mbot2 left the corridor
        result = self.ask('mbot1', j, math.pi / 2, [EAST, NORTH])
        self.assertEqual(EAST, result['direction'])

    # Task 2 ---------------------------------------------------------------

    def test_likely_known_ranks_below_new(self):
        # J's east arm points straight at K, whose west arm is still unlinked.
        j, k = self.node(0, 0), self.node(0.5, 0)
        self.arm(k, WEST)
        result = self.ask('mbot1', j, math.pi / 2, [EAST, NORTH])  # from the south
        self.assertEqual(NORTH, result['direction'])
        self.assertEqual('UNEXPLORED_BRANCH', result['reason'])
        alone = self.ask('mbot2', j, math.pi / 2, [EAST])
        self.assertEqual('LIKELY_KNOWN_BRANCH', alone['reason'])

    def visited_cross(self):
        # J(0,0): east -> A(1,0) dead-ish explored; north -> B(0,1) which still
        # has a new arm; both of J's arms already driven.
        j, a, b = self.node(0, 0), self.node(1, 0), self.node(0, 1)
        self.join(j, EAST, a, WEST)
        self.join(j, NORTH, b, SOUTH)
        for node, key in ((j, EAST), (j, NORTH), (a, WEST), (b, SOUTH)):
            node['branches'][key]['visited_by'] = ['mbot2']
        self.arm(b, NORTH)              # new arm beyond B
        self.arm(a, EAST, visited=['mbot2'])
        return j, a, b

    def test_all_visited_heads_to_nearest_frontier(self):
        j, a, b = self.visited_cross()
        result = self.ask('mbot1', j, math.pi / 2 + math.pi, [EAST, NORTH])
        self.assertEqual(NORTH, result['direction'])
        self.assertEqual('TOWARD_UNEXPLORED', result['reason'])

    def test_waits_until_the_only_unknown_branch_is_released(self):
        j, k = self.node(0, 0), self.node(0, 1)
        self.join(j, NORTH, k, SOUTH)
        self.arm(j, EAST, status='BLOCKED')
        self.arm(k, NORTH)
        first = self.ask('mbot2', k, math.pi / 2, [NORTH])
        self.assertEqual(NORTH, first['direction'])
        self.assertIsNone(self.ask('mbot1', j, math.pi / 2, [NORTH, EAST])['choice'])
        self.release('mbot2', k, NORTH, peer='mbot1')
        self.assertEqual(NORTH, self.ask('mbot1', j, math.pi / 2, [NORTH, EAST])['direction'])

    def test_does_not_leave_via_a_corridor_that_only_loops_back_to_the_task(self):
        j, a, b = self.node(0, 0), self.node(1, 0), self.node(0, 1)
        self.join(j, EAST, a, WEST)
        self.join(j, NORTH, b, SOUTH)
        self.arm(b, NORTH)
        self.assertIsNone(self.ask('mbot1', j, math.pi / 2, [EAST])['choice'])

    def test_unfinished_exit_stays_available_after_explorer_returns(self):
        j = self.node(0, 0)
        first = self.ask('mbot1', j, math.pi / 2, [EAST])
        self.assertEqual(EAST, first['direction'])
        self.release('mbot1', j, EAST, peer='mbot3')

        # The first robot came back along the unfinished leg without linking it.
        self.assertIsNone(self.ask('mbot1', j, math.pi, [EAST])['choice'])

        second = self.ask('mbot2', j, math.pi / 2, [EAST])
        self.assertEqual(EAST, second.get('direction'))
        self.assertFalse(second['branches'][0]['endpoint_known'])

    def test_back_is_valid_transit_to_reachable_work(self):
        j, a = self.node(0, 0), self.node(-1, 0)
        self.join(j, WEST, a, EAST)
        self.arm(a, NORTH)
        self.arm(j, NORTH, status='BLOCKED')
        result = self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'back', 'x': 0.0, 'y': 0.0,
            'approach_heading': 0.0,
            'choices': [{'name': 'back', 'heading': math.pi},
                        {'name': 'left', 'heading': math.pi / 2}],
        }, 10.0)
        self.assertEqual('back', result['choice'])
        self.assertEqual('TOWARD_UNEXPLORED', result['reason'])

    def test_front_robot_takes_work_reserved_by_the_fourth_robot_in_queue(self):
        j, k = self.node(0, 0), self.node(0, 1)
        self.join(j, NORTH, k, SOUTH)
        self.arm(k, EAST)
        for name, ahead in (('mbot2', 'mbot1'), ('mbot3', 'mbot2'), ('mbot4', 'mbot3')):
            self.ledger.update_pose({'robot': name, 'x': 0.0, 'y': 0.0,
                                     'waiting_for': ahead}, 10.0)
        self.ledger.frontier_claims['mbot4'] = (k['id'], EAST)

        result = self.ask('mbot1', j, math.pi / 2, [NORTH])

        self.assertEqual(NORTH, result.get('direction'))
        self.assertEqual('TAKE_QUEUED_TASK', result['reason'])
        self.assertNotIn('mbot4', self.ledger.frontier_claims)
        self.assertEqual(EAST, self.ledger.snapshot(10.0)['assignments']['mbot1']['direction'])

    def test_front_robot_cannot_take_work_already_being_explored(self):
        j, k = self.node(0, 0), self.node(0, 1)
        self.join(j, NORTH, k, SOUTH)
        self.arm(k, EAST)
        self.assertEqual(EAST, self.ask('mbot2', k, math.pi / 2, [EAST])['direction'])
        self.ledger.update_pose({'robot': 'mbot2', 'x': 0.0, 'y': 1.0,
                                 'waiting_for': 'mbot1'}, 10.0)

        self.assertIsNone(self.ask('mbot1', j, math.pi / 2, [NORTH])['choice'])

    def test_front_robot_takes_assignment_from_blocked_follower(self):
        j, k = self.node(0, 0), self.node(0, 1)
        self.join(j, NORTH, k, SOUTH)
        self.arm(k, EAST)
        self.ledger.trails['mbot2'] = (j['id'], NORTH)
        self.ledger.update_pose({'robot': 'mbot2', 'x': 0.0, 'y': 0.0,
                                 'waiting_for': 'mbot1'}, 10.0)
        self.assertIn('mbot2', self.ledger.snapshot(10.0)['assignments'])

        result = self.ask('mbot1', j, math.pi / 2, [NORTH])

        self.assertEqual('TAKE_QUEUED_TASK', result['reason'])
        assignments = self.ledger.snapshot(10.0)['assignments']
        self.assertNotIn('mbot2', assignments)
        self.assertEqual({'junction_id': k['id'], 'direction': EAST}, assignments['mbot1'])

    def test_robot_at_branch_can_take_en_route_reservation_but_not_active_claim(self):
        j, k = self.node(0, 0), self.node(0, 1)
        self.join(j, NORTH, k, SOUTH)
        self.arm(k, EAST)
        self.assertEqual(NORTH, self.ask('mbot2', j, math.pi / 2, [NORTH])['direction'])
        self.assertEqual(EAST, self.ask('mbot1', k, -math.pi / 2, [EAST])['direction'])
        self.assertIsNone(self.ask('mbot2', k, math.pi / 2, [EAST])['choice'])

    def test_frontier_route_skips_blocked(self):
        j, a, b = self.visited_cross()
        j['branches'][NORTH]['status'] = 'BLOCKED'
        c = self.node(2, 0)
        self.join(a, EAST, c, WEST)
        a['branches'][EAST]['visited_by'] = ['mbot2']
        self.arm(c, NORTH)
        result = self.ask('mbot1', j, -math.pi / 2, [EAST, NORTH])
        self.assertEqual(EAST, result['direction'])

    def test_goal_by_map_distance(self):
        j, a, b = self.visited_cross()
        goal = self.node(0, 2, 'GOAL')
        self.join(b, NORTH, goal, SOUTH)
        self.ledger.goal = {'robot': 'mbot2', 'x': 0.0, 'y': 2.0}
        result = self.ask('mbot1', j, -math.pi / 2, [EAST, NORTH])
        self.assertEqual(NORTH, result['direction'])
        self.assertEqual('ROUTE_TO_GOAL', result['reason'])
        self.assertEqual('N', result['exit_cardinal'])
        self.assertEqual(b['id'], result['next_node_id'])
        self.release('mbot1', j, NORTH)
        result = self.ask('mbot1', j, -math.pi / 2, [EAST, NORTH])
        self.assertEqual(EAST, result['direction'])

    def test_goal_waits_when_only_mapped_dead_end_points_toward_it(self):
        j, dead = self.node(0, 0), self.node(1, 0, 'DEAD_END')
        self.join(j, EAST, dead, WEST)
        self.ledger.set_goal({'robot': 'mbot2', 'x': 2.0, 'y': 0.0})
        result = self.ask('mbot1', j, math.pi / 2, [EAST])
        self.assertIsNone(result['choice'])
        self.assertEqual('WAIT_FOR_GOAL_ROUTE', result['reason'])

    def test_goal_route_can_use_back_without_entering_dead_end(self):
        j, dead, west = self.node(0, 0), self.node(1, 0, 'DEAD_END'), self.node(-1, 0)
        self.ledger.set_goal({'robot': 'mbot2', 'x': 2.0, 'y': 0.0})
        goal = next(n for n in self.ledger.junctions.values() if n['kind'] == 'GOAL')
        self.join(j, EAST, dead, WEST)
        self.join(j, WEST, west, EAST)
        self.join(west, NORTH, goal, WEST)
        result = self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'goal-back', 'x': 0.0, 'y': 0.0,
            'approach_heading': 0.0,
            'choices': [{'name': 'straight', 'heading': 0.0},
                        {'name': 'back', 'heading': math.pi}],
        }, 10.0)
        self.assertEqual('back', result['choice'])
        self.assertEqual('ROUTE_TO_GOAL', result['reason'])

    def test_goal_route_respects_blocked_edge_in_direction_of_travel(self):
        j, k = self.node(0, 0), self.node(1, 0)
        self.ledger.set_goal({'robot': 'mbot2', 'x': 2.0, 'y': 0.0})
        goal = next(n for n in self.ledger.junctions.values() if n['kind'] == 'GOAL')
        self.join(j, EAST, k, WEST)
        self.join(k, EAST, goal, WEST)
        k['branches'][EAST]['status'] = 'BLOCKED'
        self.assertIsNone(self.ask('mbot1', j, math.pi / 2, [EAST])['choice'])
        k['branches'][EAST]['status'] = 'OPEN'
        self.assertEqual('ROUTE_TO_GOAL',
                         self.ask('mbot1', j, math.pi / 2, [EAST])['reason'])

    def test_shortcut_reported_after_goal_changes_next_junction_choice(self):
        b, c, turn = self.node(0, 0), self.node(0, 2), self.node(1, 2)
        goal = self.node(1, 0, 'GOAL')
        self.join(b, NORTH, c, SOUTH)
        self.join(c, EAST, turn, WEST)
        self.ledger.trails['mbot2'] = (turn['id'], SOUTH)
        self.ledger.set_goal({'robot': 'mbot2', 'x': 1.0, 'y': 0.0,
                              'approach_heading': -math.pi / 2})
        before = self.ask('mbot1', b, math.pi / 2, [EAST, NORTH])
        self.assertEqual(NORTH, before['direction'])

        self.ledger.trails['mbot3'] = (b['id'], EAST)
        self.ledger.set_goal({'robot': 'mbot3', 'x': 1.0, 'y': 0.0,
                              'approach_heading': 0.0})

        after = self.ask('mbot1', b, math.pi / 2, [EAST, NORTH])
        self.assertEqual(goal['id'], b['branches'][EAST]['leads_to']['node'])
        self.assertEqual(EAST, after['direction'])
        self.assertGreater(after['routing_revision'], before['routing_revision'])

    def test_shortcut_already_mapped_when_goal_is_first_found(self):
        b, c, d = self.node(0, 0), self.node(0, 2), self.node(1, 0)
        self.join(b, NORTH, c, SOUTH)
        self.join(c, EAST, d, NORTH)
        self.join(b, EAST, d, WEST)
        self.ledger.trails['mbot2'] = (d['id'], EAST)
        self.ledger.set_goal({'robot': 'mbot2', 'x': 2.0, 'y': 0.0,
                              'approach_heading': 0.0})

        result = self.ask('mbot1', b, math.pi / 2, [NORTH, EAST])

        self.assertEqual(EAST, result['direction'])
        self.assertEqual('ROUTE_TO_GOAL', result['reason'])

    # Task C3: goal routes ------------------------------------------------

    def goal_map(self):
        # P(0,0): north -> goal G(0,1); east arm is where mbot1 explores.
        p, g = self.node(0, 0), self.node(0, 1, 'GOAL')
        self.join(p, NORTH, g, SOUTH)
        self.ledger.goal = {'robot': 'mbot2', 'x': 0.0, 'y': 1.0}
        self.ledger.update_pose({'robot': 'mbot1', 'x': 0.3, 'y': 0.0}, 10.0)
        self.ledger.trails['mbot1'] = (p['id'], EAST)
        return p, g

    def route_for(self, robot, orders):
        return next(o for o in orders if o['robot'] == robot)

    def test_goal_route_turn_back_when_branch_unknown(self):
        self.goal_map()
        orders = self.ledger.goal_routes(10.0)
        self.assertTrue(self.route_for('mbot1', orders)['turn_back'])
        self.assertEqual('GOAL_ROUTE', orders[0]['type'])

    def test_goal_route_keeps_going_when_ahead_is_shorter(self):
        # P(0,0) -east- N(0.5,0) -north- G(0.5,0.5); mbot1 just short of N.
        p, n, g = self.node(0, 0), self.node(0.5, 0), self.node(0.5, 0.5, 'GOAL')
        self.join(p, EAST, n, WEST)
        self.join(n, NORTH, g, SOUTH)
        self.ledger.goal = {'robot': 'mbot2', 'x': 0.5, 'y': 0.5}
        self.ledger.trails['mbot1'] = (p['id'], EAST)
        # Along the lines: ahead 0.05 + 0.5 m beats back 0.45 + 0.5 + 0.5 m.
        self.ledger.update_pose({'robot': 'mbot1', 'x': 0.45, 'y': 0.0}, 10.0)
        orders = self.ledger.goal_routes(10.0)
        self.assertFalse(self.route_for('mbot1', orders)['turn_back'])

    def test_route_length_is_measured_along_the_lines(self):
        # A link that turns at an unreported corner: (0,0) -> (1,1) is 2 m
        # of line, not 1.41 m straight across.
        a, b = self.node(0, 0), self.node(1, 1)
        self.join(a, NORTH, b, WEST)
        self.assertAlmostEqual(
            2.0, self.ledger._graph_distances([a['id']], 'mbot1', 10.0)[b['id']])

    def test_goal_routes_skip_finder_and_returning(self):
        self.goal_map()
        self.ledger.update_pose({'robot': 'mbot3', 'x': 0.3, 'y': 0.0,
                                 'returning': True}, 10.0)
        self.ledger.trails['mbot3'] = self.ledger.trails['mbot1']
        orders = self.ledger.goal_routes(10.0)
        self.assertNotIn('mbot2', [o['robot'] for o in orders])
        self.assertFalse(self.route_for('mbot3', orders)['turn_back'])

    def test_goal_next_to_a_junction_gets_its_own_node(self):
        # First red seen 7 cm past a junction: still a separate GOAL node.
        j = self.node(-1.25, 0.75)
        self.ask('mbot1', j, -math.pi / 2, [SOUTH])
        self.ledger.set_goal({'robot': 'mbot1', 'x': -1.25, 'y': 0.68,
                              'approach_heading': -math.pi / 2})
        goals = [n for n in self.ledger.junctions.values() if n['kind'] == 'GOAL']
        self.assertEqual(1, len(goals))
        self.assertEqual('JUNCTION', j['kind'])
        self.assertEqual(goals[0]['id'], j['branches'][SOUTH]['leads_to']['node'])

    def test_two_free_robots_head_for_different_frontiers(self):
        # From J both arms are explored; B (north, 1 m) and C (east, 1.5 m)
        # each still have a new arm. The second robot must not chase B too.
        j, a, b = self.visited_cross()
        c = self.node(1.5, 0)
        self.join(a, EAST, c, WEST)
        a['branches'][EAST]['visited_by'] = ['mbot2']
        c['branches'][WEST]['visited_by'] = ['mbot2']
        self.arm(c, EAST)
        first = self.ask('mbot1', j, -math.pi / 2, [EAST, NORTH])
        second = self.ask('mbot2', j, -math.pi / 2, [EAST, NORTH])
        self.assertEqual(NORTH, first['direction'])
        self.assertEqual(EAST, second['direction'])
        self.assertEqual('TOWARD_UNEXPLORED', second['reason'])

    def retry(self, robot, node, key, rid):
        self.ledger.retry_branch({'robot': robot, 'request_id': rid,
                                  'junction_id': node['id'], 'direction': key})

    def test_arm_nobody_can_drive_onto_stops_being_work(self):
        # MapLoop1 run_p12: one scan saw a west arm at corner J18 that is not
        # there; all three robots were sent across the maze to it 5 times.
        a = self.node(0, 0)
        self.arm(a, WEST)
        self.retry('mbot1', a, WEST, 'r1')
        self.assertTrue(self.ledger._is_task(a, WEST, 'mbot2', 10.0))  # one miss: may be bad luck
        self.retry('mbot2', a, WEST, 'r2')
        self.assertEqual('BLOCKED', a['branches'][WEST]['status'])
        self.assertFalse(self.ledger._is_task(a, WEST, 'mbot3', 10.0))
        self.assertFalse(self.ledger._unfinished(a))

    def test_false_arm_reopens_when_a_robot_arrives_through_it(self):
        a, b = self.node(0, 0), self.node(-1, 0)
        self.arm(a, WEST)
        self.retry('mbot1', a, WEST, 'r1')
        self.retry('mbot1', a, WEST, 'r2')
        self.assertEqual('BLOCKED', a['branches'][WEST]['status'])
        self.ledger.trails['mbot2'] = (b['id'], EAST)
        self.ledger._link('mbot2', a, 0.0)  # mbot2 drove b -> a heading east
        self.assertEqual('OPEN', a['branches'][WEST]['status'])
        self.assertEqual(b['id'], a['branches'][WEST]['leads_to']['node'])

    def test_dead_end_mark_moves_past_a_junction_found_on_the_way_back(self):
        # MapLoop1 run_p12: mbot1 drove north from J40 past J43 unseen, hit
        # the dead end (J40/1 BLOCKED), found J43 on the way back and turned
        # into the goal. J40/1 stayed BLOCKED: nobody had a route to the goal.
        j40 = self.node(0, 0)
        self.arm(j40, NORTH)
        dead = self.node(0, 0.94, 'DEAD_END')
        self.join(j40, NORTH, dead, SOUTH)
        j40['branches'][NORTH]['status'] = 'BLOCKED'
        self.ledger.trails['mbot1'] = (dead['id'], SOUTH)
        j43 = self.node(0, 0.41)
        self.ledger._link('mbot1', j43, -math.pi / 2)  # reached heading south
        self.assertEqual(j43['id'], j40['branches'][NORTH]['leads_to']['node'])
        self.assertEqual('OPEN', j40['branches'][NORTH]['status'])
        self.assertEqual('BLOCKED', j43['branches'][NORTH]['status'])
        self.assertIn(j43['id'], self.ledger._graph_distances([j40['id']], 'mbot2', 10.0))

    def test_crossed_assignments_are_swapped(self):
        # MapLoop1 run_p11: mbot1 kept a task at the far end while mbot3,
        # standing next to it, was sent across the maze to mbot1's side.
        a, b = self.node(0, 0), self.node(4, 0)
        self.join(a, EAST, b, WEST)
        self.arm(a, NORTH)
        self.arm(b, NORTH)
        self.ledger.trails['mbot1'] = (b['id'], WEST)
        self.ledger.trails['mbot2'] = (a['id'], EAST)
        self.ledger.update_pose({'robot': 'mbot1', 'x': 3.8, 'y': 0.0}, 10.0)
        self.ledger.update_pose({'robot': 'mbot2', 'x': 0.2, 'y': 0.0}, 10.0)
        self.ledger.assignments = {
            'mbot1': {'junction_id': a['id'], 'direction': NORTH},
            'mbot2': {'junction_id': b['id'], 'direction': NORTH}}
        self.ledger._update_assignments(10.0)
        self.assertEqual({'mbot1': {'junction_id': b['id'], 'direction': NORTH},
                          'mbot2': {'junction_id': a['id'], 'direction': NORTH}},
                         self.ledger.assignments)

    def test_assignments_are_not_swapped_for_a_small_gain(self):
        a, b = self.node(0, 0), self.node(4, 0)
        self.join(a, EAST, b, WEST)
        self.arm(a, NORTH)
        self.arm(b, NORTH)
        self.ledger.trails['mbot1'] = (a['id'], EAST)
        self.ledger.trails['mbot2'] = (a['id'], EAST)
        self.ledger.update_pose({'robot': 'mbot1', 'x': 2.1, 'y': 0.0}, 10.0)
        self.ledger.update_pose({'robot': 'mbot2', 'x': 1.9, 'y': 0.0}, 10.0)
        crossed = {'mbot1': {'junction_id': a['id'], 'direction': NORTH},
                   'mbot2': {'junction_id': b['id'], 'direction': NORTH}}
        self.ledger.assignments = {k: dict(v) for k, v in crossed.items()}
        self.ledger._update_assignments(10.0)
        self.assertEqual(crossed, self.ledger.assignments)  # 0.4 m < 0.5 m margin

    # Phase 2: fallback work on arms with an unknown far end ---------------

    def lost_link_map(self):
        # START - J2 - J4; mbot2 once arrived at J4 from the south, but the
        # link was never recorded, so J4's south arm leads nowhere known.
        start = self.node(-1, 0, 'START')
        j2, j4 = self.node(0, 0), self.node(1, 0)
        self.join(start, EAST, j2, WEST)
        self.join(j2, EAST, j4, WEST)
        lost = self.arm(j4, SOUTH, visited=['mbot2'])
        lost['arrived_by'] = ['mbot2']
        return j2, j4, lost

    def test_lost_link_arm_is_fallback_work(self):
        j2, j4, _ = self.lost_link_map()
        result = self.ask('mbot1', j2, 0.0, [WEST, EAST])
        self.assertEqual('TOWARD_UNKNOWN_END', result['reason'])
        self.assertEqual(EAST, result['direction'])
        # The arm the robot is heading for is reserved, not handed out twice.
        self.assertEqual((j4['id'], SOUTH), self.ledger.frontier_claims['mbot1'])

    def test_lost_link_arm_seen_from_its_junction_is_regular_work(self):
        # Standing at J4 and seeing the exit makes it an observed exit.
        _, j4, lost = self.lost_link_map()
        result = self.ask('mbot1', j4, 0.0, [SOUTH])
        self.assertEqual('UNEXPLORED_BRANCH', result['reason'])
        self.assertEqual(SOUTH, result['direction'])
        self.assertEqual('mbot1', lost['owner'])

    def test_corner_open_arm_is_fallback_work(self):
        j2, corner = self.node(0, 0), self.node(1, 0, 'CORNER')
        self.join(j2, EAST, corner, WEST)
        self.arm(corner, NORTH)
        result = self.ask('mbot1', j2, math.pi / 2, [EAST])
        self.assertEqual('TOWARD_UNKNOWN_END', result['reason'])
        self.assertEqual(EAST, result['direction'])

    def test_fallback_skips_arm_a_live_robot_is_on(self):
        j2, j4, _ = self.lost_link_map()
        self.ledger.trails['mbot2'] = (j4['id'], SOUTH)
        result = self.ask('mbot1', j2, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])

    def test_fallback_not_retried_by_a_robot_that_drove_it(self):
        # The same robot driving the arm again would map it the same way.
        j2, _, lost = self.lost_link_map()
        lost['visited_by'].append('mbot1')
        self.assertEqual('WAIT_FOR_FRONTIER',
                         self.ask('mbot1', j2, 0.0, [WEST, EAST])['reason'])

    def test_regular_task_beats_fallback(self):
        j2, _, _ = self.lost_link_map()
        self.arm(j2, NORTH)
        result = self.ask('mbot1', j2, 0.0, [WEST, EAST, NORTH])
        self.assertNotEqual('TOWARD_UNKNOWN_END', result['reason'])
        self.assertEqual(NORTH, result['direction'])

    def test_no_fallback_after_goal(self):
        j2, _, _ = self.lost_link_map()
        self.ledger.goal = {'robot': 'mbot2', 'x': 5.0, 'y': 5.0}
        result = self.ask('mbot1', j2, 0.0, [WEST, EAST])
        self.assertIsNone(result['choice'])
        self.assertNotEqual('TOWARD_UNKNOWN_END', result['reason'])

    def test_blocked_or_hidden_arm_is_not_fallback(self):
        for field, value in (('status', 'BLOCKED'), ('hidden_by', 'mbot2')):
            with self.subTest(field=field):
                self.setUp()
                j2, _, lost = self.lost_link_map()
                lost[field] = value
                self.assertNotEqual('TOWARD_UNKNOWN_END',
                                    self.ask('mbot1', j2, 0.0, [WEST, EAST])['reason'])

    # Standby: idle robots wait beside the nearest unfinished junction -----

    def chain(self, count):
        """START at x=-1, then junctions at x=0..count-1 joined west-east."""
        self.ledger.update_pose({'robot': 'mbot3', 'x': 9.0, 'y': 9.0}, 10.0)
        nodes = [self.node(-1, 0, 'START')] + [self.node(i, 0) for i in range(count)]
        for a, b in zip(nodes, nodes[1:]):
            self.join(a, EAST, b, WEST)
        return nodes[1:]

    def explored_by(self, node, robot='mbot3'):
        branch = self.arm(node, NORTH)
        branch['owner'], branch['status'] = robot, 'CLAIMED'
        return branch

    def test_idle_heads_for_spot_beside_unfinished_junction(self):
        a, b, c = self.chain(3)
        self.explored_by(c)  # mbot3 is out in C's north arm
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('TOWARD_STANDBY', result['reason'])
        self.assertEqual(EAST, result['direction'])
        # B is one junction short of C: wait there, not on C itself.
        result = self.ask('mbot1', b, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])
        self.assertIsNone(result['choice'])
        self.assertEqual((c['id'], b['id']), self.ledger.standby['mbot1'])

    def test_idle_on_unfinished_junction_steps_aside(self):
        _, b, c = self.chain(3)
        self.explored_by(c)
        result = self.ask('mbot1', c, 0.0, [WEST])
        self.assertEqual('TOWARD_STANDBY', result['reason'])
        self.assertEqual(WEST, result['direction'])
        self.assertEqual((c['id'], b['id']), self.ledger.standby['mbot1'])

    def test_second_idle_robot_takes_another_unfinished_junction(self):
        a, b, c, d, e = self.chain(5)
        self.explored_by(c)
        self.explored_by(e)
        self.ask('mbot2', a, 0.0, [WEST, EAST])
        self.assertEqual((c['id'], b['id']), self.ledger.standby['mbot2'])
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('TOWARD_STANDBY', result['reason'])
        self.assertEqual((e['id'], d['id']), self.ledger.standby['mbot1'])

    def test_nearest_by_mapped_route_not_straight_line(self):
        # C is 1 m from A in a straight line, but its only neighbour is 3 m
        # away by the mapped corridor; D (1.4 m away) has a neighbour 1 m
        # away: wait beside D.
        start = self.node(-1, 0, 'START')
        a, near = self.node(0, 0), self.node(1, 0)
        far = self.node(3, 0)
        c = self.node(0, 1)
        self.join(start, EAST, a, WEST)
        self.join(a, EAST, near, WEST)
        self.join(near, EAST, far, WEST)
        corner = self.node(3, 1, 'CORNER')
        self.join(far, NORTH, corner, SOUTH)
        self.join(corner, WEST, c, EAST)
        self.ledger.update_pose({'robot': 'mbot3', 'x': 9.0, 'y': 9.0}, 10.0)
        self.explored_by(c)
        d = self.node(1, -1)
        self.join(near, SOUTH, d, NORTH)
        branch = self.arm(d, EAST)
        branch['owner'], branch['status'] = 'mbot3', 'CLAIMED'
        self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual(d['id'], self.ledger.standby['mbot1'][0])

    def test_no_unfinished_junction_keeps_old_waiting_rule(self):
        a, _, _ = self.chain(3)
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('TOWARD_WAITING_JUNCTION', result['reason'])
        self.assertNotIn('mbot1', self.ledger.standby)

    def test_arrival_only_arm_is_not_unfinished(self):
        # A robot came in by this arm; the link was not recorded. Not a
        # corridor nobody knows, so nobody stands by for it.
        a, _, c = self.chain(3)
        self.arm(c, NORTH)['arrived_by'] = ['mbot2']
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertNotEqual('TOWARD_STANDBY', result['reason'])


if __name__ == '__main__':
    unittest.main()
