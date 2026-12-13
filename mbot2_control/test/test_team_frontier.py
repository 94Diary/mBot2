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
        branch['observed_exit'] = True  # a scan saw it (only those are quests)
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

    def test_idle_waits_where_it_is(self):
        # No quest for it: it stops at this junction (2026-12-09 quest rule),
        # it does not drive on to another explored junction.
        start = self.node(-1, 0, 'START')
        near, far = self.node(0, 0), self.node(1, 0)
        self.join(start, EAST, near, WEST)
        self.join(near, EAST, far, WEST)
        result = self.ask('mbot1', near, 0.0, [WEST, EAST])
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
        quest = assignments['mbot1']
        self.assertEqual((k['id'], EAST), (quest['junction_id'], quest['direction']))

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

    def test_one_robot_missing_twice_does_not_make_an_arm_false(self):
        # Map2 run_p16: mbot2 aimed 0.45 rad off the real J6 south arm twice;
        # marked false, the whole lower half of the maze had no way in and
        # the two other robots waited at J6 with nothing to do.
        a = self.node(0, 0)
        self.arm(a, SOUTH)
        self.retry('mbot2', a, SOUTH, 'r1')
        self.retry('mbot2', a, SOUTH, 'r2')
        self.assertNotEqual('BLOCKED', a['branches'][SOUTH]['status'])
        self.assertTrue(self.ledger._is_task(a, SOUTH, 'mbot1', 10.0))
        self.retry('mbot2', a, SOUTH, 'r3')  # a third miss: likely not there
        self.assertEqual('BLOCKED', a['branches'][SOUTH]['status'])

    def test_false_arm_reopens_when_a_robot_arrives_through_it(self):
        a, b = self.node(0, 0), self.node(-1, 0)
        self.arm(a, WEST)
        self.retry('mbot1', a, WEST, 'r1')
        self.retry('mbot3', a, WEST, 'r2')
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
        # Just given: held, no swap yet (Map1 run_p21 quests flipped every 1-2 s).
        self.ledger.assignment_since = {'mbot1': 5.0, 'mbot2': 5.0}
        self.ledger._update_assignments(10.0)
        self.assertEqual(a['id'], self.ledger.assignments['mbot1']['junction_id'])
        self.ledger.assignment_since = {'mbot1': -10.0, 'mbot2': -10.0}
        self.ledger._update_assignments(10.0)
        self.assertEqual({'mbot1': {'junction_id': b['id'], 'direction': NORTH},
                          'mbot2': {'junction_id': a['id'], 'direction': NORTH}},
                         self.ledger.assignments)
        # The swap starts a new hold: they do not swap straight back.
        self.assertEqual(10.0, self.ledger.assignment_since['mbot1'])

    def test_swapped_quest_is_not_taken_straight_back(self):
        # Map1 run_p22: mbot3 and mbot4 swapped (59,2) <-> (68,3) every 6-7 s.
        self.test_crossed_assignments_are_swapped()
        a_task = self.ledger.assignments['mbot2']
        b_task = self.ledger.assignments['mbot1']
        # Now each stands beside the quest it gave away.
        self.ledger.trails['mbot1'], self.ledger.trails['mbot2'] = (
            self.ledger.trails['mbot2'], self.ledger.trails['mbot1'])
        self.ledger.window_now = 26.0  # sim clock: hold over, given away 16 s ago
        self.ledger.update_pose({'robot': 'mbot1', 'x': 0.2, 'y': 0.0}, 10.0)
        self.ledger.update_pose({'robot': 'mbot2', 'x': 3.8, 'y': 0.0}, 10.0)
        self.assertEqual(b_task, self.ledger.assignments['mbot1'])
        self.ledger.window_now = 41.0  # long enough: swapping back is allowed
        self.ledger._update_assignments(10.0)
        self.assertEqual(a_task, self.ledger.assignments['mbot1'])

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
        lost['observed_exit'] = False  # only arrived by, never seen in a scan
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

    # Idle robots wait where they are; they move only to let a teammate by --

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

    def waiter(self, x, y, waits_for='mbot1'):
        self.ledger.update_pose({'robot': 'mbot2', 'x': x, 'y': y,
                                 'waiting_for': waits_for}, 10.0)

    def explored_t(self, node, robot='mbot3'):
        """Make a node a T-junction (3 lines) whose north arm a robot is out on."""
        self.arm(node, SOUTH, status='BLOCKED')  # a dead end: 3 lines meet here
        return self.explored_by(node, robot)

    def test_idle_waits_when_unfinished_work_is_near(self):
        a, b = self.chain(2)
        self.explored_t(b)  # 1 m along the lines: near enough
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])
        self.assertIsNone(result['choice'])
        # It holds B, so the next idle robot is sent to another side.
        self.assertEqual((b['id'], a['id']), self.ledger.standby_claims['mbot1'])

    def test_idle_goes_to_wait_one_junction_before_far_unfinished_work(self):
        a, b, c, d = self.chain(4)
        self.explored_t(d)  # 3 m off: mbot1 waits at C, one junction short
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('TOWARD_STANDBY', result['reason'])
        self.assertEqual(EAST, result['direction'])
        self.assertEqual((d['id'], c['id']), self.ledger.standby_claims['mbot1'])
        self.ledger.update_pose({'robot': 'mbot1', 'x': 1.0, 'y': 0.0}, 10.0)
        self.assertEqual('TOWARD_STANDBY', self.ask('mbot1', b, 0.0, [WEST, EAST])['reason'])
        self.ledger.update_pose({'robot': 'mbot1', 'x': 2.0, 'y': 0.0}, 10.0)
        result = self.ask('mbot1', c, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])
        self.assertEqual((d['id'], c['id']), self.ledger.standby_claims['mbot1'])
        self.assertIn('standby', self.ledger.snapshot(10.0))

    def test_two_idle_robots_wait_near_different_unfinished_junctions(self):
        # Junctions at x=0..6; unfinished D (x=3) and G (x=6).
        a, _, c, d, _, f, g = self.chain(7)
        self.explored_t(d)
        self.explored_t(g, robot='mbot4')
        self.ledger.update_pose({'robot': 'mbot4', 'x': 6.0, 'y': 2.0}, 10.0)
        self.assertEqual('TOWARD_STANDBY', self.ask('mbot1', a, 0.0, [WEST, EAST])['reason'])
        self.assertEqual((d['id'], c['id']), self.ledger.standby_claims['mbot1'])
        self.assertEqual('TOWARD_STANDBY', self.ask('mbot2', a, 0.0, [WEST, EAST])['reason'])
        self.assertEqual((g['id'], f['id']), self.ledger.standby_claims['mbot2'])

    def test_idle_robot_gets_no_standby_once_all_unfinished_junctions_are_taken(self):
        a, _, c, d = self.chain(4)
        self.explored_t(d)
        self.ask('mbot1', a, 0.0, [WEST, EAST])
        result = self.ask('mbot2', a, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])
        self.assertNotIn('mbot2', self.ledger.standby_claims)
        # The claim of a robot that has gone silent frees the place.
        self.ledger.robots['mbot1']['seen_at'] = -100.0
        self.assertEqual('TOWARD_STANDBY', self.ask('mbot2', a, 0.0, [WEST, EAST])['reason'])

    def test_standby_never_drives_into_a_teammate_waiting_to_pass(self):
        a, _, _, d = self.chain(4)
        self.explored_t(d)
        self.waiter(0.5, 0.0)  # east of A, waiting for mbot1
        result = self.ask('mbot1', a, math.pi, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])
        self.assertNotIn('mbot1', self.ledger.standby_claims)

    def test_unfinished_junction_held_from_one_side_is_not_staged_from_the_other(self):
        a, _, c, d, _, _, g = self.chain(7)
        self.explored_t(d)
        self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual((d['id'], c['id']), self.ledger.standby_claims['mbot1'])
        self.ledger.update_pose({'robot': 'mbot2', 'x': 6.0, 'y': 0.0}, 10.0)
        result = self.ask('mbot2', g, 0.0, [WEST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])

    def test_standby_waits_at_a_junction_not_a_corner(self):
        self.ledger.update_pose({'robot': 'mbot3', 'x': 9.0, 'y': 9.0}, 10.0)  # out exploring
        start, a, b = self.node(-1, 0, 'START'), self.node(0, 0), self.node(1, 0)
        corner, d = self.node(2, 0, 'CORNER'), self.node(2, 1)
        self.join(start, EAST, a, WEST)
        self.join(a, EAST, b, WEST)
        self.join(b, EAST, corner, WEST)
        self.join(corner, NORTH, d, SOUTH)
        self.arm(d, EAST, status='BLOCKED')
        self.explored_by(d)
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('TOWARD_STANDBY', result['reason'])
        self.assertEqual((d['id'], b['id']), self.ledger.standby_claims['mbot1'])

    def test_idle_does_not_move_for_unfinished_work_close_by(self):
        self.ledger.update_pose({'robot': 'mbot3', 'x': 9.0, 'y': 9.0}, 10.0)  # out exploring
        start, a = self.node(-1, 0, 'START'), self.node(0, 0)
        m, b = self.node(0.6, 0), self.node(1.2, 0)
        self.join(start, EAST, a, WEST)
        self.join(a, EAST, m, WEST)
        self.join(m, EAST, b, WEST)
        self.explored_t(b)  # 1.2 m off, past junction M
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])

    def test_lost_robot_is_told_the_nearest_mapped_line(self):
        a, b = self.chain(2)  # START (-1,0) - A (0,0) - B (1,0)
        self.ledger.update_pose({'robot': 'mbot1', 'x': 0.5, 'y': 0.2,
                                 'state': 'LINE_LOST'}, 10.0)
        self.ledger.update_pose({'robot': 'mbot2', 'x': 0.5, 'y': 0.1,
                                 'state': 'FOLLOW'}, 10.0)
        hints = self.ledger.snapshot(10.0)['line_hints']
        self.assertEqual(['mbot1'], list(hints))
        self.assertAlmostEqual(0.5, hints['mbot1']['x'])
        self.assertAlmostEqual(0.0, hints['mbot1']['y'])
        self.assertAlmostEqual(0.2, hints['mbot1']['distance'])
        self.assertAlmostEqual(0.0, math.sin(hints['mbot1']['heading']))
        self.ledger.update_pose({'robot': 'mbot1', 'x': 0.5, 'y': 0.9,
                                 'state': 'LINE_LOST'}, 10.0)
        self.assertNotIn('mbot1', self.ledger.snapshot(10.0)['line_hints'])  # too far

    def test_dead_end_mark_lifts_when_a_missed_junction_turns_up_past_corners(self):
        # MapSwarm1 run_p32: J52's south arm ran round corners to a wall and
        # was marked BLOCKED; on the way back the robot found a junction the
        # outward scan missed, but J52/3 stayed BLOCKED and cut the map.
        start, j = self.node(-1, 0, 'START'), self.node(0, 0)
        c1, c2 = self.node(0, -1, 'CORNER'), self.node(1, -1, 'CORNER')
        dead = self.node(2, -1, 'DEAD_END')
        self.join(start, EAST, j, WEST)
        self.join(j, SOUTH, c1, NORTH)
        self.join(c1, EAST, c2, WEST)
        self.join(c2, EAST, dead, WEST)
        j['branches'][SOUTH]['status'] = 'BLOCKED'
        self.ledger.trails['mbot1'] = (dead['id'], WEST)  # turned round at the wall
        missed = self.node(1.5, -1)
        self.ask('mbot1', missed, math.pi, [WEST, NORTH])
        self.assertEqual('OPEN', j['branches'][SOUTH]['status'])
        self.assertIn(missed['id'], self.ledger._graph_distances([j['id']], 'mbot2', 10.0))

    def test_dead_end_mark_stays_on_an_arm_that_ends_at_a_wall(self):
        start, j = self.node(-1, 0, 'START'), self.node(0, 0)
        c1, dead = self.node(0, -1, 'CORNER'), self.node(1, -1, 'DEAD_END')
        self.join(start, EAST, j, WEST)
        self.join(j, SOUTH, c1, NORTH)
        self.join(c1, EAST, dead, WEST)
        j['branches'][SOUTH]['status'] = 'BLOCKED'
        self.ask('mbot1', j, 0.0, [EAST, SOUTH])
        self.assertEqual('BLOCKED', j['branches'][SOUTH]['status'])

    def test_free_arm_beats_standby(self):
        a, _, _, d = self.chain(4)
        self.explored_t(d)
        self.arm(a, NORTH)  # a quest right here
        result = self.ask('mbot1', a, 0.0, [WEST, EAST, NORTH])
        self.assertEqual(NORTH, result['direction'])
        self.assertNotIn('mbot1', self.ledger.standby_claims)

    def test_no_standby_after_the_goal_is_found(self):
        a, _, _, d = self.chain(4)
        self.explored_t(d)
        self.ledger.set_goal({'robot': 'mbot3', 'x': 9.0, 'y': 9.0})
        self.assertNotEqual('TOWARD_STANDBY',
                            self.ask('mbot1', a, 0.0, [WEST, EAST])['reason'])

    def test_idle_makes_way_for_a_teammate_waiting_behind_it(self):
        a, b, _ = self.chain(3)
        self.waiter(-0.5, 0.0)  # coming from the start, stopped behind mbot1
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('MAKE_WAY', result['reason'])
        self.assertEqual(EAST, result['direction'])
        self.waiter(0.3, 0.0, waits_for=None)
        result = self.ask('mbot1', b, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])

    def test_make_way_never_drives_into_the_teammate(self):
        a, _, _ = self.chain(3)
        self.waiter(0.5, 0.0)  # east of A; west of A is only the start
        result = self.ask('mbot1', a, math.pi, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])
        self.assertIsNone(result['choice'])

    def test_make_way_passes_corners_to_reach_a_junction(self):
        start, a = self.node(-1, 0, 'START'), self.node(0, 0)
        corner, b = self.node(1, 0, 'CORNER'), self.node(1, 1)
        self.join(start, EAST, a, WEST)
        self.join(a, EAST, corner, WEST)
        self.join(corner, NORTH, b, SOUTH)
        self.waiter(-0.5, 0.0)
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('MAKE_WAY', result['reason'])
        self.assertEqual(EAST, result['direction'])

    def test_no_make_way_for_a_teammate_waiting_for_someone_else(self):
        a, _, _ = self.chain(3)
        self.waiter(-0.5, 0.0, waits_for='mbot3')
        result = self.ask('mbot1', a, 0.0, [WEST, EAST])
        self.assertEqual('WAIT_FOR_FRONTIER', result['reason'])

    def test_stale_trail_links_from_where_the_robot_really_was(self):
        # Map1 run_p22: a stale trail made the coordinator drop 5 links; the
        # map split in two and mbot2 had no route to the goal for 170 s.
        a, b = self.node(0, 0), self.node(1, 0)
        self.join(a, EAST, b, WEST)
        c = self.node(0, 1)
        self.ledger.trails['mbot1'] = (a['id'], EAST)  # stale
        self.ledger.update_pose({'robot': 'mbot1', 'x': 0.0, 'y': 1.03}, 10.0)
        self.ledger.update_pose({'robot': 'mbot1', 'x': 0.0, 'y': 1.3}, 10.0)
        d = self.node(0, 2)
        self.ledger._link('mbot1', d, math.pi / 2)
        self.assertEqual({'node': d['id'], 'enter_dir': SOUTH},
                         c['branches'][NORTH]['leads_to'])
        self.assertEqual({'node': c['id'], 'enter_dir': NORTH},
                         d['branches'][SOUTH]['leads_to'])
        self.assertEqual({'node': b['id'], 'enter_dir': WEST},
                         a['branches'][EAST]['leads_to'])  # untouched
        self.assertEqual([], self.ledger.link_conflicts)

    def test_after_the_window_the_planned_exit_is_the_answer(self):
        j = self.node(0, 0)
        self.arm(j, NORTH)
        self.arm(j, EAST)
        self.ledger.goal = {'robot': 'mbot2', 'x': 5.0, 'y': 5.0}
        self.ledger.plans['mbot1'] = {
            'phase': 'ROUTE', 'plan_id': 1, 'reason': 'EXPLORE_TIME_UP',
            'route': [{'node': j['id'], 'exit_dir': NORTH, 'heading': math.pi / 2}]}
        result = self.ask('mbot1', j, 0.0, [NORTH, EAST])
        self.assertEqual('PLANNED_ROUTE', result['reason'])
        self.assertEqual(NORTH, result['direction'])


class StartBoxQuestTest(unittest.TestCase):
    """Robots waiting in the start box get quests by distance along the lines."""

    def setUp(self):
        self.ledger = TeamLedger(match_radius=0.25)
        self.ledger.update_pose({'robot': 'mbot1', 'x': -1.0, 'y': 0.0,
                                 'heading': 0.0, 'state': 'FOLLOW'}, 10.0)
        self.ledger.report_node({'robot': 'mbot1', 'kind': 'START', 'x': -1.0, 'y': 0.0,
                                 'approach_heading': 0.0, 'heading': 0.0}, 10.0)

    def pose(self, robot, x, y=0.0, state='SEARCH', now=10.0):
        self.ledger.update_pose({'robot': robot, 'x': x, 'y': y, 'heading': 0.0,
                                 'state': state}, now)

    def finder_asks_at_first_junction(self):
        self.pose('mbot1', 1.0, state='CENTERING')
        return self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'r1', 'x': 1.0, 'y': 0.0,
            'approach_heading': 0.0,
            'choices': [{'name': 'left', 'heading': math.pi / 2},
                        {'name': 'straight', 'heading': 0.0}]}, 10.0)

    def test_nearest_robot_in_the_start_box_gets_the_other_branch(self):
        self.pose('mbot2', -1.25)
        self.pose('mbot3', -1.5)
        first = self.finder_asks_at_first_junction()
        self.assertIsNotNone(first['choice'])  # the finder takes one branch
        self.pose('mbot2', -1.25)
        self.assertIn('mbot2', self.ledger.assignments)
        self.assertNotIn('mbot3', self.ledger.assignments)
        quest = self.ledger.assignments['mbot2']
        self.assertNotEqual(first['direction'], quest['direction'])

    def test_finder_back_from_a_dead_end_takes_its_junctions_other_branch(self):
        # mbot1 found the junction and took one branch; the other went to
        # mbot2 in the start box. mbot1's branch is a dead end: coming back,
        # it is now nearest the junction it found, so it takes the other
        # branch and mbot2 (still far off) gives it up.
        self.pose('mbot2', -1.25)
        first = self.finder_asks_at_first_junction()
        self.pose('mbot2', -1.25)
        other = self.ledger.assignments['mbot2']
        dead = self.ledger.report_node({
            'robot': 'mbot1', 'kind': 'DEAD_END', 'x': 1.0 + 0.5 * math.cos(first['heading']),
            'y': 0.5 * math.sin(first['heading']), 'approach_heading': first['heading']}, 10.0)
        self.ledger.block_branch({'junction_id': first['junction_id'],
                                  'direction': first['direction']})
        self.ledger.update_pose({'robot': 'mbot1', 'x': dead['x'], 'y': dead['y'] - 0.1
                                 if first['direction'] == 1 else dead['y'],
                                 'heading': first['heading'] + math.pi,
                                 'state': 'RETURNING', 'returning': True}, 10.0)
        self.pose('mbot2', -0.9, state='FOLLOW')
        self.assertEqual(other, self.ledger.assignments.get('mbot1'))
        self.assertNotEqual(other, self.ledger.assignments.get('mbot2'))

    def finder_back_on_its_dead_end_arm(self, holder_x):
        """mbot1's branch was a dead end; it drives back 0.3 m from its junction."""
        self.pose('mbot2', -1.25)
        first = self.finder_asks_at_first_junction()
        self.pose('mbot2', -1.25)
        other = self.ledger.assignments['mbot2']
        dx, dy = math.cos(first['heading']), math.sin(first['heading'])
        self.ledger.report_node({
            'robot': 'mbot1', 'kind': 'DEAD_END', 'x': 1.0 + 0.5 * dx, 'y': 0.5 * dy,
            'approach_heading': first['heading']}, 10.0)
        self.ledger.block_branch({'junction_id': first['junction_id'],
                                  'direction': first['direction']})
        self.pose('mbot2', holder_x, state='FOLLOW')
        self.ledger.update_pose({'robot': 'mbot1', 'x': 1.0 + 0.3 * dx, 'y': 0.3 * dy,
                                 'heading': first['heading'] + math.pi,
                                 'state': 'RETURNING', 'returning': True}, 10.0)
        return other

    def test_finder_takes_its_junctions_arm_from_a_teammate_only_a_little_nearer(self):
        # mbot1 is 0.30 m from the junction it found, mbot2 0.45 m: less than
        # the 0.5 m margin apart, so the finder gets the arm.
        other = self.finder_back_on_its_dead_end_arm(holder_x=0.55)
        self.assertEqual(other, self.ledger.assignments.get('mbot1'))
        self.assertNotEqual(other, self.ledger.assignments.get('mbot2'))

    def test_robot_nearly_at_its_quest_keeps_it(self):
        # mbot2 is already 0.35 m from the junction: it keeps the arm even
        # though the finder comes back nearer, so the two do not meet there.
        other = self.finder_back_on_its_dead_end_arm(holder_x=0.65)
        self.assertEqual(other, self.ledger.assignments.get('mbot2'))
        self.assertNotEqual(other, self.ledger.assignments.get('mbot1'))

    def test_robot_that_must_turn_round_counts_as_farther(self):
        # mbot3 is 0.8 m from the junction but faces away from it (it would
        # spin 180 deg first); mbot2 is 1.0 m off and drives straight there.
        self.pose('mbot2', 0.0)
        self.ledger.update_pose({'robot': 'mbot3', 'x': 0.2, 'y': 0.0, 'heading': math.pi,
                                 'state': 'SEARCH'}, 10.0)
        self.finder_asks_at_first_junction()
        self.pose('mbot2', 0.0)
        self.assertIn('mbot2', self.ledger.assignments)
        self.assertNotIn('mbot3', self.ledger.assignments)

    def test_explorer_round_a_corner_is_still_busy(self):
        # mbot1 explores the branch it took and passes a corner: it is still
        # exploring that corridor, so the junction's other arm is no quest
        # for it (Map2 run_p25: such robots got quests and drove on away).
        first = self.finder_asks_at_first_junction()
        h = first['heading']
        cx, cy = 1.0 + 0.5 * math.cos(h), 0.5 * math.sin(h)
        self.ledger.update_pose({'robot': 'mbot1', 'x': cx, 'y': cy, 'heading': h,
                                 'state': 'FOLLOW'}, 10.0)
        self.ledger.report_node({'robot': 'mbot1', 'kind': 'CORNER', 'x': cx, 'y': cy,
                                 'approach_heading': h, 'exit_heading': h - math.pi / 2},
                                10.0)
        self.ledger.update_pose({'robot': 'mbot1', 'x': cx + 0.3 * math.cos(h - math.pi / 2),
                                 'y': cy + 0.3 * math.sin(h - math.pi / 2),
                                 'heading': h - math.pi / 2, 'state': 'FOLLOW'}, 10.0)
        self.assertNotIn('mbot1', self.ledger.assignments)

    def test_quest_behind_a_free_robot_says_turn_back(self):
        first = self.finder_asks_at_first_junction()
        h = first['heading']
        self.pose('mbot2', 1.0, state='FOLLOW')  # passes the junction...
        self.ledger.update_pose({'robot': 'mbot2', 'x': 1.0 + 0.4 * math.cos(h),
                                 'y': 0.4 * math.sin(h), 'heading': h,
                                 'state': 'FOLLOW'}, 10.0)  # ...and drives on away
        quest = self.ledger.snapshot(10.0)['assignments']['mbot2']
        self.assertNotEqual(first['direction'], quest['direction'])
        self.assertTrue(quest['turn_back'])

    def test_one_line_scanned_twice_makes_one_arm(self):
        # Map2 run_p25 J55: a corner (north in, west out) scanned as
        # 'straight' at 131 deg and 'left' at 154 deg.
        self.pose('mbot1', 1.0, state='CENTERING')
        decision = self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'r1', 'x': 1.0, 'y': 0.0,
            'approach_heading': math.pi / 2,
            'choices': [{'name': 'straight', 'heading': math.radians(131)},
                        {'name': 'left', 'heading': math.radians(154)},
                        {'name': 'back', 'heading': -math.pi / 2}]}, 10.0)
        node = self.ledger.junctions[decision['junction_id']]
        self.assertNotIn(1, node['branches'])  # no north arm
        self.assertEqual('left', decision['choice'])

    def test_corner_scanned_twice_is_kept_a_corner(self):
        # MapSwarm1 p42 J52: a corner (east in, south out) scanned as
        # straight at -135 deg and left at -114 deg. As a JUNCTION every
        # later robot stopped to ask there (six requests); a CORNER is
        # rounded without stopping.
        self.pose('mbot1', 1.0, state='CENTERING')
        decision = self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'r1', 'x': 1.0, 'y': 0.0,
            'approach_heading': -2.98,
            'choices': [{'name': 'straight', 'heading': -2.36},
                        {'name': 'left', 'heading': -1.99},
                        {'name': 'back', 'heading': 0.16}]}, 10.0)
        node = self.ledger.junctions[decision['junction_id']]
        self.assertEqual('CORNER', node['kind'])
        self.assertEqual({0, 3}, set(node['branches']))
        self.assertEqual('left', decision['choice'])

    def test_two_real_exits_stay_a_junction(self):
        self.pose('mbot1', 1.0, state='CENTERING')
        decision = self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'r1', 'x': 1.0, 'y': 0.0,
            'approach_heading': math.pi,
            'choices': [{'name': 'straight', 'heading': math.pi},
                        {'name': 'left', 'heading': -math.pi / 2},
                        {'name': 'back', 'heading': 0.0}]}, 10.0)
        self.assertEqual('JUNCTION', self.ledger.junctions[decision['junction_id']]['kind'])

    def test_one_exit_straight_on_is_not_a_corner(self):
        # Only the way ahead left: no turn here, so no corner either.
        self.pose('mbot1', 1.0, state='CENTERING')
        decision = self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'r1', 'x': 1.0, 'y': 0.0,
            'approach_heading': math.pi,
            'choices': [{'name': 'straight', 'heading': math.pi},
                        {'name': 'back', 'heading': 0.0}]}, 10.0)
        self.assertEqual('JUNCTION', self.ledger.junctions[decision['junction_id']]['kind'])

    def test_no_quest_up_the_arm_the_robot_came_by(self):
        # The arm mbot2 came along was also seen as an exit by mbot1's scan,
        # so it is still unexplored work, but never mbot2's: it would be told
        # to wait at the junction for ever.
        self.pose('mbot1', 1.0, state='CENTERING')
        self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'r1', 'x': 1.0, 'y': 0.0,
            'approach_heading': 0.0,
            'choices': [{'name': 'left', 'heading': math.pi / 2},
                        {'name': 'right', 'heading': -math.pi / 2}]}, 10.0)
        node = next(n for n in self.ledger.junctions.values() if n['kind'] == 'JUNCTION')
        west = node['branches'][2]
        west.update({'leads_to': None, 'observed_exit': True, 'arrived_by': ['mbot2']})
        node['branches'][1].update({'status': 'BLOCKED'})
        node['branches'][3].update({'status': 'BLOCKED'})
        self.pose('mbot2', 1.0, state='JUNCTION_PAUSE')
        self.assertNotEqual({'junction_id': node['id'], 'direction': 2},
                            self.ledger.assignments.get('mbot2'))

    def test_arm_no_scan_saw_is_no_quest(self):
        # Map2 run_p26 J72/2: an arm made only by a map link (from an
        # arrival heading) was sent out as a quest where there is no line.
        first = self.finder_asks_at_first_junction()
        node = self.ledger.junctions[first['junction_id']]
        for key, branch in node['branches'].items():
            if key != first['direction'] and branch.get('observed_exit'):
                branch['status'] = 'BLOCKED'
        self.ledger._branch(node, 3, -math.pi / 2)  # never seen in a scan
        self.pose('mbot2', -1.25)
        self.assertNotIn('mbot2', self.ledger.assignments)

    def test_robot_lost_for_long_gets_no_quest(self):
        # Map2 run_p27: mbot4 stood lost by the start and was given quest
        # after quest that it could never drive.
        self.pose('mbot2', -1.25, state='LINE_LOST', now=0.0)
        self.finder_asks_at_first_junction()
        self.pose('mbot2', -1.25, state='LINE_LOST', now=10.0)
        self.assertNotIn('mbot2', self.ledger.assignments)
        self.pose('mbot2', -1.25, state='SEARCH', now=10.5)  # found its line
        self.assertIn('mbot2', self.ledger.assignments)

    def test_corner_a_robot_asked_at_is_no_quest(self):
        # Map2 run_p27 J47: a robot stopped to ask at a corner (way in, one
        # way out); that way out is its own road on, no quest for others.
        self.pose('mbot2', -1.25)
        self.pose('mbot1', 1.0, state='CENTERING')
        self.ledger.update_pose({'robot': 'mbot1', 'x': 1.0, 'y': 0.0, 'heading': 0.0,
                                 'state': 'CENTERING', 'returning': True}, 10.0)
        decision = self.ledger.request_branch({
            'robot': 'mbot1', 'request_id': 'r1', 'x': 1.0, 'y': 0.0,
            'approach_heading': 0.0,
            'choices': [{'name': 'left', 'heading': math.pi / 2}]}, 10.0)
        self.assertEqual('left', decision['choice'])  # it still drives on
        node = self.ledger.junctions[decision['junction_id']]
        node['branches'][1].update({'owner': None, 'status': 'OPEN'})
        self.pose('mbot2', -1.25)
        given = {(a['junction_id'], a['direction']) for a in self.ledger.assignments.values()}
        self.assertNotIn((node['id'], 1), given)

    def test_robot_far_from_the_start_is_not_placed_there(self):
        self.pose('mbot2', -3.0)
        self.assertNotIn('mbot2', self.ledger.trails)
        self.pose('mbot3', -1.3)
        self.assertEqual(self.ledger.trails['mbot1'][0], self.ledger.trails['mbot3'][0])

    def test_no_quest_without_a_junction_of_three_lines(self):
        # A corner (two lines) is not a quest.
        self.pose('mbot2', -1.25)
        self.pose('mbot1', 1.0, state='FOLLOW')
        self.ledger.report_node({'robot': 'mbot1', 'kind': 'CORNER', 'x': 1.0, 'y': 0.0,
                                 'approach_heading': 0.0,
                                 'exit_heading': math.pi / 2}, 10.0)
        self.pose('mbot2', -1.25)
        self.assertNotIn('mbot2', self.ledger.assignments)


if __name__ == '__main__':
    unittest.main()
