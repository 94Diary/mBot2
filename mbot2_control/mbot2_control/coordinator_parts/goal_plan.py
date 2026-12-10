"""After the goal is found: one route per robot over the merged team map."""

# When a robot reports the goal, every other robot first explores for a short
# window (``shortcut_seconds``) in case an unexplored branch near it is a
# quicker way to the goal. The window ends early once a real shortcut shows up
# in the map (the remaining route plus the distance already driven is clearly
# shorter than the route known when the window opened) or when the robot stands
# at a junction with no new branch to try. After that the robot gets a ROUTE
# plan: the shortest known route from where it is to the goal, which it drives
# without asking at each junction.
#
# Plans are part of ``/maze_team/state`` (sent every 0.5 s), so a robot that
# was busy turning or scanning when the plan changed still picks it up.

import math

from .config import leg_length

SHORTCUT_SECONDS = 10.0  # explore this long after the goal is found (was 20 s until 2026-12-09)
# The window runs on ``self.window_now`` when the node sets it (the ROS clock:
# sim time in Gazebo, wall time on the real robot); unit tests leave it None
# and use ``now``. The sim runs at 0.3-0.7x real time, so a wall-clock window
# gave robots only ~5-7 s of sim driving (user asked for 20 s they can see).
SHORTCUT_GAIN_M = 0.30      # a shortcut must save at least this much
AT_NODE_M = 0.25            # a robot this close to its last node stands on it
# Robots in these states stand on a node or pivot on it: never turn them back.
PIVOT_STATES = ('TURNING', 'ROUTE_ARC', 'JUNCTION_SCAN', 'JUNCTION_PAUSE', 'CENTERING',
                'YIELD_TURN', 'REVERSING')
DONE_STATES = ('GOAL_PARKING', 'GOAL_REACHED')
# A robot farther than this from the leg its trail names is not on it (the
# trail was not moved on, e.g. a turn at a node during the shortcut window):
# plan from the mapped leg it is nearest to. MapSwarm1 run_p38 r2: mbot5 on
# J28-J41 (north-south) was planned from J27-J28 (east-west); its heading
# was square to that leg, so 'toward' flipped with every wobble and it
# turned round 30 times in 80 s.
LEG_OFF_M = 0.15
# Heading this close to square to the leg says nothing about which way the
# robot drives along it: never turn it round on that.
LEG_SQUARE_COS = 0.5


def _segment_distance(x, y, a, b):
    dx, dy = b['x'] - a['x'], b['y'] - a['y']
    length2 = dx * dx + dy * dy
    if length2 == 0:
        t = 0.0
    else:
        t = max(0.0, min(1.0, ((x - a['x']) * dx + (y - a['y']) * dy) / length2))
    return math.hypot(x - (a['x'] + t * dx), y - (a['y'] + t * dy))


class GoalPlanMixin:
    def begin_goal_plans(self, now):
        """Start the shortcut window for everyone once the goal is known."""
        if self.goal is None or self.goal_found_at is not None:
            return
        self.goal_found_at = self._window_time(now)
        self.update_goal_plans(now)

    def _window_time(self, now):
        window_now = getattr(self, 'window_now', None)
        return now if window_now is None else window_now

    def _route_from(self, start_id, goal_ids, robot, now):
        """Shortest usable route start -> nearest of goal_ids, plus its length."""
        parents = {}
        distances = self._graph_distances([start_id], robot, now, parents=parents)
        reachable = [g for g in goal_ids if g in distances]
        if not reachable:
            return None
        goal_id = min(reachable, key=lambda g: (distances[g], g))
        steps = []
        node_id = goal_id
        while node_id != start_id:
            previous, key = parents[node_id]
            node = self.junctions[previous]
            branch = node['branches'][key]
            steps.append({'node': previous, 'x': node['x'], 'y': node['y'],
                          'exit_dir': key,
                          'heading': branch.get('heading', key * math.pi / 2)})
            node_id = previous
        return distances[goal_id], steps[::-1]

    def best_goal_route(self, robot, now):
        """Find the best way to the nearest goal from the robot's current leg."""
        # Returns {'distance', 'route', 'turn_back'}, or None while the merged
        # map does not connect this robot to any goal yet. With several goals
        # each robot takes the one nearest to it along the lines.
        goal_ids = [n['id'] for n in self._goal_nodes()]
        pose = self.robots.get(robot)
        trail = self.trails.get(robot)
        if not goal_ids or pose is None or trail is None or trail[0] not in self.junctions:
            return None
        behind = self.junctions[trail[0]]
        branch = behind['branches'].get(trail[1], {})
        link = branch.get('leads_to')
        ahead = self.junctions.get(link['node']) if link else None
        if ahead is not None and (branch.get('status') == 'BLOCKED'
                                  or branch.get('hidden_by') not in (None, robot)
                                  or self._avoided(robot, behind['id'], trail[1], now)):
            ahead = None
        x, y = pose['x'], pose['y']
        at_node = math.hypot(x - behind['x'], y - behind['y']) <= AT_NODE_M
        if not at_node and self._off_leg(x, y, behind, branch, trail[1], ahead):
            near = self._leg_near(x, y)
            if near is not None:
                behind, key, ahead = near
                branch = behind['branches'][key]
                trail = (behind['id'], key)
                if (branch.get('status') == 'BLOCKED'
                        or branch.get('hidden_by') not in (None, robot)
                        or self._avoided(robot, behind['id'], key, now)):
                    ahead = None
                at_node = math.hypot(x - behind['x'], y - behind['y']) <= AT_NODE_M
        pivoting = pose['state'] in PIVOT_STATES
        square = False
        # The node the robot is driving toward right now, from its heading
        # along the leg. The solver's 'returning' flag says which way it
        # drives only on a leg from a junction it chose a branch at: out of
        # a dead end, round a corner or after a 'back' answer it is set while
        # the robot drives away from the trail's node, and the team kept
        # telling it to turn round (MapSwarm1 run_p30: mbot3 drove in and out
        # of the J91 dead end 20 times; mbot4 and mbot5 turned to and fro
        # between J11 and corner J12 for 190 s).
        if at_node:
            toward = behind
        elif pose.get('heading_known'):
            if ahead is not None:
                leg = math.atan2(ahead['y'] - behind['y'], ahead['x'] - behind['x'])
            else:
                leg = branch.get('heading', trail[1] * math.pi / 2)
            along = math.cos(pose['heading'] - leg)
            square = abs(along) < LEG_SQUARE_COS
            toward = ahead if along > 0.0 else behind
        else:
            toward = behind if pose['returning'] else ahead
        options = []
        for node in (behind, ahead):
            if node is None:
                continue
            found = self._route_from(node['id'], goal_ids, robot, now)
            if found is None:
                continue
            distance, steps = found
            options.append((leg_length(x, node['x'], y, node['y']) + distance,
                            node is not toward, node['id'], steps))
        if not options:
            return None
        # Prefer not turning round when both ways are equally long.
        distance, turn_back, _, steps = min(options)
        if pivoting or at_node or square:
            turn_back = False  # the junction itself decides the way out
        return {'distance': distance, 'route': steps, 'turn_back': turn_back}

    @staticmethod
    def _off_leg(x, y, behind, branch, key, ahead):
        """True if (x, y) is clearly not on the leg behind -> ahead."""
        if ahead is not None:
            return _segment_distance(x, y, behind, ahead) > LEG_OFF_M
        heading = branch.get('heading', key * math.pi / 2)
        dx, dy = x - behind['x'], y - behind['y']
        along = dx * math.cos(heading) + dy * math.sin(heading)
        lateral = abs(-dx * math.sin(heading) + dy * math.cos(heading))
        return along < -LEG_OFF_M or lateral > LEG_OFF_M

    def _leg_near(self, x, y):
        """(node, key, other node) of the mapped leg nearest (x, y), if on one."""
        best = None
        for node in self.junctions.values():
            for key, branch in node['branches'].items():
                link = branch.get('leads_to')
                other = self.junctions.get(link['node']) if link else None
                if other is None:
                    continue
                distance = _segment_distance(x, y, node, other)
                if best is None or distance < best[0]:
                    best = (distance, node, key, other)
        if best is None or best[0] > LEG_OFF_M:
            return None
        return best[1], best[2], best[3]

    def update_goal_plans(self, now):
        """Advance every robot's plan: EXPLORE window first, then ROUTE."""
        if self.goal is None or self.goal_found_at is None:
            return
        for robot, pose in self.robots.items():
            if (robot == self.goal['robot'] or pose['state'] in DONE_STATES
                    or not self._live(robot, now)):
                self.plans.pop(robot, None)
                continue
            best = self.best_goal_route(robot, now)
            if best is None and self.avoid.get(robot):
                # The only known way runs through a corridor given up to a
                # teammate: take it anyway and queue behind them. Standing
                # still with NO_ROUTE lost ~50 s (MapLoop1 run_p11, mbot3).
                saved = self.avoid.pop(robot)
                try:
                    best = self.best_goal_route(robot, now)
                finally:
                    self.avoid[robot] = saved
            plan = self.plans.get(robot)
            if plan is None:
                plan = self.plans[robot] = {
                    'phase': 'EXPLORE', 'plan_id': 0, 'route': [],
                    'explore_until': self.goal_found_at + self.shortcut_seconds,
                    'start_distance': best['distance'] if best else math.inf,
                    'start_odometer': pose.get('odometer', 0.0),
                    'reason': 'EXPLORE_SHORTCUT'}
            if plan['phase'] == 'EXPLORE':
                driven = pose.get('odometer', 0.0) - plan['start_odometer']
                if best is not None and (best['distance'] + driven
                                         < plan['start_distance'] - SHORTCUT_GAIN_M):
                    self._end_explore(plan, 'SHORTCUT_FOUND')
                elif self._window_time(now) >= plan['explore_until']:
                    self._end_explore(plan, 'EXPLORE_TIME_UP')
            if plan['phase'] != 'ROUTE':
                continue
            route = best['route'] if best else []
            signature = tuple((step['node'], step['exit_dir']) for step in route)
            old = plan.get('signature')
            if signature != old:
                # Steps already driven drop off the front: same plan, no news.
                if (old is None or not signature
                        or signature != old[len(old) - len(signature):]):
                    plan['plan_id'] += 1
                plan['signature'] = signature
                plan['route'] = route
            plan['turn_back'] = bool(best and best['turn_back'])
            plan['assumed_returning'] = pose['returning']
            plan['distance'] = best['distance'] if best else None
            if best is None:
                plan['reason'] = 'NO_ROUTE'
            elif plan['reason'] == 'NO_ROUTE':
                plan['reason'] = 'ROUTE_FOUND'

    @staticmethod
    def _end_explore(plan, reason):
        plan['phase'] = 'ROUTE'
        plan['reason'] = reason

    def _explore_phase(self, robot):
        plan = self.plans.get(robot)
        return plan is not None and plan['phase'] == 'EXPLORE'

    def _shortcut_choices(self, node, choices, robot, now, inbound_key):
        """Untried branches at this junction, the one aimed nearest a goal first."""
        goals = self.goals or [self.goal]
        for option, key in choices:
            branch = node['branches'][key]
            if (key == inbound_key or option.get('fallback', option['name'] == 'back')
                    or branch.get('leads_to') is not None
                    or not self._is_task(node, key, robot, now)
                    or self._avoided(robot, node['id'], key, now)):
                continue
            heading = branch.get('heading', key * math.pi / 2)
            # Where the branch would take the robot one grid step on.
            px = node['x'] + 0.4 * math.cos(heading)
            py = node['y'] + 0.4 * math.sin(heading)
            yield -min(math.hypot(g['x'] - px, g['y'] - py) for g in goals), option, key

    def route_step(self, report):
        """Move the trail on: the robot left a node along its planned route."""
        robot = report['robot']
        node_id = int(report['node'])
        if node_id not in self.junctions:
            return
        key = int(report['exit_dir'])
        self.trails[robot] = (node_id, key)
        branch = self.junctions[node_id]['branches'].get(key)
        if branch is not None and robot not in branch['visited_by']:
            branch['visited_by'].append(robot)

    def goal_plan_snapshot(self, now):
        out = {}
        for robot, plan in self.plans.items():
            out[robot] = {
                'phase': plan['phase'], 'plan_id': plan['plan_id'],
                'reason': plan['reason'], 'route': plan['route'],
                'turn_back': plan.get('turn_back', False),
                'assumed_returning': plan.get('assumed_returning', False),
                'distance': plan.get('distance'),
                'explore_left': (max(0.0, plan['explore_until'] - self._window_time(now))
                                 if plan['phase'] == 'EXPLORE' else 0.0),
            }
        return out
