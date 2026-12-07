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

SHORTCUT_SECONDS = 20.0     # explore this long after the goal is found
# The window runs on ``self.window_now`` when the node sets it (the ROS clock:
# sim time in Gazebo, wall time on the real robot); unit tests leave it None
# and use ``now``. The sim runs at 0.3-0.7x real time, so a wall-clock window
# gave robots only ~5-7 s of sim driving (user asked for 20 s they can see).
SHORTCUT_GAIN_M = 0.30      # a shortcut must save at least this much
AT_NODE_M = 0.25            # a robot this close to its last node stands on it
# Robots in these states stand on a node or pivot on it: never turn them back.
PIVOT_STATES = ('TURNING', 'JUNCTION_SCAN', 'JUNCTION_PAUSE', 'CENTERING',
                'YIELD_TURN', 'REVERSING')
DONE_STATES = ('GOAL_PARKING', 'GOAL_REACHED')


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

    def _goal_node(self):
        return next((n for n in self.junctions.values() if n['kind'] == 'GOAL'), None)

    def _route_from(self, start_id, goal_id, robot, now):
        """Shortest usable route start -> goal as steps, plus its length."""
        parents = {}
        distances = self._graph_distances([start_id], robot, now, parents=parents)
        if goal_id not in distances:
            return None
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
        """Find the best way to the goal from the robot's current leg."""
        # Returns {'distance', 'route', 'turn_back'}, or None while the merged
        # map does not connect this robot to the goal yet.
        goal = self._goal_node()
        pose = self.robots.get(robot)
        trail = self.trails.get(robot)
        if goal is None or pose is None or trail is None or trail[0] not in self.junctions:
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
        pivoting = pose['state'] in PIVOT_STATES
        # The node the robot is driving toward right now.
        toward = behind if (pose['returning'] or at_node) else ahead
        options = []
        for node in (behind, ahead):
            if node is None:
                continue
            found = self._route_from(node['id'], goal['id'], robot, now)
            if found is None:
                continue
            distance, steps = found
            options.append((leg_length(x, node['x'], y, node['y']) + distance,
                            node is not toward, node['id'], steps))
        if not options:
            return None
        # Prefer not turning round when both ways are equally long.
        distance, turn_back, _, steps = min(options)
        if pivoting or at_node:
            turn_back = False  # the junction itself decides the way out
        return {'distance': distance, 'route': steps, 'turn_back': turn_back}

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
        """Untried branches at this junction, the one aimed nearest the goal first."""
        goal = self.goal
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
            yield -math.hypot(goal['x'] - px, goal['y'] - py), option, key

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
