"""Methods moved from team_coordinator.py; behavior is unchanged."""

import heapq
import math
from .config import (
    leg_length,
    CARDINAL_DIRECTIONS,
    PEER_TIMEOUT_SECONDS,
    MAKE_WAY_MAX_M,
    REASSIGN_MARGIN_M,
    STANDBY_NEAR_M,
    TWIN_ARM_RAD,
    direction_key,
)


class BranchRoutesMixin:
    def _goal_choices(self, node, choices, robot, now):
        """Offer only exits with a usable path to a goal (the nearest one)."""
        goal_ids = [n['id'] for n in self._goal_nodes()]
        if not goal_ids:
            return
        node_id = node['id']
        for option, key in choices:
            branch = node['branches'][key]
            link = branch.get('leads_to')
            if (link is None or branch['status'] == 'BLOCKED'
                    or branch.get('hidden_by') not in (None, robot)
                    or self._avoided(robot, node_id, key, now)):
                continue
            neighbor = self.junctions.get(link['node'])
            if neighbor is None or neighbor['id'] == node_id:
                continue
            distances = self._graph_distances([neighbor['id']], robot, now, skip_node=node_id)
            to_goal = min((distances[g] for g in goal_ids if g in distances), default=None)
            if to_goal is not None:
                distance = leg_length(neighbor['x'], node['x'], neighbor['y'], node['y'])
                yield distance + to_goal, option, key

    def _robots_queued_behind(self, robot, now):
        """Find live robots waiting directly or indirectly for this queue leader."""
        if self._live(self.robots.get(robot, {}).get('waiting_for'), now):
            return set()
        followers = {}
        for name, pose in self.robots.items():
            ahead = pose.get('waiting_for')
            if ahead is not None and self._live(name, now):
                followers.setdefault(ahead, []).append(name)
        queued = {robot}
        pending = [robot]
        while pending:
            for follower in followers.get(pending.pop(), []):
                if follower not in queued:
                    queued.add(follower)
                    pending.append(follower)
        return queued - {robot}

    def _exploration_choices(self, node, choices, robot, now, queued, inbound_key):
        """Rank only branches with reachable, available exploration work."""
        node_id = node['id']
        self.frontier_claims.pop(robot, None)
        # Only active branch owners can keep a robot already at the branch waiting.
        reserved = {claim for other, claim in self.frontier_claims.items()
                    if other != robot and other not in queued and self._live(other, now)
                    and claim[0] != node_id}
        reserved.update((task['junction_id'], task['direction'])
                        for other, task in self.assignments.items()
                        if other != robot and other not in queued and self._live(other, now)
                        and task['junction_id'] != node_id)
        assigned = self.assignments.get(robot)
        assigned_key = ((assigned['junction_id'], assigned['direction'])
                        if assigned is not None else None)
        targets = {}
        for target in self.junctions.values():
            for key, branch in target['branches'].items():
                task = (target['id'], key)
                if (task not in reserved and self._is_task(target, key, robot, now)
                        and not self._avoided(robot, *task, now)):
                    targets[task] = branch
        # No regular work left and no goal yet: rather than wait forever, try
        # the arms whose far end the map does not know.
        fallback = not targets and self.goal is None
        if fallback:
            for target in self.junctions.values():
                for key, branch in target['branches'].items():
                    task = (target['id'], key)
                    if (task not in reserved and self._is_fallback_task(target, key, robot, now)
                            and not self._avoided(robot, *task, now)):
                        targets[task] = branch

        for option, key in choices:
            branch = node['branches'][key]
            if (branch['status'] == 'BLOCKED' or self._avoided(robot, node_id, key, now)
                    or branch.get('hidden_by') not in (None, robot)):
                continue
            link = branch.get('leads_to')
            if link is None:
                task = (node_id, key)
                if (task not in targets or key == inbound_key
                        or option.get('fallback', option['name'] == 'back')):
                    continue
                likely = self._likely_known(node, key)
                rank = 1 if likely else 2
                reason = 'LIKELY_KNOWN_BRANCH' if likely else 'UNEXPLORED_BRANCH'
                if task == assigned_key:
                    reason = 'ASSIGNED_BRANCH'
                yield (task == assigned_key, rank, 0.0,
                       -branch.get('failed_by', {}).get(robot, 0)), option, key, reason, task
                continue

            neighbor = self.junctions.get(link['node'])
            if neighbor is None or neighbor['id'] == node_id:
                continue
            # Never count a route that needs to return through this junction.
            distances = self._graph_distances([neighbor['id']], robot, now, skip_node=node_id)
            first_leg = leg_length(neighbor['x'], node['x'], neighbor['y'], node['y'])
            for task, target_branch in targets.items():
                if task[0] not in distances:
                    continue
                reason = 'TOWARD_ASSIGNED' if task == assigned_key else 'TOWARD_UNEXPLORED'
                if fallback:
                    reason = 'TOWARD_UNKNOWN_END'
                score = (task == assigned_key, 0, -first_leg - distances[task[0]],
                         not target_branch['visited_by'])
                yield score, option, key, reason, task

    def _make_way_choices(self, node, choices, robot, now):
        """Step aside from a junction when a teammate waits behind this robot."""
        # An idle robot waits where it ran out of work. That is fine until
        # a teammate on its way somewhere needs to pass: then the team sends
        # the idle one on to the nearest mapped junction (corners passed),
        # away from the teammate, and it waits there instead.
        waiters = self._waiters_for(robot, now)
        if not waiters:
            return
        node_id = node['id']
        for option, key in choices:
            branch = node['branches'][key]
            link = branch.get('leads_to')
            if (link is None or branch['status'] == 'BLOCKED'
                    or branch.get('hidden_by') not in (None, robot)
                    or self._avoided(robot, node_id, key, now)):
                continue
            heading = branch.get('heading', key * math.pi / 2)
            if any(self._along(node, heading, pose) for pose in waiters):
                continue  # never into the teammate it should let through
            length = 0.0
            here = node
            there = None
            for _ in range(len(self.junctions)):
                there = self.junctions.get(link['node']) if link else None
                if there is None:
                    break
                length += leg_length(there['x'], here['x'], there['y'], here['y'])
                if there['kind'] != 'CORNER':
                    break
                arms = [k for k in there['branches'] if k != link['enter_dir']]
                here = there
                link = (there['branches'][arms[0]].get('leads_to')
                        if len(arms) == 1 else None)
            if (there is None or there['kind'] != 'JUNCTION' or there['id'] == node_id
                    or length > MAKE_WAY_MAX_M):
                continue
            yield (-length,), option, key

    def _unfinished(self, node, now):
        """Tell whether a junction still has arms whose far end nobody knows."""
        # Free arms and arms a teammate is out on both count: new junctions,
        # and so new quests, turn up beyond either.
        if node['kind'] != 'JUNCTION' or len(node['branches']) < 3:
            return False
        for branch in node['branches'].values():
            if (branch['status'] == 'BLOCKED' or branch.get('leads_to') is not None
                    or branch.get('hidden_by') is not None):
                continue
            owner = branch.get('owner')
            if branch.get('observed_exit') or (owner is not None and self._live(owner, now)):
                return True
        return False

    def _standby_target(self, node, robot, now):
        """Where an idle robot waits: (unfinished junction, junction it waits at)."""
        # None: wait right here (work is near enough, or nowhere to go).
        claims = self.__dict__.setdefault('standby_claims', {})
        previous = claims.pop(robot, None)
        if node['kind'] != 'JUNCTION':
            return None
        node_id = node['id']
        parents = {}
        reach = self._graph_distances([node_id], robot, now, skip_start=True,
                                      parents=parents)
        unfinished = [(reach[n['id']], n['id']) for n in self.junctions.values()
                      if n['id'] in reach and self._unfinished(n, now)]
        if not unfinished:
            return None
        # One robot per unfinished junction and per waiting place, so idle
        # robots spread over the sides still being explored. A claim counts
        # while its robot is live and still idle.
        taken = {claim for other, claim in claims.items()
                 if other != robot and self._live(other, now)
                 and other not in self.assignments and not self._busy(other)}
        taken_targets = {target for target, _ in taken}
        taken_spots = {spot for _, spot in taken}
        near = sorted(u for u in unfinished if u[0] <= STANDBY_NEAR_M)
        if near:
            # Near enough: wait right here (the nearest-robot quest rule
            # reaches it), holding the nearest free one so the next idle
            # robot goes to another side.
            free = [target_id for _, target_id in near if target_id not in taken_targets]
            if free:
                claims[robot] = (free[0], node_id)
            return claims.get(robot)
        best = None
        for distance, target_id in unfinished:
            if target_id in taken_targets:
                continue
            # Wait one junction short of it (corners passed): a teammate
            # coming back out of its arms still has room to get by.
            spot = parents[target_id][0]
            while spot != node_id and self.junctions[spot]['kind'] != 'JUNCTION':
                spot = parents[spot][0]
            if spot != node_id and spot in taken_spots:
                continue
            if previous is not None and previous[0] == target_id:
                distance -= REASSIGN_MARGIN_M  # keep its target unless clearly farther
            if best is None or (distance, target_id) < best[:2]:
                best = (distance, target_id, spot)
        if best is None:
            return None
        claims[robot] = (best[1], best[2])
        return claims[robot]

    def _standby_choices(self, node, choices, robot, now, waiters):
        """Head for the junction an idle robot waits at; nothing once there."""
        target = self._standby_target(node, robot, now)
        if target is None or target[1] == node['id']:
            return
        spot = target[1]
        node_id = node['id']
        for option, key in choices:
            branch = node['branches'][key]
            link = branch.get('leads_to')
            if (link is None or branch['status'] == 'BLOCKED'
                    or branch.get('hidden_by') not in (None, robot)
                    or self._avoided(robot, node_id, key, now)):
                continue
            heading = branch.get('heading', key * math.pi / 2)
            if any(self._along(node, heading, pose) for pose in waiters):
                continue  # never into a teammate waiting to pass
            neighbor = self.junctions.get(link['node'])
            if neighbor is None or neighbor['id'] == node_id or neighbor['kind'] == 'START':
                continue
            distances = self._graph_distances(
                [neighbor['id']], robot, now, skip_node=node_id, skip_start=True)
            if spot in distances:
                first_leg = leg_length(neighbor['x'], node['x'], neighbor['y'], node['y'])
                yield (-first_leg - distances[spot],), option, key

    def _waiters_for(self, robot, now):
        return [pose for other, pose in self.robots.items()
                if other != robot and self._live(other, now)
                and pose.get('waiting_for') == robot]

    @staticmethod
    def _merge_twin_arms(options):
        """Keep one of two scanned arms that are really the same line."""
        # Lines meet at right angles. Two arms found less than TWIN_ARM_RAD
        # apart are one line seen twice; keep the one closer to a grid
        # direction. Map2 run_p25 J55: a corner scanned as 'straight' at 131
        # deg and 'left' at 154 deg; 131 deg rounds to north, so the map got
        # a north arm that does not exist and its real west arm stayed a
        # quest five robots were sent to.
        def off_grid(option):
            heading = float(option['heading'])
            return abs(heading - round(heading / (math.pi / 2)) * (math.pi / 2))

        def back(option):
            return option.get('fallback', option['name'] == 'back')

        kept = []
        for option in sorted(options, key=off_grid):
            heading = float(option['heading'])
            twin = any(not back(other) and not back(option) and abs(math.atan2(
                math.sin(heading - float(other['heading'])),
                math.cos(heading - float(other['heading'])))) < TWIN_ARM_RAD
                for other in kept)
            if not twin:
                kept.append(option)
        return [option for option in options if option in kept]

    @staticmethod
    def _along(node, heading, pose):
        """Tell whether a robot stands on the arm leaving a node at heading."""
        dx, dy = pose['x'] - node['x'], pose['y'] - node['y']
        forward = dx * math.cos(heading) + dy * math.sin(heading)
        lateral = abs(-dx * math.sin(heading) + dy * math.cos(heading))
        return forward > 0.0 and lateral < 0.25

    def request_branch(self, report, now):
        robot = report['robot']
        request_id = report['request_id']
        token = (robot, request_id)
        if token in self.decisions:
            return self.decisions[token]

        approach_heading = report.get('approach_heading')
        merged = self._merge_twin_arms(report['choices'])
        # One way on after the twin merge is a corner, not a junction: kept
        # as a JUNCTION, every later robot stops to ask there (MapSwarm1 p42
        # J52, a corner scanned as two exits 21 deg apart: six requests).
        # _junction still turns a known corner into a junction on a third arm.
        kind = 'JUNCTION'
        if approach_heading is not None:
            back_key = direction_key(float(approach_heading) + math.pi)
            ahead_key = direction_key(float(approach_heading))
            onward = {direction_key(float(option['heading'])) for option in merged
                      if not option.get('fallback', option['name'] == 'back')} - {back_key}
            if len(onward) == 1 and onward != {ahead_key}:
                kind = 'CORNER'
        node = self._junction(float(report['x']), float(report['y']), kind)
        node.setdefault('found_by', robot)  # gets first say on the other arms
        inbound_key = None
        approach_cardinal = None
        if approach_heading is not None:
            approach_heading = float(approach_heading)
            approach_cardinal = CARDINAL_DIRECTIONS[direction_key(approach_heading)]
            self._link(robot, node, approach_heading)
            self._unblock_chains_to(node)
        # An arrival alone does not prove where the corridor leads.
        if approach_heading is not None:
            inbound_key = direction_key(approach_heading + math.pi)
            inbound = node['branches'].setdefault(
                inbound_key, {'status': 'OPEN', 'owner': None, 'visited_by': []})
            arrived = inbound.setdefault('arrived_by', [])
            if robot not in arrived:
                arrived.append(robot)
            if robot not in inbound['visited_by']:
                inbound['visited_by'].append(robot)
        candidates = []
        branch_details = []
        choices = [(option, direction_key(float(option['heading'])))
                   for option in merged]
        for option, key in choices:
            branch = self._branch(node, key, option['heading'])
            if key != inbound_key and not option.get('fallback', option['name'] == 'back'):
                branch['observed_exit'] = True
        self._update_assignments(now)
        for option, key in choices:
            branch = node['branches'][key]
            branch_details.append({
                'name': option['name'], 'status': branch['status'],
                'visited_by': list(branch['visited_by']),
                'fallback': bool(option.get('fallback', option['name'] == 'back')),
                'failed_attempts': branch.get('failed_by', {}).get(robot, 0),
                'endpoint_known': branch.get('leads_to') is not None,
            })

        queued = set()
        if self.goal is not None:
            self.frontier_claims.pop(robot, None)
            if self._explore_phase(robot):
                # Shortcut window: try a new branch here, aimed toward the goal.
                for score, option, key in self._shortcut_choices(
                        node, choices, robot, now, inbound_key):
                    candidates.append(((score,), -len(candidates), option, key,
                                       'EXPLORE_SHORTCUT', None))
                if not candidates:
                    self._end_explore(self.plans[robot], 'NO_SHORTCUT_HERE')
                    self.update_goal_plans(now)
        plan = self.plans.get(robot) if self.goal is not None else None
        if not candidates and plan and plan['phase'] == 'ROUTE':
            # After the shortcut window only the planned route is driven: at
            # a node on it, the planned exit is the answer.
            step = next((s for s in plan['route'] if s['node'] == node['id']), None)
            for option, key in choices:
                branch = node['branches'][key]
                if (step is not None and key == step['exit_dir']
                        and branch['status'] != 'BLOCKED'):
                    candidates.append(((0.0,), -len(candidates), option, key,
                                       'PLANNED_ROUTE', None))
        if self.goal is not None and not candidates:
            for distance, option, key in self._goal_choices(node, choices, robot, now):
                candidates.append(((-distance,), -len(candidates), option, key,
                                   'ROUTE_TO_GOAL', None))
        if not candidates:
            queued = self._robots_queued_behind(robot, now)
            for score, option, key, reason, task in self._exploration_choices(
                    node, choices, robot, now, queued, inbound_key):
                if self.goal is not None:
                    reason = 'EXPLORE_GOAL_CONNECTION'
                candidates.append((score, -len(candidates), option, key, reason, task))
        if candidates or self.goal is not None:
            self.standby_claims.pop(robot, None)
        else:
            # No quest for this robot and nothing free to explore: wait near
            # the side still being explored, one robot per unfinished
            # junction (never driving into a teammate waiting to pass).
            for score, option, key in self._standby_choices(
                    node, choices, robot, now, self._waiters_for(robot, now)):
                candidates.append((score, -len(candidates), option, key,
                                   'TOWARD_STANDBY', None))
            claim = self.standby_claims.get(robot)
            if not candidates and claim is not None and claim[1] != node['id']:
                del self.standby_claims[robot]  # no offered exit gets there
        if not candidates:
            # It waits here, unless a teammate is waiting behind it to pass.
            for score, option, key in self._make_way_choices(node, choices, robot, now):
                candidates.append((score, -len(candidates), option, key, 'MAKE_WAY', None))
        if not candidates:
            result = {'robot': robot, 'request_id': request_id,
                      'choice': None, 'junction_id': node['id'],
                      'junction_x': node['x'], 'junction_y': node['y'],
                      'reason': ('WAIT_FOR_FRONTIER' if self.goal is None
                                 else 'WAIT_FOR_GOAL_ROUTE')}
        else:
            _, _, option, key, reason, task = max(candidates, key=lambda c: c[:2])
            branch = node['branches'][key]
            owner = branch['owner']
            owner_live = (owner in self.robots and
                          now - self.robots[owner]['seen_at'] < PEER_TIMEOUT_SECONDS)
            shared = owner not in (None, robot) and owner_live
            if task is not None:
                assignment = {'junction_id': task[0], 'direction': task[1]}
                transferred = False
                for follower in queued:
                    if self.frontier_claims.get(follower) == task:
                        del self.frontier_claims[follower]
                        transferred = True
                    if self.assignments.get(follower) == assignment:
                        del self.assignments[follower]
                        transferred = True
                if transferred and self.goal is None:
                    reason = 'TAKE_QUEUED_TASK'
                if task == (node['id'], key):
                    self.assignments.pop(robot, None)
                else:
                    self.frontier_claims[robot] = task
                    if transferred and self.goal is None:
                        self.assignments[robot] = assignment
            if not shared:
                branch['owner'] = robot
                branch['status'] = 'CLAIMED'
            if robot not in branch['visited_by']:
                branch['visited_by'].append(robot)
            self.request_trails[token] = self.trails.get(robot)
            self.trails[robot] = (node['id'], key)
            route_order = self.next_route_order
            self.next_route_order += 1
            result = {'robot': robot, 'request_id': request_id,
                      'choice': option['name'], 'junction_id': node['id'],
                      'heading': float(option['heading']),
                      'junction_x': node['x'], 'junction_y': node['y'],
                      'direction': key, 'shared': shared,
                      'approach_cardinal': approach_cardinal,
                      'exit_cardinal': CARDINAL_DIRECTIONS[key],
                      'next_node_id': (branch.get('leads_to') or {}).get('node'),
                      'reason': reason,
                      'route_order': route_order}
        result['branches'] = branch_details
        result['routing_revision'] = self.routing_revision()
        self.decisions[token] = result
        return result

    def route(self, from_node, to_node):
        """Shortest known path as [{'node', 'exit_dir', 'heading'}, ...]."""
        # One step per node before the destination; [] when already there,
        # None when the known, unblocked links do not reach it.
        if from_node not in self.junctions or to_node not in self.junctions:
            return None
        best = {from_node: 0.0}
        came_from = {}
        queue = [(0.0, from_node)]
        while queue:
            cost, node_id = heapq.heappop(queue)
            if node_id == to_node:
                break
            if cost > best[node_id]:
                continue
            node = self.junctions[node_id]
            for key, branch in node['branches'].items():
                link = branch.get('leads_to')
                if link is None or branch['status'] == 'BLOCKED':
                    continue
                other = self.junctions.get(link['node'])
                if other is None:
                    continue
                step = cost + leg_length(other['x'], node['x'], other['y'], node['y'])
                if step < best.get(other['id'], math.inf):
                    best[other['id']] = step
                    came_from[other['id']] = (node_id, key)
                    heapq.heappush(queue, (step, other['id']))
        if to_node not in best:
            return None
        steps = []
        node_id = to_node
        while node_id != from_node:
            previous, key = came_from[node_id]
            branch = self.junctions[previous]['branches'][key]
            steps.append({'node': previous, 'exit_dir': key,
                          'heading': branch.get('heading', key * math.pi / 2)})
            node_id = previous
        return steps[::-1]
