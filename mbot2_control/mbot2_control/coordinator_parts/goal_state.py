"""Methods moved from team_coordinator.py; behavior is unchanged."""

import heapq
import math
from .config import (
    leg_length,
    ARM_FAIL_LIMIT,
    PEER_TIMEOUT_SECONDS,
    direction_key,
)


class GoalStateMixin:
    def goal_routes(self, now):
        """Tell each robot whether to turn back now that the goal is known."""
        goal = next((n for n in self.junctions.values() if n['kind'] == 'GOAL'), None)
        orders = []
        for robot, pose in self.robots.items():
            if (self.goal is None or robot == self.goal['robot']
                    or not self._live(robot, now) or pose['state'] == 'GOAL_REACHED'):
                continue
            turn_back = False
            trail = self.trails.get(robot)
            if goal is not None and not pose['returning'] and trail is not None:
                behind = self.junctions.get(trail[0])
                branch = behind['branches'].get(trail[1], {}) if behind else {}
                link = branch.get('leads_to')
                ahead = self.junctions.get(link['node']) if link else None
                if ahead is not None and (
                        branch['status'] == 'BLOCKED'
                        or branch.get('hidden_by') not in (None, robot)
                        or self._avoided(robot, behind['id'], trail[1], now)):
                    ahead = None

                def via(node):
                    if node is None:
                        return math.inf
                    distances = self._graph_distances([node['id']], robot, now)
                    return (leg_length(pose['x'], node['x'], pose['y'], node['y'])
                            + distances.get(goal['id'], math.inf))
                # Unknown corridor ahead: go back whenever the way behind is known.
                turn_back = via(behind) < via(ahead)
            orders.append({'type': 'GOAL_ROUTE', 'robot': robot, 'turn_back': turn_back})
        return orders

    def release_branch(self, report, now):
        """Give a corridor up to the teammate met head-on inside it."""
        robot = report['robot']
        node = self.junctions.get(int(report['junction_id']))
        if node is None:
            return
        key = int(report['direction'])
        branch = node['branches'].get(key)
        if branch is not None and branch['owner'] == robot:
            branch['owner'] = None  # a teammate's shared claim stays theirs
            if branch['status'] != 'BLOCKED':
                branch['status'] = 'OPEN'  # visited_by stays: it is being explored
        peer = report.get('peer')
        if peer is not None:
            # No teammate named (e.g. turning round for the goal): nothing to
            # make way for, so the corridor stays usable for routing.
            self.avoid.setdefault(robot, {})[(node['id'], key)] = {
                'peer': peer, 'peer_trail': self.trails.get(peer), 'until': now + 60.0}
        self.frontier_claims.pop(robot, None)

    def _avoided(self, robot, node_id, key, now):
        entry = self.avoid.get(robot, {}).get((node_id, key))
        if entry is None:
            return False
        if now > entry['until'] or self.trails.get(entry['peer']) != entry['peer_trail']:
            del self.avoid[robot][(node_id, key)]  # the teammate has moved on
            return False
        return True

    def _likely_known(self, node, key):
        """Tell whether a new arm points straight at a mapped node's open arm."""
        branch = node['branches'][key]
        if branch.get('leads_to') is not None:
            return False
        heading = branch.get('heading', key * math.pi / 2)
        back = direction_key(heading + math.pi)
        for other in self.junctions.values():
            if other['id'] == node['id'] or other['kind'] == 'START':
                continue
            dx, dy = other['x'] - node['x'], other['y'] - node['y']
            along = dx * math.cos(heading) + dy * math.sin(heading)
            lateral = abs(-dx * math.sin(heading) + dy * math.cos(heading))
            facing = other['branches'].get(back)
            if (0.0 < along <= 1.0 and lateral <= 0.10 and facing is not None
                    and facing.get('leads_to') is None):
                return True
        return False

    def _graph_distances(self, sources, robot, now, skip_node=None, *, skip_start=False,
                         parents=None):
        """Map distance from every node to the nearest of sources."""
        # A ``parents`` dict is filled with node -> (previous node, branch key)
        # so the shortest route can be read back.
        best = {source: 0.0 for source in sources}
        queue = [(0.0, source) for source in sources]
        heapq.heapify(queue)
        while queue:
            cost, node_id = heapq.heappop(queue)
            if cost > best[node_id]:
                continue
            node = self.junctions[node_id]
            for key, branch in node['branches'].items():
                link = branch.get('leads_to')
                if (link is None or branch['status'] == 'BLOCKED'
                        or self._avoided(robot, node_id, key, now)):
                    continue
                other = self.junctions.get(link['node'])
                if (other is None or other['id'] == skip_node
                        or (skip_start and other['kind'] == 'START')):
                    continue
                if branch.get('hidden_by') not in (None, robot):
                    continue
                step = cost + leg_length(other['x'], node['x'], other['y'], node['y'])
                if step < best.get(other['id'], math.inf):
                    best[other['id']] = step
                    if parents is not None:
                        parents[other['id']] = (node_id, key)
                    heapq.heappush(queue, (step, other['id']))
        return best

    def cancel_branch(self, report):
        """Release a junction choice when its robot has to yield before moving."""
        token = (report['robot'], report['request_id'])
        decision = self.decisions.pop(token, None)
        previous_trail = self.request_trails.pop(token, None)
        if decision is None or decision.get('direction') is None:
            return
        if self.trails.get(report['robot']) == (decision['junction_id'], decision['direction']):
            self.frontier_claims.pop(report['robot'], None)
            # Asked ahead but never got there: the robot is still on its old leg.
            if previous_trail is None:
                self.trails.pop(report['robot'], None)
            else:
                self.trails[report['robot']] = previous_trail
        node = self.junctions.get(decision['junction_id'])
        if node is None:
            return
        branch = node['branches'].get(decision['direction'])
        if branch is None:
            return
        if branch['owner'] == report['robot'] and branch['status'] != 'BLOCKED':
            branch['owner'] = None
            branch['status'] = 'OPEN'
        if (report['robot'] in branch['visited_by'] and
                report['robot'] not in branch.get('arrived_by', [])):
            branch['visited_by'].remove(report['robot'])

    def block_branch(self, report):
        node = self.junctions.get(int(report['junction_id']))
        if node is None:
            return
        branch = node['branches'].get(int(report['direction']))
        if branch is not None:
            branch['status'] = 'BLOCKED'
            branch['owner'] = None

    def retry_branch(self, report):
        self.cancel_branch(report)
        node = self.junctions.get(int(report['junction_id']))
        if node is None:
            return
        branch = node['branches'].get(int(report['direction']))
        if branch is not None:
            failed = branch.setdefault('failed_by', {})
            failed[report['robot']] = failed.get(report['robot'], 0) + 1
            if (sum(failed.values()) >= ARM_FAIL_LIMIT and branch.get('leads_to') is None
                    and not branch.get('arrived_by')):
                # Nobody gets onto it: a false arm. Stop sending robots there.
                branch['status'] = 'BLOCKED'
                branch['owner'] = None
                branch['phantom'] = True

    def set_goal(self, report):
        if self.goal is None:
            self.goal = {'robot': report['robot'],
                         'x': float(report['x']), 'y': float(report['y'])}
        node = self._junction(self.goal['x'], self.goal['y'], 'GOAL')
        if report.get('approach_heading') is not None:
            self._link(report['robot'], node, report['approach_heading'])

    def routing_revision(self):
        """Version graph changes that can invalidate a prefetched route."""
        # A robot waiting at a junction asks again when its goal phase flips.
        phases = tuple(sorted((robot, plan['phase']) for robot, plan in self.plans.items()))
        signature = (self.goal is not None, phases, tuple(
            (node['id'], node['kind'], tuple(
                (key, branch.get('leads_to'), branch['status'] == 'BLOCKED',
                 branch.get('hidden_by'), bool(branch.get('observed_exit')),
                 bool(branch.get('arrived_by')))
                for key, branch in node['branches'].items()))
            for node in self.junctions.values()))
        if signature != self._routing_signature:
            self._routing_signature = signature
            self._routing_revision += 1
        return self._routing_revision

    def snapshot(self, now):
        return {
            'goal': self.goal,
            'routing_revision': self.routing_revision(),
            'robots': {
                name: {'x': p['x'], 'y': p['y'],
                       'heading': p['heading'], 'state': p['state'],
                       'route_order': p['route_order'],
                       'returning': p['returning'],
                       'yield_to': p['yield_to'],
                       'yield_junction': p['yield_junction'],
                       'yield_escape_heading': p['yield_escape_heading'],
                       'blocked_behind': p.get('blocked_behind', False),
                       'dead_end_behind': p.get('dead_end_behind', False),
                       'backing_out': p.get('backing_out', False),
                       'route_waiting': p.get('route_waiting', False),
                       'waiting_for': p.get('waiting_for'),
                       'junction_reached': name in self.junction_reached}
                for name, p in self.robots.items()
                if now - p['seen_at'] < PEER_TIMEOUT_SECONDS
            },
            'junctions': list(self.junctions.values()),
            'assignments': dict(self.assignments),
            'goal_plans': self.goal_plan_snapshot(now),
        }
