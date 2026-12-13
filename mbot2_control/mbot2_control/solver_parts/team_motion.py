"""Methods moved from maze_solver.py; behavior is unchanged."""

import json
import math
import time
from std_msgs.msg import String
from .config import (
    LOST_PEER_WAIT_SECONDS,
    PEER_WAIT_TURN_BACK_SECONDS,
    KNOWN_TURN_LATERAL_M,
    KNOWN_TURN_PEER_CLEAR_M,
    DODGE_MIN_ARM_M,
    SIDE_ARM_ON_NODE_M,
    YIELD_CLEARANCE_M,
    YIELD_REAR_CLEARANCE_M,
    YIELD_BRANCH_CLEARANCE_M,
    HEAD_ON_DETECT_M,
    HEAD_ON_HEADING_RAD,
    RGB_FRONT_OFFSET_M,
    JUNCTION_ESCAPE_DISTANCE_M,
    ROUTE_PIVOT_SHIFT_MAX_M,
    ROUTE_UNPLANNED_MIN_AHEAD_M,
    ROUTE_UNPLANNED_LATERAL_M,
    ROUTE_TURN_SLOW_M,
    GOAL_TURN_BACK_LIMIT,
    QUEST_TURN_BACK_GAP_M,
    GOAL_TURN_BACK_WINDOW_M,
    ROUTE_TURN_APPROACH_SPEED,
    ROUTE_ARC_SPEED,
    ROUTE_ARC_RADIUS_M,
    ROUTE_ARC_MIN_RADIUS_M,
    ROUTE_ARC_MAX_TURN_RATE,
    ROUTE_ARC_MIN_TURN_RAD,
    ROUTE_ARC_MAX_TURN_RAD,
    ROUTE_ARC_DONE_RAD,
    ROUTE_ARC_PIVOT_REST_RAD,
    WHEEL_X_OFFSET_M,
    KNOWN_ARM_TOLERANCE_RAD,
    ROUTE_ARC,
    REACQUIRE,
    HEAD_ON_DECISION_SECONDS,
    HEAD_ON_FALLBACK_SECONDS,
    START_LEADER_AHEAD_M,
    START_LEADER_SIDE_M,
    CLEAR_AHEAD_M,
    CLEAR_SIDE_M,
    CONTACT_AHEAD_M,
    CONTACT_SIDE_M,
    PEER_MOVING_M,
    GOAL_SAME_M,
    GOAL_AT_KNOWN_M,
    BACK_OUT_SIGNAL_SECONDS,
    DEAD_END_CLEAR_AT_JUNCTION_M,
    SAME_LINE_LATERAL_M,
    TEAM_MAP_FRESH_SECONDS,
    KNOWN_NODE_RADIUS_M,
    DODGE_MAX_BACK_M,
    DODGE_MIN_BACK_M,
    DODGE_ARM_FREE_M,
    DODGE_CLEAR_M,
    DODGE_WAIT_SECONDS,
    DODGE_REPEAT_M,
    HIDE_DEPTH_M,
    SEARCH,
    FOLLOW,
    APPROACH_JUNCTION,
    JUNCTION_PAUSE,
    JUNCTION_SCAN,
    CENTERING,
    BRANCH_CAPTURE,
    TURNING,
    ALIGN_LINE,
    RETURNING,
    YIELDING,
    YIELD_RESUME,
    YIELD_TURN,
    YIELD_ESCAPE,
    YIELD_WAIT,
    GOAL_REACHED,
    HOLDING,
    GOAL_PARKING,
    PIVOTING_STATES,
    angle_difference,
)


class TeamMotionMixin:
    def _on_odom(self, msg):
        if self.use_ground_truth:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self._update_pose(p.x, p.y, yaw)

    def _on_ground_truth(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id != self.robot_id:
                continue
            p = transform.transform.translation
            q = transform.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            self._update_pose(p.x, p.y, yaw)
            return

    def _update_pose(self, x, y, yaw):
        if self.pose is not None:
            step = math.hypot(x - self.pose[0], y - self.pose[1])
            if step < 0.5:  # ignore odom resets/teleports
                self.distance_total += step
        self.pose = (x, y, yaw)
        if self.odom_origin is None:
            self.odom_origin = self.pose
        self.last_odom_at = time.monotonic()

    def _world_pose(self):
        """Map this robot's independent odom origin to its Gazebo spawn pose."""
        if self.use_ground_truth:
            return self.pose
        if self.pose is None or self.odom_origin is None:
            return None
        x0, y0, yaw0 = self.odom_origin
        sx, sy, syaw = self.spawn_pose
        dx, dy = self.pose[0] - x0, self.pose[1] - y0
        rotation = syaw - yaw0
        return (sx + dx * math.cos(rotation) - dy * math.sin(rotation),
                sy + dx * math.sin(rotation) + dy * math.cos(rotation),
                syaw + angle_difference(self.pose[2], yaw0))

    def _local_from_world(self, x, y, yaw):
        """Map a world (Gazebo) pose into this robot's odom frame."""
        if self.use_ground_truth:
            return (x, y, yaw)
        if self.pose is None or self.odom_origin is None:
            return None
        x0, y0, yaw0 = self.odom_origin
        sx, sy, syaw = self.spawn_pose
        rotation = yaw0 - syaw
        dx, dy = x - sx, y - sy
        return (x0 + dx * math.cos(rotation) - dy * math.sin(rotation),
                y0 + dx * math.sin(rotation) + dy * math.cos(rotation),
                yaw0 + angle_difference(yaw, syaw))

    def _world_sensor_position(self):
        pose = self._world_pose()
        if pose is None:
            return None
        return (pose[0] + RGB_FRONT_OFFSET_M * math.cos(pose[2]),
                pose[1] + RGB_FRONT_OFFSET_M * math.sin(pose[2]))

    def _team_report(self, payload):
        if not self.team_enabled:
            return
        msg = String()
        msg.data = json.dumps({'robot': self.robot_id, **payload})
        self.team_pub.publish(msg)

    def _on_team_decision(self, msg):
        try:
            decision = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(decision, dict) or self._drop_old_run(decision):
            return
        if decision.get('type') is not None:
            if decision.get('robot') == self.robot_id:
                self._on_team_order(decision)
            return
        pending = self.pending_team_request
        if (pending is not None and decision.get('robot') == self.robot_id
                and decision.get('request_id') == pending['request_id']):
            self.team_choice = decision
            self.get_logger().debug(
                f"ทีมจัดทางแยก J{decision.get('junction_id')}: "
                f"{decision.get('choice')} (ร่วมทาง={decision.get('shared', False)})")

    def _on_team_order(self, order):
        """Head-on orders from the team: YIELD, HOLD, GO or CLEAR."""
        kind = order['type']
        self.head_on_wait = None
        if kind == 'YIELD':
            self._begin_escape(order)
        elif kind == 'HOLD':
            self.team_encounter = order
            self.hold_resume_state = RETURNING if self.returning else FOLLOW
            self.get_logger().info('ทีมสั่งให้รอ: เพื่อนกำลังหลบเข้ากิ่งข้าง')
            self._change_state(HOLDING)
        elif kind == 'GO' and self.state == HOLDING:
            self.get_logger().info('ทีมให้ไปต่อได้')
            self.team_encounter = None
            self._change_state(self.hold_resume_state)
        elif kind == 'CLEAR':
            self.escape_cleared = True
        elif kind == 'GOAL_ROUTE':
            if (order.get('turn_back') and not self.returning and self.state in
                    (FOLLOW, APPROACH_JUNCTION, BRANCH_CAPTURE, ALIGN_LINE)):
                self.get_logger().info('ทีมเจอเป้าหมายแล้ว และทางกลับใกล้กว่า: กลับตัวไปเป้าหมาย')
                self._begin_turn_back(None)

    def _apply_quest_turn_back(self):
        """Turn round at once for a new quest that lies behind this robot."""
        # Branches are chosen only at junctions: without this a robot given
        # a quest behind it drove on to the next junction (metres, round
        # corners) before heading for it (Map2 run_p25: mbot2 given J66/3
        # 0.45 m behind it drove 3 m away first).
        quest = self.team_assignment
        if quest is None or self.team_goal is not None:
            return
        # Once per quest junction, not per arm: the team swapping two arms
        # of one junction between robots is the same way to go (MapSwarm1
        # run_p39 r1: mbot4 and mbot5 swapped J82/2 and J82/3 and both
        # turned round again).
        key = quest.get('junction_id')
        if key == self.quest_turned_for or not quest.get('turn_back'):
            return  # once per quest; the team works the flag out afresh
        if self.distance_total - self.last_team_turn_back_at < QUEST_TURN_BACK_GAP_M:
            # Turned round for the team just now: drive on to the next
            # junction, where the team routes it with this quest anyway.
            # Quests change as robots move; turning for each change drove
            # robots to and fro (run_p39 r1: 4-10 such turns per robot).
            return
        if (self.returning or self.escape is not None or self.state != FOLLOW
                or self.distance_total < self.trigger_resume_distance):
            # Only on a line, well clear of the junction it just left: turned
            # round sooner it would drive back over that junction unseen
            # (junction detection is still off), which is what happened to
            # mbot3 0.17 m past J139 in Map2 run_p26; it ended lost.
            return
        self.quest_turned_for = key
        self.last_team_turn_back_at = self.distance_total
        self.get_logger().info(
            f"ได้ภารกิจ J{key} กิ่ง {quest.get('direction')} ซึ่งอยู่ข้างหลัง: กลับตัวไปทำทันที")
        self._begin_turn_back(None)

    def _apply_goal_plan(self, now):
        """Follow the route the team planned to the goal (after the shortcut window)."""
        plan = self.goal_plan
        if (not self.team_enabled or plan is None or plan.get('phase') != 'ROUTE'
                or self.state in (GOAL_PARKING, GOAL_REACHED) or self.escape is not None):
            return
        if plan.get('plan_id') != self.goal_plan_id:
            self.goal_plan_id = plan.get('plan_id')
            self.route_steps = [dict(step) for step in plan.get('route', [])]
            self.route_after = FOLLOW
            # No known route yet: ask at each junction as before.
            self.goal_route_active = bool(self.route_steps)
            nodes = ' -> '.join(f"J{step['node']}" for step in self.route_steps)
            self.get_logger().info(
                f"ทีมวางเส้นทางไปเป้าหมายให้ ({plan.get('reason')}): {nodes or 'ยังไม่มี'}")
            if self.goal_route_active:
                # A prefetched answer may point elsewhere: the plan wins.
                self._drop_ahead_request()
        if (plan.get('turn_back') and plan.get('assumed_returning') == self.returning
                and now >= self.goal_turn_hold_until
                and self.state in (FOLLOW, APPROACH_JUNCTION, BRANCH_CAPTURE,
                                   ALIGN_LINE, RETURNING)):
            # A plan that keeps turning the robot round is wrong, whatever
            # the cause (MapSwarm1 run_p38 r2: mbot5, 30 turns in 80 s on
            # one leg): drive on to the next node, where the route is
            # worked out from a node both sides agree on.
            recent = [d for d in self.goal_turn_backs
                      if self.distance_total - d <= GOAL_TURN_BACK_WINDOW_M]
            self.goal_turn_backs = recent
            if len(recent) >= GOAL_TURN_BACK_LIMIT:
                if not self.goal_turn_back_ignored:
                    self.goal_turn_back_ignored = True
                    self.get_logger().warning(
                        f'แผนสั่งกลับตัว {len(recent)} ครั้งในระยะ '
                        f'{GOAL_TURN_BACK_WINDOW_M:.1f} ม.: ไม่กลับตัว วิ่งต่อไปแยกถัดไปก่อน')
                return
            self.goal_turn_back_ignored = False
            self.goal_turn_backs.append(self.distance_total)
            self.get_logger().info('ทางไปเป้าหมายอยู่ข้างหลัง: กลับตัวตามแผนของทีม')
            self._begin_turn_back(None)
            if self.state == TURNING:
                # Until the team sees the turn in our POSE, ignore turn_back.
                self.goal_turn_hold_until = now + 3.0

    def _arrive_with_route_step(self):
        """Cross straight or turn onto the exit at a node of the planned route."""
        # Returns 'pass', 'turn', or None when this node is not on the route.
        hx, hy = self.outer_hit_world
        index = next((i for i, step in enumerate(self.route_steps)
                      if math.hypot(step['x'] - hx, step['y'] - hy) <= 0.15), None)
        if index is None:
            return self._pass_unplanned_node(hx, hy)
        del self.route_steps[:index]  # nodes the robot already went past
        step = self.route_steps.pop(0)
        self._team_report({'type': 'ROUTE_STEP', 'node': step['node'],
                           'exit_dir': step['exit_dir']})
        self.active_junction_world = (step['x'], step['y'])
        self.trigger_resume_distance = self.distance_total + JUNCTION_ESCAPE_DISTANCE_M
        turn = angle_difference(float(step['heading']), self._world_pose()[2])
        if abs(turn) <= 0.35:
            self.get_logger().info(f"ผ่าน J{step['node']} ตรงไปตามแผนไปเป้าหมาย")
            self.returning = False
            if self.state != FOLLOW:
                self._change_state(FOLLOW)
            self.outer_hit_position = None
            self.outer_hit_world = None
            self.outer_hit_sides = set()
            return 'pass'
        self.get_logger().info(f"J{step['node']}: เลี้ยวตามแผนไปเป้าหมาย")
        self.branch_angle = turn
        self.branch_target_yaw = self.pose[2] + turn
        # Pivot on the mapped node, not on the hit: a wobble can touch an
        # outer sensor up to ~10 cm before the corner (MapLoop1: every turn
        # that pivoted 7-10 cm short drove beside the new arm, never onto it).
        heading = self._world_pose()[2]
        along = ((step['x'] - hx) * math.cos(heading)
                 + (step['y'] - hy) * math.sin(heading))
        along = max(-ROUTE_PIVOT_SHIFT_MAX_M, min(ROUTE_PIVOT_SHIFT_MAX_M, along))
        px, py = self.outer_hit_position
        self.center_target = (px + along * math.cos(self.pose[2]),
                              py + along * math.sin(self.pose[2]))
        self.center_heading = self.pose[2]
        self.scan_pending = False
        self.await_ahead_choice = False
        self.junction_needs_request = False
        if (ROUTE_ARC_MIN_TURN_RAD <= abs(turn) <= ROUTE_ARC_MAX_TURN_RAD
                and self._begin_route_arc(step, turn)):
            return 'turn'
        self.center_on_axle = True
        self._change_state(CENTERING)
        return 'turn'

    def _route_turn_speed_cap(self):
        """Approach speed near a planned turn, else None (no cap)."""
        if not self.goal_route_active:
            return self._known_turn_speed_cap()
        if not self.route_steps or self.escape is not None:
            return None
        world = self._world_pose()
        if world is None:
            return None
        step = self.route_steps[0]
        if math.hypot(step['x'] - world[0], step['y'] - world[1]) > ROUTE_TURN_SLOW_M:
            return None
        turn = angle_difference(float(step['heading']), world[2])
        return ROUTE_TURN_APPROACH_SPEED if abs(turn) > 0.35 else None

    def _begin_route_arc(self, step, turn, keep_leg=False):
        """Turn onto a planned exit as one arc round the node; False if too late."""
        world = self._world_pose()
        ax = world[0] + WHEEL_X_OFFSET_M * math.cos(world[2])
        ay = world[1] + WHEEL_X_OFFSET_M * math.sin(world[2])
        # How far the axle still is from the node: the arc's radius, with
        # any extra driven straight first, so the arc ends on the new line.
        along = ((step['x'] - ax) * math.cos(world[2])
                 + (step['y'] - ay) * math.sin(world[2]))
        if along < ROUTE_ARC_MIN_RADIUS_M:
            return False
        radius = min(along, ROUTE_ARC_RADIUS_M)
        straight = along - radius
        self.route_arc = {
            'keep_leg': keep_leg,
            'target': self.pose[2] + turn, 'heading': self.pose[2],
            'side': 1.0 if turn > 0 else -1.0, 'radius': radius,
            'start': self.distance_total, 'straight': straight,
            # Twice the arc's length: blocked or slipping, pivot the rest.
            'limit': straight + 2.0 * radius * abs(turn)}
        self._change_state(ROUTE_ARC)
        return True

    def _route_arc_step(self, cmd):
        """Drive the planned-turn arc; at its end square up on the new line."""
        arc = self.route_arc
        driven = self.distance_total - arc['start']
        error = angle_difference(arc['target'], self.pose[2])
        if driven < arc['straight']:
            cmd.linear.x = ROUTE_ARC_SPEED
            cmd.angular.z = max(-0.5, min(0.5, 1.5 * angle_difference(
                arc['heading'], self.pose[2])))
            return
        if error * arc['side'] > ROUTE_ARC_DONE_RAD and driven < arc['limit']:
            speed = min(ROUTE_ARC_SPEED, ROUTE_ARC_MAX_TURN_RATE * arc['radius'])
            cmd.linear.x = speed
            cmd.angular.z = arc['side'] * speed / arc['radius']
            return
        self.route_arc = None
        # Re-arm junction detection from here, as after a pivot.
        self.trigger_resume_distance = self.distance_total + JUNCTION_ESCAPE_DISTANCE_M
        if arc.get('keep_leg'):
            # Round a corner: the same corridor, as a pivot of kind CORNER.
            after = RETURNING if self.returning else FOLLOW
        else:
            self.returning = False
            self.wait_for_yellow_clear = True
            self._new_segment()
            after = FOLLOW
        self.line_search_after = after
        if abs(error) > ROUTE_ARC_PIVOT_REST_RAD:
            # Ran out of arc: pivot the rest and capture the line as before.
            self.get_logger().warning('เลี้ยวโค้งไม่ครบ: หมุนอยู่กับที่ส่วนที่เหลือ')
            self._start_turn(error, after, 'CORNER' if arc.get('keep_leg') else 'BRANCH')
            return
        self.reacquire_anchor = (self.pose[0], self.pose[1], arc['target'])
        self._change_state(REACQUIRE)

    # -- Known turns: arc round them without stopping to square up -------
    # A junction or corner the team map knows well needs no stop: the robot
    # turns onto the way out as one arc, as on the planned route after the
    # goal. Unexplored ways still get the stop, the squaring up and the
    # measured heading the team map is built from.

    def _known_turns_on(self):
        return (self.team_enabled and self.black_mode and not self.goal_route_active
                and self.escape is None
                and time.monotonic() - self.last_team_state_at <= TEAM_MAP_FRESH_SECONDS)

    def _known_corner_exit(self, node, yaw):
        """Exit heading of a fully mapped corner entered facing yaw, else None."""
        if node.get('kind') != 'CORNER' or len(node.get('branches', {})) != 2:
            return None
        arms = [(branch.get('heading', int(key) * math.pi / 2), branch)
                for key, branch in node['branches'].items()]
        if any(branch.get('leads_to') is None or branch.get('status') == 'BLOCKED'
               for _, branch in arms):
            return None  # one end not mapped yet
        back = [h for h, _ in arms if abs(angle_difference(h, yaw + math.pi))
                <= KNOWN_ARM_TOLERANCE_RAD]
        out = [h for h, _ in arms if abs(angle_difference(h, yaw + math.pi))
               > KNOWN_ARM_TOLERANCE_RAD]
        if len(back) != 1 or len(out) != 1:
            return None  # not entered along one of its arms
        return out[0]

    def _known_turn_speed_cap(self):
        """Approach speed before a known turn it will arc round, else None."""
        if not self._known_turns_on():
            return None
        world = self._world_pose()
        if world is None:
            return None
        yaw = world[2]
        ahead = self.ahead_request
        choice = self.team_choice
        target = None
        if ahead is not None:
            if (choice is not None and choice.get('choice') not in (None, 'straight')
                    and 'heading' in choice
                    and choice.get('request_id') == ahead['request_id']):
                target = (ahead['node'], float(choice['heading']))
        else:
            for node in self.team_nodes:
                exit_heading = self._known_corner_exit(node, yaw)
                if exit_heading is None:
                    continue
                dx, dy = node['x'] - world[0], node['y'] - world[1]
                along = dx * math.cos(yaw) + dy * math.sin(yaw)
                lateral = abs(-dx * math.sin(yaw) + dy * math.cos(yaw))
                if 0.0 <= along <= ROUTE_TURN_SLOW_M and lateral <= KNOWN_TURN_LATERAL_M:
                    target = (node, exit_heading)
                    break
        if target is None:
            return None
        node, exit_heading = target
        if math.hypot(node['x'] - world[0], node['y'] - world[1]) > ROUTE_TURN_SLOW_M:
            return None
        if abs(angle_difference(exit_heading, yaw)) <= 0.35:
            return None
        return ROUTE_TURN_APPROACH_SPEED

    def _arc_round_known(self, node, exit_heading, sides, keep_leg=False):
        """Start one arc onto a known way out; False to stop and pivot as before."""
        world = self._world_pose()
        turn = angle_difference(exit_heading, world[2])
        if not ROUTE_ARC_MIN_TURN_RAD <= abs(turn) <= ROUTE_ARC_MAX_TURN_RAD:
            return False
        side = 'left' if turn > 0 else 'right'
        if side not in sides:
            return False  # the sensors have not seen that arm: check it standing
        if any(math.hypot(peer['x'] - node['x'], peer['y'] - node['y']) < KNOWN_TURN_PEER_CLEAR_M
               for peer in self.team_peers.values()):
            return False  # a teammate near: meet it squared up on the node
        return self._begin_route_arc(node, turn, keep_leg)

    def _arc_at_known_corner(self):
        """At a fully mapped corner: report it and arc round; False if not one."""
        if not self._known_turns_on() or self.outer_hit_world is None:
            return False
        hx, hy = self.outer_hit_world
        yaw = self._world_pose()[2]
        node = min(self.team_nodes, default=None,
                   key=lambda n: math.hypot(n['x'] - hx, n['y'] - hy))
        if node is None or math.hypot(node['x'] - hx, node['y'] - hy) > 0.15:
            return False
        exit_heading = self._known_corner_exit(node, yaw)
        if exit_heading is None:
            return False
        sides = set(self.outer_hit_sides)
        if len(sides) != 1:
            return False  # both sides lit: maybe an arm the map lacks, so scan
        if not self._arc_round_known(node, exit_heading, sides, keep_leg=True):
            return False
        self._report_node('CORNER', (node['x'], node['y']), yaw, exit_heading=exit_heading)
        self.get_logger().info(
            f"มุม J{node['id']} ทีมรู้แล้ว: เลี้ยวโค้งเลย ไม่หยุดจัดตัว")
        return True

    def _pass_unplanned_node(self, hx, hy):
        """Drive straight over a node the plan does not list when it points on."""
        # The team map can miss a junction between two planned nodes (a link
        # it ignored: MapLoop1 run_p11 J49 between J37 and J40). If the next
        # planned node lies straight ahead, the line goes on there: cross
        # without stopping to scan. Otherwise None: scan and ask as before.
        if not self.route_steps:
            return None
        step = self.route_steps[0]
        heading = self._world_pose()[2]
        dx, dy = step['x'] - hx, step['y'] - hy
        along = dx * math.cos(heading) + dy * math.sin(heading)
        lateral = abs(-dx * math.sin(heading) + dy * math.cos(heading))
        if along < ROUTE_UNPLANNED_MIN_AHEAD_M or lateral > ROUTE_UNPLANNED_LATERAL_M:
            return None
        self.get_logger().info(
            f"เจอแยกที่ไม่อยู่ในแผน แต่ J{step['node']} ถัดไปอยู่ตรงหน้า: ผ่านตรงไปไม่หยุดสแกน")
        self.returning = False
        if self.state != FOLLOW:
            self._change_state(FOLLOW)
        self.trigger_resume_distance = self.distance_total + JUNCTION_ESCAPE_DISTANCE_M
        self.outer_hit_position = None
        self.outer_hit_world = None
        self.outer_hit_sides = set()
        return 'pass'

    def _on_head_on(self, name, peer):
        """Ask the team who hides; True while this robot must stay put."""
        now = time.monotonic()
        if self.head_on_fallback_until.get(name, 0.0) <= now:
            if self.head_on_wait is None or self.head_on_wait['peer'] != name:
                self.head_on_wait = {'peer': name, 'since': now}
                self._team_report({'type': 'HEAD_ON', 'peer': name})
            if now - self.head_on_wait['since'] < HEAD_ON_DECISION_SECONDS:
                return True
            self.get_logger().warning('ทีมไม่ตอบเรื่องหุ่นสวนกัน: ใช้กฎลำดับเดิม')
            self.head_on_wait = None
            self.head_on_fallback_until[name] = now + HEAD_ON_FALLBACK_SECONDS
        if self._peer_has_priority(name, peer):
            self._begin_yield(name)
            return True
        return False

    def _update_dead_end_behind(self):
        """Forget the dead end behind once back at a junction with room."""
        if not self.dead_end_behind:
            return
        pose = self._world_pose()
        if pose is None:
            return
        for node in self.team_nodes:
            if (node.get('kind') == 'JUNCTION'
                    and math.hypot(node['x'] - pose[0], node['y'] - pose[1])
                    <= DEAD_END_CLEAR_AT_JUNCTION_M):
                self.dead_end_behind = False
                return

    def _turn_back_patience(self, peer):
        """Seconds to wait on a teammate in front before leaving the corridor to it."""
        # One hiding in a side arm for us may take a while (seed7 p48: mbot2
        # lost the line turning into the arm at J24, and mbot1 turned back
        # after the usual wait, though mbot2 was making room for it). It only
        # needs longer, not for ever: a robot stuck for good is left as before.
        if peer.get('dodging_for') == self.robot_id:
            return LOST_PEER_WAIT_SECONDS
        return PEER_WAIT_TURN_BACK_SECONDS

    def _should_turn_back(self, name, peer):
        """Decide which of two robots meeting head-on turns round (both agree)."""
        # Already hiding for the other: it is the one making room, whatever
        # the rules below say now (both sides read the same dodge flag).
        if self.escape is not None and self.escape.get('local') and self.escape['peer'] == name:
            return True
        if peer.get('dodging_for') == self.robot_id:
            return False
        # A robot coming out of a dead end has nowhere to go but out: turning
        # it round only drives it into the wall again. MapLoop1, 3 robots: one
        # turned for a teammate, hit the wall, turned back, met it again, for
        # good; the two behind waited on it the whole time.
        mine, theirs = self.dead_end_behind, bool(peer.get('dead_end_behind', False))
        if mine != theirs:
            return theirs
        mine = self._peer_behind_close()
        theirs = bool(peer.get('blocked_behind', False))
        if mine != theirs:
            return theirs  # the one with a teammate on its tail cannot turn
        mine, theirs = self.returning, bool(peer.get('returning', False))
        if mine != theirs:
            return theirs  # one is leaving a dead end: the other gives way
        return self._peer_has_priority(name, peer)

    def _begin_turn_back(self, peer, dodge=False):
        """Meeting a teammate head-on: it already explores this corridor."""
        if self.dead_end_behind:
            return  # only a wall behind: the others make room instead
        if self.team_enabled and not self.start_gate_open and self.state == SEARCH:
            # Still waiting in the start box, off the line: turned round it
            # faces out of the box and finds no line again (Map2 run_p26:
            # mbot5 turned for mbot4 and stood lost for the whole run).
            return
        if self._peer_behind_close():
            # Turning would swing into the teammate behind. Wait, and ask it
            # (and any queue behind it) to turn first, so the way opens.
            self.back_out_until = time.monotonic() + BACK_OUT_SIGNAL_SECONDS
            return
        if self.escape is not None and self.escape.get('local'):
            # Met someone else on the way to the hiding spot: the old rule.
            self._drop_dodge()
        elif dodge and peer is not None and self._begin_dodge(peer):
            return
        if (self.state == CENTERING and not self.junction_needs_request
                and not self.scan_pending and not self.await_ahead_choice
                and self.active_team_branch is not None):
            # The branch was chosen at this junction but not entered yet.
            self._team_report({'type': 'CANCEL_BRANCH',
                               'request_id': self.active_team_branch['request_id']})
            self.team_route_order = self.active_team_branch['previous_route_order']
            self.team_route_order_local = self.team_route_order is not None
            self.active_team_branch = None
        elif self.active_team_branch is not None:
            self._team_report({'type': 'RELEASE_BRANCH', **self.active_team_branch,
                               'peer': peer})
            self.active_team_branch = None
        if self.pending_team_request is not None:
            self._team_report({'type': 'CANCEL_BRANCH',
                               'request_id': self.pending_team_request['request_id']})
            self.pending_team_request = None
            self.team_choice = None
        self.ahead_request = None
        self.await_ahead_choice = False
        self.junction_needs_request = False
        self.scan_pending = False
        self.center_on_axle = False
        if peer is not None:
            self.get_logger().info(f'กลับตัวให้ {peer}: ทางนี้มีเพื่อนสำรวจอยู่แล้ว')
        side = self._side_arm_instead_of_turning_back()
        if side is not None:
            # On a mapped node with no line straight back: a U-turn there
            # faces bare floor (MapSwarm1 run_p38 r2: mbot1 turned round for
            # mbot3 on T-junction J44, lost the line and swept twice while
            # mbot3 waited). Leave by a side arm instead.
            self.get_logger().info(
                f"กลับตัวกลางแยก J{side[0]} แต่ข้างหลังไม่มีเส้น: เลี้ยวเข้ากิ่งข้างแทน")
            self.returning = False
            self._start_turn(side[1], FOLLOW, 'BRANCH')
            return
        if self.returning:
            # Heading back already: turn round and explore on, asking anew.
            self.returning = False
            self._start_turn(math.pi, FOLLOW, 'CORNER')
        else:
            self._start_turn(math.pi, RETURNING, 'UTURN')

    def _side_arm_instead_of_turning_back(self):
        """(node id, turn) to a side arm when a U-turn here meets no line, else None."""
        world = self._world_pose()
        if world is None:
            return None
        axle = (world[0] + WHEEL_X_OFFSET_M * math.cos(world[2]),
                world[1] + WHEEL_X_OFFSET_M * math.sin(world[2]))
        node = self._known_node(axle)
        if node is None:
            return None
        if math.hypot(node['x'] - axle[0], node['y'] - axle[1]) > SIDE_ARM_ON_NODE_M:
            # Up the arm already: a quarter turn here faces along the side arm
            # but beside it (MapSwarm1 p40 check: 0.1 m up, it drove 0.25 m
            # parallel to the line). A U-turn brings it back to the node.
            return None
        back = world[2] + math.pi
        headings = [branch.get('heading', int(key) * math.pi / 2)
                    for key, branch in node['branches'].items()]
        if not headings or any(abs(angle_difference(h, back)) <= KNOWN_ARM_TOLERANCE_RAD
                               for h in headings):
            return None  # a line straight back: turn round as usual
        sides = [angle_difference(h, world[2]) for h in headings
                 if abs(angle_difference(h, world[2])) > KNOWN_ARM_TOLERANCE_RAD]
        if not sides:
            return None
        # The arm nearest straight back, so the robot leaves the peer's way.
        turn = max(sides, key=lambda t: (abs(t), t))
        return node['id'], turn

    # -- Head-on dodge: hide in a side arm close behind, then carry on ----

    def _begin_dodge(self, peer):
        """Give way by hiding in a side arm of the junction just behind; True if so."""
        # Turning round drove the robot back to the previous junction (metres,
        # round corners) and dropped its job. Instead: back to the junction
        # just behind (<= 0.8 m), into a side arm, wait for the teammate to
        # pass, then out and on the same way with the same job.
        if (not self.black_mode or self.head_on_hiding or self.escape is not None
                or self.state not in (FOLLOW, RETURNING, APPROACH_JUNCTION,
                                      REACQUIRE, ALIGN_LINE, BRANCH_CAPTURE)):
            return False
        last = self.dodge_last
        if (last is not None and last['peer'] == peer
                and self.distance_total - last['at'] < DODGE_REPEAT_M):
            return False  # it came back at us: dodging again only loops
        plan = self._dodge_plan()
        if plan is None:
            return False
        node, key, hide_heading, leg_heading, behind = plan
        if self.pending_team_request is not None:
            self._team_report({'type': 'CANCEL_BRANCH',
                               'request_id': self.pending_team_request['request_id']})
            self.pending_team_request = None
            self.team_choice = None
        # The branch being worked is kept: the robot comes back to it.
        self.ahead_request = None
        self.await_ahead_choice = False
        self.junction_needs_request = False
        self.scan_pending = False
        self.center_on_axle = False
        self.outer_hit_position = None
        self.outer_hit_world = None
        self.outer_hit_sides = set()
        self.escape = {'hide_node': node['id'], 'hide_dir': int(key),
                       'hide_heading': hide_heading, 'hiding': False, 'hide_center': None,
                       'local': True, 'peer': peer, 'node_xy': (node['x'], node['y']),
                       'resume_heading': leg_heading, 'returning': self.returning,
                       'saved_steps': self.route_steps, 'saved_after': self.route_after,
                       'wait': None}
        self.escape_cleared = False
        self.route_steps = [{'node': node['id'], 'x': node['x'], 'y': node['y'],
                             'heading': hide_heading}]
        self.route_after = YIELD_ESCAPE
        self.get_logger().info(
            f"หลบ {peer} เข้ากิ่ง {key} ของ J{node['id']} ที่อยู่ข้างหลัง {behind:.2f} ม. "
            'แล้วกลับมาทำงานเดิม (ไม่กลับตัวไปไกล)')
        if behind < DODGE_MIN_BACK_M:
            self._follow_route_step(node)  # on the node: turn into the arm now
        else:
            # Back to the node along the line: its outer-sensor hit there
            # brings the turn into the arm (as for the team's hiding order).
            self.trigger_resume_distance = self.distance_total
            self.turn_target = self.pose[2] + math.pi
            self._change_state(YIELD_TURN)
        return True

    def _dodge_plan(self):
        """(node, arm key, arm heading, leg heading, metres behind) to hide in, or None."""
        world = self._world_pose()
        if (world is None or not self.team_nodes
                or time.monotonic() - self.last_team_state_at > TEAM_MAP_FRESH_SECONDS):
            return None
        heading = world[2]
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        ax = world[0] + WHEEL_X_OFFSET_M * cos_h
        ay = world[1] + WHEEL_X_OFFSET_M * sin_h
        nearest = None  # the first node behind on this line
        for node in self.team_nodes:
            dx, dy = node['x'] - ax, node['y'] - ay
            behind = -(dx * cos_h + dy * sin_h)
            lateral = abs(-dx * sin_h + dy * cos_h)
            on_it = math.hypot(dx, dy) <= KNOWN_NODE_RADIUS_M
            if not on_it and (behind < DODGE_MIN_BACK_M or behind > DODGE_MAX_BACK_M
                              or lateral > KNOWN_NODE_RADIUS_M):
                continue
            behind = 0.0 if on_it else behind
            if nearest is None or behind < nearest[0]:
                nearest = (behind, node)
        if nearest is None or nearest[1].get('kind') != 'JUNCTION':
            return None
        behind, node = nearest
        arms = {key: branch.get('heading', int(key) * math.pi / 2)
                for key, branch in node.get('branches', {}).items()}
        leg = next((h for h in arms.values()
                    if abs(angle_difference(h, heading)) <= KNOWN_ARM_TOLERANCE_RAD), None)
        if leg is None:
            return None  # not on one of its arms: the map does not fit
        for peer in self.team_peers.values():
            dx, dy = peer['x'] - ax, peer['y'] - ay
            back = -(dx * cos_h + dy * sin_h)
            if (-0.05 < back < behind + DODGE_ARM_FREE_M
                    and abs(-dx * sin_h + dy * cos_h) < SAME_LINE_LATERAL_M):
                return None  # a teammate between us and the node, or on it
        kinds = {n['id']: n.get('kind') for n in self.team_nodes}
        places = {n['id']: (n['x'], n['y']) for n in self.team_nodes}
        best = None
        for key, arm in arms.items():
            if abs(angle_difference(arm, leg)) <= KNOWN_ARM_TOLERANCE_RAD:
                continue
            spot = (node['x'] + HIDE_DEPTH_M * math.cos(arm),
                    node['y'] + HIDE_DEPTH_M * math.sin(arm))
            if any(math.hypot(p['x'] - spot[0], p['y'] - spot[1]) < DODGE_ARM_FREE_M
                   for p in self.team_peers.values()):
                continue
            branch = node['branches'][key]
            leads = branch.get('leads_to') or {}
            far = places.get(leads.get('node'))
            if far is not None and math.hypot(far[0] - node['x'],
                                              far[1] - node['y']) < DODGE_MIN_ARM_M:
                # A stub: the wall at its end stops the robot short of the
                # hiding depth, still in the way (MapSwarm1 p41: mbot5 hid in
                # J17's 0.24 m dead end, stopped 0.12 m in; it and mbot4 then
                # waited for each other for good).
                continue
            if branch.get('status') == 'BLOCKED' and far is None:
                continue  # blocked by failed tries, length unknown: maybe no line at all
            owner = branch.get('owner')
            if kinds.get(leads.get('node')) == 'GOAL' or (
                    branch.get('status') == 'CLAIMED' and owner not in (None, self.robot_id)):
                rank = 3  # teammates head that way
            elif branch.get('status') == 'BLOCKED':
                rank = 0  # a dead end: nobody is sent there
            elif leads:
                rank = 1  # explored
            else:
                rank = 2  # open: the teammate may be sent there
            straight_on = abs(angle_difference(arm, leg + math.pi)) <= KNOWN_ARM_TOLERANCE_RAD
            score = (rank, straight_on)
            if best is None or score < best[0]:
                best = (score, key, arm)
        if best is None:
            return None
        return node, best[1], best[2], leg, behind

    def _dodge_wait_step(self, now):
        """Hidden in the side arm: True if the robot left the hiding spot for good."""
        escape = self.escape
        pose = self._world_pose()
        for name, peer in self.team_peers.items():
            dx, dy = peer['x'] - pose[0], peer['y'] - pose[1]
            forward = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
            side = abs(-dx * math.sin(pose[2]) + dy * math.cos(pose[2]))
            if (-YIELD_REAR_CLEARANCE_M < forward < 0.0 and side < SAME_LINE_LATERAL_M
                    and abs(angle_difference(peer.get('heading', 0.0), pose[2])) < math.pi / 4
                    and peer.get('state') not in PIVOTING_STATES):
                # A teammate turned into this arm behind us: waiting blocks
                # it for good. Drive on down the arm, as a turn back would.
                self.get_logger().info(
                    f'{name} ตามเข้ามาในกิ่งที่หลบ: วิ่งต่อไปตามกิ่งนี้แทน')
                self._drop_dodge()
                if self.active_team_branch is not None:
                    self._team_report({'type': 'RELEASE_BRANCH', **self.active_team_branch,
                                       'peer': name})
                    self.active_team_branch = None
                self.returning = False
                self.trigger_resume_distance = self.distance_total
                self._change_state(FOLLOW)
                return True
        peer = self.team_peers.get(escape['peer'])
        if peer is None or self._dodge_peer_passed(peer):
            self.get_logger().info(
                f"{escape['peer']} ผ่านไปแล้ว: ออกจากกิ่งที่หลบ กลับไปทำงานเดิม")
            self.escape_cleared = True
            return False
        wait = escape['wait']
        if wait is None:
            escape['wait'] = {'since': now}
            self._peer_moved_on(escape['wait'], peer, now)
        elif self._peer_moved_on(wait, peer, now):
            pass  # still coming
        elif now - wait['since'] > DODGE_WAIT_SECONDS:
            self.get_logger().warning(
                f"{escape['peer']} ไม่ขยับมา {DODGE_WAIT_SECONDS:.0f} วินาที: "
                'ออกจากกิ่งที่หลบไปทำงานเดิม')
            self.escape_cleared = True
        return False

    def _dodge_peer_passed(self, peer):
        """The teammate we hid from is clear of our leg and of the junction."""
        escape = self.escape
        jx, jy = escape['node_xy']
        dx, dy = peer['x'] - jx, peer['y'] - jy

        def along_and_side(heading):
            return (dx * math.cos(heading) + dy * math.sin(heading),
                    abs(-dx * math.sin(heading) + dy * math.cos(heading)))
        leg = escape['resume_heading']
        along_leg, side_leg = along_and_side(leg)
        if along_leg > -0.05 and side_leg < SAME_LINE_LATERAL_M:
            # Still on our leg: clear only if it turned away from the node
            # (we follow it); coming on, it has not passed yet.
            return (abs(angle_difference(peer.get('heading', 0.0), leg)) < math.pi / 2
                    and peer.get('state') not in PIVOTING_STATES)
        along_arm, side_arm = along_and_side(escape['hide_heading'])
        if along_arm > 0.05 and side_arm < SAME_LINE_LATERAL_M:
            return False  # in our arm: _dodge_wait_step deals with it
        return math.hypot(dx, dy) > DODGE_CLEAR_M

    def _resume_after_dodge(self):
        """Back on the junction after hiding: on along the leg, same job."""
        escape = self.escape
        self._drop_dodge()
        self.dodge_last = {'peer': escape['peer'], 'at': self.distance_total}
        self.trigger_resume_distance = self.distance_total + JUNCTION_ESCAPE_DISTANCE_M
        turn = angle_difference(escape['resume_heading'], self._world_pose()[2])
        self._start_turn(turn, RETURNING if self.returning else FOLLOW, 'ROUTE')

    def _drop_dodge(self):
        """Forget the hiding spot; the route and the direction of travel come back."""
        escape = self.escape
        self.escape = None
        self.escape_cleared = False
        self.route_steps = escape['saved_steps']
        self.route_after = escape['saved_after']
        self.returning = escape['returning']

    def _begin_escape(self, order):
        """Turn round and drive the team's route to a branch to hide in."""
        self.team_encounter = order
        self.escape = {'hide_node': order['hide_node'], 'hide_dir': order['hide_dir'],
                       'hide_heading': float(order['hide_heading']),
                       'hiding': False, 'hide_center': None}
        self.escape_cleared = False
        self.route_steps = list(order['route'])
        self.route_after = YIELD_ESCAPE
        self.turn_target = self.pose[2] + math.pi
        self.get_logger().info(
            f"ทีมให้หลบ: กลับหัวแล้วไปหลบที่ J{order['hide_node']}")
        self._change_state(YIELD_TURN)

    def _follow_route_step(self, node):
        """At the next node of the route, turn onto its exit; False otherwise."""
        if not self.route_steps or self.route_steps[0]['node'] != node['id']:
            return False
        step = self.route_steps.pop(0)
        world_yaw = self._world_pose()[2]
        self.trigger_resume_distance = self.distance_total + JUNCTION_ESCAPE_DISTANCE_M
        if not self.route_steps and self.escape is not None:
            self.escape['hiding'] = True
            self.escape['hide_center'] = self._axle_point(self._world_pose())
        self._start_turn(angle_difference(float(step['heading']), world_yaw),
                         self.route_after, 'ROUTE')
        return True

    def _hide_depth(self):
        """How far the axle is along the hiding branch from its junction."""
        ax, ay = self._axle_point(self._world_pose())
        hx, hy = self.escape['hide_center']
        heading = self.escape['hide_heading']
        return (ax - hx) * math.cos(heading) + (ay - hy) * math.sin(heading)

    def _resume_after_hiding(self):
        """Back at the hiding junction's centre: ask the team as usual."""
        escape = self.escape
        hx, hy = escape['hide_center']
        node = next((n for n in self.team_nodes if n['id'] == escape['hide_node']), None)
        approach = escape['hide_heading'] + math.pi
        self.scan_hits = {'straight': [], 'left': [], 'right': []}
        for key, branch in (node or {'branches': {}})['branches'].items():
            if int(key) == escape['hide_dir']:
                continue
            heading = branch.get('heading', int(key) * math.pi / 2)
            self._bin_scan_angle(angle_difference(heading, approach))
        exits = {name: approach + sum(angles) / len(angles)
                 for name, angles in self.scan_hits.items() if angles}
        local_approach = self.pose[2] + angle_difference(approach, self._world_pose()[2])
        index = next((i for i in range(len(self.junctions) - 1, -1, -1)
                      if math.hypot(self.junctions[i]['world_position'][0] - hx,
                                    self.junctions[i]['world_position'][1] - hy) <= 0.25),
                     None)
        if index is None:
            self.junction_count += 1
            self.junctions.append({'id': self.junction_count})
        else:
            self.junctions = self.junctions[:index + 1]
        self.junctions[-1].update({
            'position': self._axle_point(self.pose), 'world_position': (hx, hy),
            'heading': local_approach, 'world_heading': approach,
            'left_open': 'left' in exits, 'right_open': 'right' in exits,
            'straight_open': 'straight' in exits, 'exit_headings': exits})
        self.active_junction_world = (hx, hy)
        self.returning = False
        self.escape = None
        self.team_encounter = None
        self.escape_cleared = False
        self.route_steps = []
        self.get_logger().info('เพื่อนผ่านแล้ว: ออกจากที่หลบและขอทางจากทีม')
        self._request_team_branch(
            False, 'left' in exits, 'right' in exits, (hx, hy),
            straight_open='straight' in exits, approach_heading=approach,
            exit_headings=exits, offer_back=False)  # back = the hiding branch
        self._change_state(JUNCTION_PAUSE)

    def _on_team_state(self, msg):
        try:
            data = json.loads(msg.data)
            if self._drop_old_run(data):
                return
            if data.get('run_id') is not None:
                self.team_run_id = data['run_id']
            self.team_goal = data.get('goal')
            self.team_goals = data.get('goals') or []
            self.goal_plan = (data.get('goal_plans') or {}).get(self.robot_id)
            self.team_assignment = (data.get('assignments') or {}).get(self.robot_id)
            # Nearest line on the team map while this robot is lost (world).
            self.team_line_hint = (data.get('line_hints') or {}).get(self.robot_id)
            self.team_routing_revision = data.get('routing_revision')
            self.team_nodes = data.get('junctions', [])
            self.team_peers = {
                name: position for name, position in data.get('robots', {}).items()
                if name != self.robot_id
            }
            own = data.get('robots', {}).get(self.robot_id)
            if (not self.team_route_order_local and own is not None
                    and own.get('route_order') is not None):
                self.team_route_order = int(own['route_order'])
            self.last_team_state_at = time.monotonic()
        except (ValueError, TypeError, AttributeError):
            return

    def _peer_ahead(self):
        pose = self._world_pose()
        if pose is None:
            return None
        closest = None
        for name, peer in self.team_peers.items():
            dx, dy = peer['x'] - pose[0], peer['y'] - pose[1]
            forward = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
            side = abs(-dx * math.sin(pose[2]) + dy * math.cos(pose[2]))
            if 0.0 < forward < 0.7 and side < SAME_LINE_LATERAL_M:
                if closest is None or forward < closest[2]:
                    closest = (name, peer, forward)
        return closest

    @staticmethod
    def _in_front(pose, x, y, ahead, side):
        dx, dy = x - pose[0], y - pose[1]
        forward = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
        lateral = abs(-dx * math.sin(pose[2]) + dy * math.cos(pose[2]))
        return 0.0 < forward < ahead and lateral < side

    def _start_gate_closed(self):
        """Hold a robot in the start box until the team gives it a quest."""
        # Only the lead robot leaves by itself. The others wait until the
        # coordinator assigns them an unexplored branch (the nearest idle
        # robot gets it) or the goal is known, so the team does not crowd
        # the first corridors one behind the other.
        if not self.team_enabled or self.start_gate_open:
            return False
        pose = self._world_pose()
        if pose is None:
            return True
        if self.start_role is None:
            # Behind a robot leaving the start is only the start box, no line:
            # it never turns round there, a teammate met head-on turns
            # instead. Cleared at the first junction, as after a dead end.
            # Map2 run_p27: mbot4, just out of the box, turned for mbot2,
            # faced the box, lost the line for good and blocked mbot5 in.
            self.dead_end_behind = True
            if self.start_leader is None:
                # Real robots: judged from the team map (teammates seen ahead).
                ahead = [name for name, p in self.team_peers.items()
                         if self._in_front(pose, p['x'], p['y'],
                                           START_LEADER_AHEAD_M, START_LEADER_SIDE_M)]
                out = [name for name, p in self.team_peers.items()
                       if p.get('state') != SEARCH]
                leader = not ahead and not out
            else:
                # Sim launch decides: the first robot in the spawn row leads,
                # however fresh the team map is (a peer can drop out of it).
                leader = self.start_leader
            if leader:
                self.start_role = 'leader'
                self.start_gate_open = True
                self.get_logger().info('เป็นตัวนำ: ออกสำรวจก่อน')
                return False
            self.start_role = 'quest'
            self.get_logger().info('รอภารกิจจากตัวกลางก่อนออกจากจุดเริ่ม')
        if self.team_assignment is not None:
            self.start_gate_open = True
            self.get_logger().info(
                f"ได้ภารกิจ: J{self.team_assignment.get('junction_id')} "
                f"กิ่ง {self.team_assignment.get('direction')} ออกจากจุดเริ่ม")
            return False
        if self.team_goal is not None or self.goal_plan:
            self.start_gate_open = True
            self.get_logger().info('ทีมเจอเป้าหมายครบแล้ว: ออกจากจุดเริ่มไปเป้าหมาย')
            return False
        return True

    def _clearance_peer(self):
        """Name a teammate just in front that we must not drive into."""
        pose = self._world_pose()
        if pose is None:
            return None
        for name, peer in self.team_peers.items():
            if peer.get('state') in (GOAL_PARKING, GOAL_REACHED):
                continue  # the parking queue handles itself
            if not self._in_front(pose, peer['x'], peer['y'], CLEAR_AHEAD_M, CLEAR_SIDE_M):
                continue
            peer_pose = (peer['x'], peer['y'], peer.get('heading', 0.0))
            mutual = self._in_front(peer_pose, pose[0], pose[1],
                                    CLEAR_AHEAD_M, CLEAR_SIDE_M)
            # When both see each other only the later robot waits; a robot
            # turning on the spot cannot give way, so always wait for it.
            # CENTERING still drives, and we may be centring too: no exception.
            # Close enough to touch, the robot with right of way waits too;
            # the other one sees the mutual wait and turns back.
            close = self._in_front(pose, peer['x'], peer['y'],
                                   CONTACT_AHEAD_M, CONTACT_SIDE_M)
            if (mutual and not close
                    and peer.get('state') not in (JUNCTION_SCAN, JUNCTION_PAUSE, TURNING)
                    and not self._peer_has_priority(name, peer)):
                continue
            return name
        return None

    def _peer_has_priority(self, name, peer):
        """The robot that entered the current route earlier has right of way."""
        root = self._yield_root(name)
        if root == self.robot_id:
            return False  # never yield to a robot already making room for us
        name = root
        peer = self.team_peers.get(root, peer)
        peer_order = peer.get('route_order')
        if self.team_route_order is not None and peer_order is not None:
            return (self.team_route_order, self.robot_id) > (int(peer_order), name)
        # Both robots must make the same choice before the first team update.
        return self.robot_id > name

    def _yield_root(self, name):
        seen = set()
        while name != self.robot_id and name not in seen:
            seen.add(name)
            target = self.team_peers.get(name, {}).get('yield_to')
            if not target:
                return name
            name = target
        return name

    def _yield_has_clearance(self):
        """Only retreat as the passing robot/queue approaches, not forever."""
        pose = self._world_pose()
        for name, peer in self.team_peers.items():
            if name != self.yield_peer_name and peer.get('yield_to') != self.yield_peer_name:
                continue
            dx, dy = peer['x'] - pose[0], peer['y'] - pose[1]
            along = dx * math.cos(self.yield_heading) + dy * math.sin(self.yield_heading)
            side = abs(-dx * math.sin(self.yield_heading) + dy * math.cos(self.yield_heading))
            if 0 <= along < 0.9 and side < 0.4:
                return False
        return True

    def _head_on_peer(self):
        pose = self._world_pose()
        if pose is None:
            return None
        closest = None
        for name, peer in self.team_peers.items():
            dx, dy = peer['x'] - pose[0], peer['y'] - pose[1]
            forward = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
            side = abs(-dx * math.sin(pose[2]) + dy * math.cos(pose[2]))
            opposite = abs(angle_difference(peer['heading'], pose[2]))
            if peer.get('state') in PIVOTING_STATES + (GOAL_REACHED, GOAL_PARKING):
                continue  # stopped where it is: walk up and wait behind it
            # Sideways offset from whichever robot faces the line better: one
            # still squaring up after a turn is a few degrees off, which at a
            # metre swings a teammate on our own line outside the limit.
            side = min(side, abs(dx * math.sin(peer['heading'])
                                 - dy * math.cos(peer['heading'])))
            if (0.0 < forward < HEAD_ON_DETECT_M and side < SAME_LINE_LATERAL_M
                    and opposite > HEAD_ON_HEADING_RAD):
                if closest is None or forward < closest[2]:
                    closest = (name, peer, forward)
        return closest

    def _backing_out_peer_ahead(self):
        """Name a teammate just ahead, its back to us, that waits on us to turn."""
        pose = self._world_pose()
        if pose is None:
            return None
        for name, peer in self.team_peers.items():
            if (peer.get('backing_out')
                    and abs(angle_difference(peer.get('heading', 0.0), pose[2])) < math.pi / 2
                    and self._in_front(pose, peer['x'], peer['y'],
                                       YIELD_REAR_CLEARANCE_M + 0.10, SAME_LINE_LATERAL_M)):
                return name
        return None

    def _known_goals(self):
        """Distinct goal areas known to this robot and its team, as (x, y)."""
        distinct = []
        points = [(g['x'], g['y']) for g in self.team_goals] + list(self.reported_goals)
        for x, y in points:
            if all(math.hypot(x - kx, y - ky) > GOAL_SAME_M for kx, ky in distinct):
                distinct.append((x, y))
        return distinct

    def _at_known_goal(self):
        """Tell whether this robot stands at a goal area the team knows."""
        world = self._world_pose()
        return world is not None and any(
            math.hypot(world[0] - x, world[1] - y) <= GOAL_AT_KNOWN_M
            for x, y in self._known_goals())

    def _leave_goal_for_the_rest(self):
        """At a goal area: report it; True when goals are still missing and it turns out."""
        # A world can have several goals (goal_count). Until all are known
        # nobody parks: the finder turns round and helps find the rest, like
        # the others. Then each robot is routed to its nearest goal and parks.
        world = self._world_pose()
        here = (world[0], world[1])
        new = all(math.hypot(here[0] - x, here[1] - y) > GOAL_SAME_M
                  for x, y in self.reported_goals)
        if new:
            self.reported_goals.append(here)
        known = len(self._known_goals())
        leaving = known < self.goal_count
        if new or leaving:
            if self.team_enabled:
                # Leaving again: the team learns which way this robot comes out.
                self._team_report({'type': 'GOAL', 'x': world[0], 'y': world[1],
                                   'approach_heading': world[2]})
            self._trail_event('GOAL')
        if not leaving:
            return False  # every goal is known: park here
        self.get_logger().info(
            f'เจอเป้าหมายแล้ว {known}/{self.goal_count}: '
            'กลับตัวออกไปช่วยหาเป้าหมายที่เหลือ')
        if self.team_enabled and self.active_team_branch is not None:
            # The arm is known now (it leads here); no teammate to avoid.
            self._team_report({'type': 'RELEASE_BRANCH', **self.active_team_branch})
            self.active_team_branch = None
        self.leaving_goal = here
        self.dead_end_behind = True  # only the goal area behind: never turn into it
        self._start_turn(math.pi, RETURNING, 'UTURN')
        return True

    def _peer_moved_on(self, wait, peer, now):
        """Restart a wait on a teammate that moved since it began; True if it did."""
        # A teammate driving slowly round a corner stays inside the box in
        # front for many seconds. Turning back for it then sent the robot all
        # the way back to the start box (Map2 run_p16: mbot3 behind mbot2).
        x, y = peer.get('x'), peer.get('y')
        if x is None or y is None:
            return False
        last = wait.get('at')
        if last is not None and math.hypot(x - last[0], y - last[1]) < PEER_MOVING_M:
            return False
        moved = last is not None
        wait['at'] = (x, y)
        if moved:
            wait['since'] = now
        return moved

    def _peer_behind_close(self):
        pose = self._world_pose()
        if pose is None:
            return False
        for peer in self.team_peers.values():
            dx, dy = peer['x'] - pose[0], peer['y'] - pose[1]
            forward = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
            side = abs(-dx * math.sin(pose[2]) + dy * math.cos(pose[2]))
            if -YIELD_REAR_CLEARANCE_M < forward < 0.0 and side < SAME_LINE_LATERAL_M:
                return True
        return False

    def _yield_clear(self):
        pose = self._world_pose()
        if pose is None:
            return False
        peer = self.team_peers.get(self.yield_peer_name)
        if peer is None:
            return False
        chain = {self.robot_id: self.team_route_order or 0}
        cursor = self.yield_peer_name
        while cursor in self.team_peers and cursor not in chain:
            item = self.team_peers[cursor]
            chain[cursor] = item.get('route_order') or 0
            cursor = item.get('yield_to')
        if cursor == self.robot_id:
            # Exactly one winner also for a three-node circular wait.
            return min(chain, key=lambda name: (chain[name], name)) == self.robot_id
        dx, dy = peer['x'] - pose[0], peer['y'] - pose[1]
        lateral = abs(-dx * math.sin(self.yield_heading) +
                      dy * math.cos(self.yield_heading))
        along = dx * math.cos(self.yield_heading) + dy * math.sin(self.yield_heading)
        if along < -YIELD_CLEARANCE_M:
            return True
        if self.yield_peer_was_yielding:
            ahead = (dx * math.cos(self.yield_heading) +
                     dy * math.sin(self.yield_heading))
            active_yield = (YIELDING, YIELD_TURN, YIELD_ESCAPE, YIELD_WAIT)
            return (peer.get('state') not in active_yield
                    and (ahead >= YIELD_CLEARANCE_M or
                         lateral >= YIELD_BRANCH_CLEARANCE_M))
        # Keep backing up through yellow / saved junctions. Only resume once
        # the earlier robot has actually left this corridor on a side branch.
        return (lateral >= YIELD_BRANCH_CLEARANCE_M and
                math.hypot(dx, dy) >= YIELD_CLEARANCE_M and
                peer.get('state') not in (YIELDING, YIELD_TURN,
                                          YIELD_ESCAPE, YIELD_WAIT))

    def _begin_yield(self, peer_name):
        peer_name = self._yield_root(peer_name)
        if peer_name == self.robot_id:
            return
        world = self._world_pose()
        if world is None:
            return
        if (self.state == CENTERING and not self.junction_needs_request
                and not self.scan_pending and not self.await_ahead_choice
                and self.active_team_branch is not None):
            self._team_report({
                'type': 'CANCEL_BRANCH',
                'request_id': self.active_team_branch['request_id'],
            })
            self.team_route_order = self.active_team_branch[
                'previous_route_order']
            self.team_route_order_local = self.team_route_order is not None
            self.active_team_branch = None
        if self.pending_team_request is not None:
            self._team_report({
                'type': 'CANCEL_BRANCH',
                'request_id': self.pending_team_request['request_id'],
            })
            self.pending_team_request = None
            self.team_choice = None
        # Not yet asked: the junction is seen again after the yield.
        self.junction_needs_request = False
        self.ahead_request = None
        self.await_ahead_choice = False
        rescan = self.scan_pending
        self.scan_pending = False
        self.center_on_axle = False
        self.yield_start_pose = world[:2]
        self.yield_heading = world[2]
        self.yield_peer_name = peer_name
        if self.state != YIELD_RESUME:
            self.yield_resume_state = RETURNING if self.returning else FOLLOW
            self.yield_resume_target = world[:2]
            if rescan and self.scan_hit_world is not None:
                # Come back with the sensors short of the arm so it is hit again.
                hx, hy = self.scan_hit_world
                self.yield_resume_target = (
                    hx - RGB_FRONT_OFFSET_M * math.cos(world[2]),
                    hy - RGB_FRONT_OFFSET_M * math.sin(world[2]))
        self.yield_peer_was_yielding = self.team_peers.get(
            peer_name, {}).get('state') in (
                YIELDING, YIELD_TURN, YIELD_ESCAPE, YIELD_WAIT)
        self.yield_junction_world = self.active_junction_world
        if self.yield_junction_world is None and self.junctions:
            self.yield_junction_world = self.junctions[-1]['world_position']
        if self.yield_junction_world is None:
            peer_junction = self.team_peers.get(peer_name, {}).get('yield_junction')
            if peer_junction is not None:
                self.yield_junction_world = (peer_junction['x'], peer_junction['y'])
        self.yield_escape_heading = None
        self.yield_rear_blocked = False
        self.yield_at_line_end = False
        # Judge the line end by this yield's own reversing only; the RGB row
        # may be briefly off the line right after a turn.
        self.last_path_color_distance = self.distance_total
        self._change_state(YIELDING)
        self.get_logger().debug(
            f'ถอยตามเส้นให้ {peer_name} จนกว่าเขาจะเลี้ยวพ้นทางร่วม')
