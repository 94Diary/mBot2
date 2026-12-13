"""State machine loop for line following and team behavior."""

import math
import time

from geometry_msgs.msg import Twist

from .config import (
    FORWARD_SPEED,
    FOLLOW_RAMP_START_SPEED,
    FOLLOW_RAMP_SECONDS,
    APPROACH_SPEED,
    RETURN_SPEED,
    JUNCTION_RETURN_SPEED,
    SEARCH_SPEED,
    SEARCH_MAX_M,
    REVERSE_SPEED,
    OBSTACLE_STOP_DISTANCE_M,
    WALL_DEAD_END_M,
    YIELD_CLEARANCE_M,
    HEAD_ON_HEADING_RAD,
    YIELD_HEADING_GAIN,
    GOAL_PARK_GAP_M,
    GOAL_PARK_ENTRY_M,
    GOAL_LEAVE_CLEAR_M,
    MAX_TURN,
    ROTATE_SPEED,
    TURN_TOLERANCE_RAD,
    ALIGN_SPEED,
    ALIGN_TURN_GAIN,
    ALIGN_MAX_TURN,
    ALIGN_LOST_GRACE_SECONDS,
    ALIGN_EXIT_HEADING_RAD,
    REACQUIRE_HEADING_RAD,
    BRANCH_CAPTURE_SPEED,
    BRANCH_CAPTURE_IGNORE_M,
    BRANCH_CAPTURE_MAX_M,
    PATH_COLOR_GRACE_M,
    YIELD_PATH_GAP_M,
    YIELD_LINE_END_M,
    ANCHOR_TURN_SPEED,
    INNER_CONFIRM_TICKS,
    SIGNAL_STALE_SECONDS,
    SEARCH_LOG_SECONDS,
    RGB_FRONT_OFFSET_M,
    JUNCTION_SLOW_RADIUS_M,
    JUNCTION_ESCAPE_DISTANCE_M,
    JUNCTION_APPROACH_MAX_M,
    JUNCTION_APPROACH_ABORT_M,
    RETURN_MARKER_RADIUS_M,
    TRAIL_UPDATE_SECONDS,
    CENTER_TOLERANCE_M,
    CENTER_STALL_SECONDS,
    STUCK_SECONDS,
    STUCK_MOVE_M,
    STUCK_TURN_RAD,
    WALL_BACKOFF_SECONDS,
    LOST_PEER_WAIT_SECONDS,
    LOST_CYCLE_LIMIT,
    ROUTE_ARC,
    HOLD_TIMEOUT_SECONDS,
    HIDE_DEPTH_M,
    SEARCH,
    FOLLOW,
    APPROACH_JUNCTION,
    JUNCTION_PAUSE,
    JUNCTION_SCAN,
    CENTERING,
    BRANCH_CAPTURE,
    TURNING,
    REACQUIRE,
    ALIGN_LINE,
    RETURNING,
    LINE_LOST,
    REVERSING,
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


class ControlLoopMixin:
    def _backing_off_a_wall(self, now):
        """Back off a little when a centring, scan or turn makes no headway."""
        # These states always drive the wheels. A robot that overran a line
        # end into a wall cannot pivot there: Map2 run_p29 mbot1 sat in
        # JUNCTION_SCAN against a wall for 660 s. Reversing a few centimetres
        # frees it; the state then carries on.
        if now < self.wall_backoff_until:
            return True
        pose = self._world_pose()
        if self.state not in (CENTERING, JUNCTION_SCAN, TURNING) or pose is None:
            self.stuck_since = None
            return False
        if (self.stuck_since is None
                or math.hypot(pose[0] - self.stuck_since[0][0],
                              pose[1] - self.stuck_since[0][1]) > STUCK_MOVE_M
                or abs(angle_difference(pose[2], self.stuck_since[0][2])) > STUCK_TURN_RAD):
            self.stuck_since = (pose, now)
            return False
        if now - self.stuck_since[1] < STUCK_SECONDS:
            return False
        self.get_logger().warn('ขยับไม่ได้ (น่าจะชนกำแพง): ถอยออกเล็กน้อยแล้วทำต่อ')
        self.stuck_since = None
        self.wall_backoff_until = now + WALL_BACKOFF_SECONDS
        return True

    def _send_team_pose(self, now):
        """Report this robot's POSE to the team at most every 0.5 s (wall)."""
        if now - self.last_team_pose_at < 0.5:
            return
        world = self._world_pose()
        self._team_report({'type': 'POSE', 'x': world[0], 'y': world[1],
                           'heading': world[2], 'state': self.state,
                           'route_order': self.team_route_order,
                           'returning': self.returning,
                           'blocked_behind': self._peer_behind_close(),
                           'dead_end_behind': self.dead_end_behind,
                           'backing_out': now < self.back_out_until,
                           'route_waiting': (self.state == JUNCTION_PAUSE
                                             and self.no_route_logged),
                           'waiting_for': (self.clearance_peer['peer']
                                           if self.clearance_peer is not None
                                           and self.state in (
                                               SEARCH, FOLLOW, APPROACH_JUNCTION,
                                               CENTERING, RETURNING, BRANCH_CAPTURE,
                                               YIELD_RESUME)
                                           else None),
                           'dodging_for': (self.escape['peer']
                                           if self.escape is not None
                                           and self.escape.get('local')
                                           else None),
                           'yield_to': (self.yield_peer_name
                                        if self.state == YIELDING else None),
                           'yield_junction': (
                               {'x': self.yield_junction_world[0],
                                'y': self.yield_junction_world[1]}
                               if self.yield_junction_world is not None
                               else None),
                           'yield_escape_heading': self.yield_escape_heading})
        self.last_team_pose_at = now

    def _pose_heartbeat(self):
        """Keep POSE flowing on the wall clock while the sim clock stalls."""
        if self.team_enabled and self.pose is not None and not self.resting:
            self._send_team_pose(time.monotonic())

    def run_control_tick(self, reverse_seconds, junction_pause_seconds):
        now = time.monotonic()
        cmd = Twist()

        if self.team_enabled and self.pose is not None:
            self._send_team_pose(now)
            if (self.pending_team_request is not None and self.team_choice is None
                    and now - self.last_team_request_at >= 1.0):
                self._team_report(self.pending_team_request)
                self.last_team_request_at = now

        if self.state == GOAL_REACHED:
            self.cmd_pub.publish(cmd)
            return

        if (not self.sensors.fresh(SIGNAL_STALE_SECONDS)
                or not self.ultrasonic.fresh(SIGNAL_STALE_SECONDS)
                or self.pose is None
                or now - self.last_odom_at > SIGNAL_STALE_SECONDS):
            if not self.waiting_logged:
                self.get_logger().warning(
                    'รอข้อมูล: '
                    f'RGB={self.sensors.fresh(SIGNAL_STALE_SECONDS)}, '
                    f'Ultrasonic={self.ultrasonic.fresh(SIGNAL_STALE_SECONDS)}, '
                    f'ตำแหน่ง={self.pose is not None and now - self.last_odom_at <= SIGNAL_STALE_SECONDS} '  # noqa: E501
                    '(True=ได้รับแล้ว, False=ยังไม่มีหรือเก่า)')
                self.waiting_logged = True
            self.cmd_pub.publish(cmd)
            return
        if self.waiting_logged:
            self.get_logger().info('ข้อมูลเซนเซอร์และตำแหน่งครบแล้ว: เริ่มทำงานต่อ')
            self.waiting_logged = False
        if self.team_enabled and now - self.last_team_state_at > 3.0:
            if not self.team_waiting_logged:
                self.get_logger().warning('ตัวกลางทีมไม่ตอบ: หยุดรอการสื่อสาร')
                self.team_waiting_logged = True
            self.cmd_pub.publish(cmd)
            return
        if self.team_waiting_logged:
            self.get_logger().debug('การสื่อสารกับทีมกลับมาแล้ว')
            self.team_waiting_logged = False

        if self.sensors.any_black() or self.sensors.any_yellow():
            self.last_path_color_distance = self.distance_total
            self.yield_line_missing_logged = False
        if self.sensors.black[1] and self.sensors.black[2]:
            self.last_centered_pose = self.pose

        if (self.team_enabled and self.state in
                (SEARCH, FOLLOW, APPROACH_JUNCTION,
                 CENTERING, BRANCH_CAPTURE, RETURNING,
                 REACQUIRE, ALIGN_LINE, YIELD_RESUME, ROUTE_ARC)):
            self._update_dead_end_behind()
            # The teammate just in front must turn round for someone, but we
            # are on its tail: turn first, or it waits for us for ever.
            backing = self._backing_out_peer_ahead()
            if backing is not None and not self.dead_end_behind:
                self._begin_turn_back(None)
                if self.state == TURNING:
                    self.get_logger().info(
                        f'กลับตัวเปิดทางให้ {backing}: เพื่อนข้างหน้าต้องกลับตัวแต่เราขวางอยู่')
                self.cmd_pub.publish(cmd)
                return
            # Not while waiting at a junction: after a scan the robot faces
            # wherever the sweep stopped, not the way it will drive.
            head_on = self._head_on_peer()
            if head_on is None:
                self.head_on_wait = None
            elif self.head_on_hiding:
                if self._on_head_on(head_on[0], head_on[1]):
                    self.cmd_pub.publish(cmd)
                    return
            elif self._should_turn_back(head_on[0], head_on[1]):
                self._begin_turn_back(head_on[0], dodge=True)
                self.cmd_pub.publish(cmd)
                return

        if self.state == SEARCH and self._start_gate_closed():
            self.cmd_pub.publish(cmd)
            return

        if (self.team_enabled and self.state in
                (SEARCH, FOLLOW, APPROACH_JUNCTION, CENTERING, RETURNING, BRANCH_CAPTURE,
                 YIELD_RESUME, ROUTE_ARC)):
            blocker = self._clearance_peer()
            if blocker is not None:
                peer = self.team_peers[blocker]
                waiting_for_route = (peer.get('state') == JUNCTION_PAUSE
                                     and peer.get('route_waiting', False))
                if self.clearance_peer is None or self.clearance_peer['peer'] != blocker:
                    self.get_logger().info(f'รอ {blocker} ที่อยู่ข้างหน้าออกไปก่อน')
                    self.clearance_peer = {'peer': blocker, 'since': now}
                    self._peer_moved_on(self.clearance_peer, peer, now)
                elif (peer.get('waiting_for') == self.robot_id
                      and self.state != SEARCH and not self.head_on_hiding
                      and self._peer_has_priority(blocker, peer)
                      and not self._peer_behind_close()):
                    # Nose to nose, each waiting for the other: neither moves
                    # on by itself, so the robot without right of way leaves.
                    self.get_logger().info(
                        f'ต่างคนต่างรอกับ {blocker}: เราไม่มีสิทธิ์ก่อน จึงกลับตัวให้')
                    self.clearance_peer = None
                    self._begin_turn_back(blocker, dodge=True)
                elif peer.get('state') in PIVOTING_STATES and not waiting_for_route:
                    self.clearance_peer['since'] = now  # busy at a junction, not stuck
                elif self._peer_moved_on(self.clearance_peer, peer, now):
                    pass  # still driving away (e.g. round a corner): keep waiting
                elif (self.state != SEARCH and not self.head_on_hiding
                      # Returning, it waits for a teammate to clear its way
                      # back; a lost one gets LOST_PEER_WAIT_SECONDS to back
                      # off and sweep (its own retries) before this robot
                      # leaves (MapSwarm1 run_p31: mbot2 waited behind lost
                      # mbot1 for 550 sim s).
                      and (not self.returning or (
                          peer.get('state') == LINE_LOST
                          and now - self.clearance_peer['since'] > LOST_PEER_WAIT_SECONDS))
                      and now - self.clearance_peer['since'] > self._turn_back_patience(peer)
                      and not self._peer_behind_close()):
                    # It is not moving on: leave this corridor to it.
                    self.clearance_peer = None
                    self._begin_turn_back(blocker)
                self.cmd_pub.publish(cmd)
                return
            self.clearance_peer = None

        if self.team_enabled:
            self._apply_goal_plan(now)
            self._apply_quest_turn_back()

        if self._backing_off_a_wall(now):
            cmd.linear.x = -REVERSE_SPEED
            self.cmd_pub.publish(cmd)
            return

        if self.state == YIELD_TURN:
            error = angle_difference(self.turn_target, self.pose[2])
            if abs(error) <= TURN_TOLERANCE_RAD:
                self._change_state(YIELD_ESCAPE)
            else:
                cmd.angular.z = ROTATE_SPEED if error > 0 else -ROTATE_SPEED
            self.cmd_pub.publish(cmd)
            return

        if self.state == YIELD_WAIT:
            local = self.escape is not None and self.escape.get('local')
            if local and not self.escape_cleared and self._dodge_wait_step(now):
                self.cmd_pub.publish(cmd)
                return
            if self.escape_cleared:
                if self._hide_depth() > CENTER_TOLERANCE_M:
                    # Straight back out of the branch to the junction centre.
                    cmd.linear.x = -SEARCH_SPEED
                    cmd.angular.z = max(-MAX_TURN, min(MAX_TURN, 2.0 * angle_difference(
                        self.escape['hide_heading'], self._world_pose()[2])))
                elif local:
                    self._resume_after_dodge()
                    cmd = Twist()
                else:
                    self._resume_after_hiding()
                    cmd = Twist()
            self.cmd_pub.publish(cmd)
            return

        if self.state == HOLDING:
            if now - self.state_start_time >= HOLD_TIMEOUT_SECONDS:
                self.get_logger().warning('รอนานเกินไปแล้วไม่ได้รับ GO: ไปต่อเอง')
                self.team_encounter = None
                self._change_state(self.hold_resume_state)
            self.cmd_pub.publish(cmd)
            return

        if self.state == YIELDING:
            if self._yield_clear():
                self.wait_for_yellow_clear = False
                # Count line-free travel from here: reversing off the line
                # end must not use up the grace for driving back onto it.
                self.last_path_color_distance = self.distance_total
                self._change_state(YIELD_RESUME)
                self.yield_junction_world = None
                self.yield_peer_name = None
                self.yield_peer_was_yielding = False
                self.yield_rear_blocked = False
                self.get_logger().debug(
                    'หุ่นที่มาก่อนเลี้ยวพ้นแล้ว ย้อนตามเส้นกลับไปตำแหน่งเดิม '
                    'โดยไม่เลือกแยกระหว่างทาง')
            elif self._yield_has_clearance():
                pass  # enough room: let the leader move; keep the yield grant
            elif self._peer_behind_close():
                if not self.yield_rear_blocked:
                    self.get_logger().warning('มีหุ่นด้านหลัง หยุดก่อนถอยหลีกทาง')
                    self.yield_rear_blocked = True
            elif (self.yield_at_line_end or
                  self.distance_total - self.last_path_color_distance >
                  # Black maze: no paint gaps on the line, so stop almost at once.
                  (YIELD_LINE_END_M if self.black_mode else YIELD_PATH_GAP_M)):
                # Backed off the end of the line (e.g. last in the start
                # queue): creep forward until the RGB sees it again, then
                # hold there for the rest of this yield; spinning would lose
                # the line for good.
                if not self.yield_at_line_end:
                    self.get_logger().warning(
                        'ถอยจนสุดเส้นแล้ว: หยุดรอตรงนี้โดยยังให้ทางอยู่')
                    self.yield_at_line_end = True
                if not (self.sensors.any_black() or self.sensors.any_yellow()):
                    cmd.linear.x = ALIGN_SPEED
            else:
                self.yield_rear_blocked = False
                heading_error = angle_difference(
                    self.yield_heading, self._world_pose()[2])
                if abs(heading_error) > 0.25:
                    cmd.angular.z = (ANCHOR_TURN_SPEED if heading_error > 0
                                     else -ANCHOR_TURN_SPEED)
                else:
                    self._yield_reverse_command(cmd)
            self.cmd_pub.publish(cmd)
            return

        if self.state == YIELD_RESUME:
            world = self._world_pose()
            dx = world[0] - self.yield_resume_target[0]
            dy = world[1] - self.yield_resume_target[1]
            remaining = dx * math.cos(self.yield_heading) + dy * math.sin(
                self.yield_heading)
            if remaining >= -0.06:
                self._change_state(self.yield_resume_state)
                self.yield_start_pose = None
                self.yield_resume_target = None
                self.yield_heading = None
                self.get_logger().debug('กลับถึงแนวทางเดิมแล้ว ทำงานต่อ')
            elif not self.ultrasonic.obstacle_ahead(OBSTACLE_STOP_DISTANCE_M):
                if self.sensors.any_black():
                    self._follow_line(cmd, RETURN_SPEED)
                elif (not self.sensors.any_yellow() and
                      self.distance_total - self.last_path_color_distance >
                      PATH_COLOR_GRACE_M):
                    self._begin_line_recovery(YIELD_RESUME)
                    self.get_logger().warning(
                        'เดินกลับแล้วไม่เห็นเส้น: กลับหาจุดเส้นล่าสุดก่อน')
                else:
                    # Cross a short yellow marker / camera gap, but never
                    # travel indefinitely without a visible path colour.
                    cmd.linear.x = JUNCTION_RETURN_SPEED
                    cmd.angular.z = max(-MAX_TURN, min(
                        MAX_TURN, YIELD_HEADING_GAIN * angle_difference(
                            self.yield_heading, world[2])))
            self.cmd_pub.publish(cmd)
            return

        # Back away just enough to turn; no rear sensor, so never reverse far.
        if self.state == REVERSING:
            if now - self.state_start_time < reverse_seconds:
                cmd.linear.x = -REVERSE_SPEED
            else:
                self._start_turn(math.pi, RETURNING, 'UTURN')
            self.cmd_pub.publish(cmd)
            return

        if self.state == ROUTE_ARC:
            self._route_arc_step(cmd)
            self.cmd_pub.publish(cmd)
            return

        if self.state == TURNING:
            error = (angle_difference(self.turn_target, self.pose[2])
                     if self.pose is not None else math.inf)
            if abs(error) <= TURN_TOLERANCE_RAD:
                if self.turn_at_junction:
                    # Count the junction escape from here, not from the hit:
                    # a pivot swings base_link round the axle (a sweep adds
                    # ~10 cm to distance_total), so the robot left already
                    # re-armed and still squaring up. MapLoop1, 3 robots: the
                    # outer sensor then touched its own line and 14-39 sweeps
                    # per run found only the straight line, 13-19 cm past
                    # the node.
                    self.trigger_resume_distance = (
                        self.distance_total + JUNCTION_ESCAPE_DISTANCE_M)
                    self.junction_turn_xy = self._axle_point(self.pose)
                if self.turn_kind == 'UTURN':
                    self.returning = True
                    self._new_segment()
                    if self.uturn_to_node is not None:
                        target, self.uturn_to_node = self.uturn_to_node, None
                        self.line_search_after = self.turn_after
                        self._center_back_on(target)
                        self.cmd_pub.publish(Twist())
                        return
                elif self.turn_kind in ('CORNER', 'ROUTE'):
                    pass  # same corridor or a planned route: keep the trail
                else:
                    self.returning = False
                    self.wait_for_yellow_clear = True
                    self._new_segment()
                self.line_search_after = self.turn_after
                if self.turn_kind == 'BRANCH':
                    self.branch_capture_heading = self.turn_target
                    self.branch_capture_start_distance = self.distance_total
                    self.branch_recovery_anchor = (
                        self.pose[0], self.pose[1], self.turn_target)
                    self._change_state(BRANCH_CAPTURE)
                else:
                    # If no sensor finds black, search from here on the new
                    # heading. The last centred pose is from before the turn:
                    # searching from it aimed the robot back the way it came
                    # (at the teammate it made way for, or along the old leg
                    # of a corner) and ignored the line it now faced.
                    self.reacquire_anchor = (self.pose[0], self.pose[1], self.turn_target)
                    self._change_state(REACQUIRE)
            else:
                # Continue aiming for the odom angle; stale odom is handled above.
                cmd.angular.z = ROTATE_SPEED if error > 0 else -ROTATE_SPEED
            self.cmd_pub.publish(cmd)
            return

        if (self.scan_from_line_end and self.leaving_goal is None
                and (self.state == JUNCTION_SCAN
                     or (self.state == CENTERING and self.scan_pending))
                and self.sensors.any_green()):
            # The line vanished at the edge of a goal area: the RGB reading
            # drops out a few cm before the red (Map2 run_p17: mbot1 swept
            # there, found no black, turned round and never reached the goal).
            # Red under the sweep is the goal, not a dead end.
            self.scan_pending = False
            self.scan_phases = []
            self.scan_from_line_end = False
            self._change_state(FOLLOW)  # the goal check below takes it

        if self.state == CENTERING:
            if self.center_start is None:
                self.center_start = self.pose[:2]
            world = self._world_pose()
            if self.center_on_axle:
                ax, ay = self._axle_point(self.pose)
                heading = self.center_heading
                remaining = ((self.center_target[0] - ax) * math.cos(heading) +
                             (self.center_target[1] - ay) * math.sin(heading))
                stalled = now - self.state_start_time > CENTER_STALL_SECONDS
                if stalled and abs(remaining) > CENTER_TOLERANCE_M:
                    # Cannot get there (Map2 run_p28: mbot3 pushed toward the
                    # point at the field's corner for 250 s, never moving):
                    # carry on from where it stands.
                    self.get_logger().warn(
                        f'ไปจุดกึ่งกลางไม่ถึง (ขาด {remaining:.2f} ม.): ทำต่อจากตรงนี้')
                if abs(remaining) <= CENTER_TOLERANCE_M or stalled:
                    if self.scan_pending:
                        self._start_junction_scan()
                    elif self.await_ahead_choice:
                        # Asked ahead but no answer yet: wait for that answer.
                        self.center_on_axle = False
                        self.await_ahead_choice = False
                        self.returning = False
                        self._change_state(JUNCTION_PAUSE)
                    else:
                        self.center_on_axle = False
                        self._leave_junction_center()
                else:
                    # Passed the hit point: back up the few centimetres.
                    cmd.linear.x = SEARCH_SPEED if remaining > 0 else -SEARCH_SPEED
                    cmd.angular.z = max(-MAX_TURN, min(
                        MAX_TURN, 2.0 * angle_difference(heading, self.pose[2])))
                self.cmd_pub.publish(cmd)
                return
            if (self.team_enabled and self.use_ground_truth
                    and self.active_junction_world is not None):
                dx = self.active_junction_world[0] - world[0]
                dy = self.active_junction_world[1] - world[1]
                remaining = dx * math.cos(world[2]) + dy * math.sin(world[2])
                centered = remaining <= 0.02
            else:
                centered = (math.hypot(self.pose[0] - self.center_start[0],
                                       self.pose[1] - self.center_start[1])
                            >= RGB_FRONT_OFFSET_M)
            if centered:
                if self.junction_needs_request:
                    self._ask_at_junction_centre()
                else:
                    self._leave_junction_center()
            else:
                cmd.linear.x = SEARCH_SPEED
                cmd.angular.z = max(-MAX_TURN, min(
                    MAX_TURN,
                    2.0 * angle_difference(self.center_heading, self.pose[2])))
            self.cmd_pub.publish(cmd)
            return

        if self.state == JUNCTION_SCAN:
            self._scan_junction(cmd)
            self.cmd_pub.publish(cmd)
            return

        if self.leaving_goal is not None:
            world = self._world_pose()
            if math.hypot(world[0] - self.leaving_goal[0],
                          world[1] - self.leaving_goal[1]) > GOAL_LEAVE_CLEAR_M:
                self.leaving_goal = None  # out of that goal area: watch for the next
        if (self.state not in (GOAL_PARKING, GOAL_REACHED, TURNING)
                and self.leaving_goal is None and self.sensors.any_green()):
            if self._leave_goal_for_the_rest():
                self.cmd_pub.publish(Twist())
                return
            self.get_logger().info('เห็นพื้นที่เป้าหมาย: เดินตามเส้นเข้าไปจอด')
            self.park_start_distance = self.distance_total
            self.park_heading = self.pose[2]
            self._change_state(GOAL_PARKING)

        if self.state == GOAL_PARKING:
            # Drive in along the line; stop at its end or close behind a
            # teammate already parked. Nothing else matters in here.
            driven = self.distance_total - self.park_start_distance
            if self.ultrasonic.obstacle_ahead(GOAL_PARK_GAP_M):
                if self.sensors.any_green():
                    self.get_logger().info('จอดในพื้นที่เป้าหมายแล้ว')
                    self._change_state(GOAL_REACHED)
            elif self.sensors.any_black():
                cmd.linear.x = APPROACH_SPEED
                cmd.angular.z = self._line_follow_turn()
            elif driven < GOAL_PARK_ENTRY_M and self.sensors.any_green():
                # Came in beside the line (e.g. mid-turn): creep straight in.
                cmd.linear.x = APPROACH_SPEED
                cmd.angular.z = max(-MAX_TURN, min(MAX_TURN, angle_difference(
                    self.park_heading, self.pose[2])))
            elif self.sensors.any_green():
                self.get_logger().info('จอดในพื้นที่เป้าหมายแล้ว')
                self._change_state(GOAL_REACHED)
            elif self._at_known_goal():
                # Off line and red at the area's edge (a teammate parked on
                # the plate): it is in the goal area all the same. Map2
                # run_p29: mbot2 lost the line there and never parked.
                self.get_logger().info('จอดในพื้นที่เป้าหมายแล้ว (อยู่ที่เป้าที่ทีมรู้)')
                self._change_state(GOAL_REACHED)
            else:
                # Neither line nor red: find the line again, then park.
                self._begin_line_recovery(FOLLOW)
            self.cmd_pub.publish(cmd)
            return

        # Let followers back up too, before the front ultrasonic would see
        # the yielding robot as an obstacle. This opens space for a queue.
        if (self.team_enabled and self.head_on_hiding and not self.returning
                and self.state in (SEARCH, FOLLOW, APPROACH_JUNCTION,
                                   BRANCH_CAPTURE, REACQUIRE,
                                   ALIGN_LINE)):
            peer = self._peer_ahead()
            if (peer is not None and peer[1].get('state') in
                    (YIELDING, YIELD_TURN, YIELD_ESCAPE, YIELD_WAIT, LINE_LOST)
                    and peer[2] < YIELD_CLEARANCE_M
                    and self._peer_has_priority(peer[0], peer[1])):
                self._begin_yield(peer[0])
                self.cmd_pub.publish(cmd)
                return

        if not self.ultrasonic.obstacle_ahead(OBSTACLE_STOP_DISTANCE_M):
            self.peer_wait = None  # nobody in front any more
        # Stop for one control tick before reversing.
        # Standing or pivoting at a junction cannot hit anything ahead, and
        # the ultrasonic may be pointing down another line.
        if (self.state not in (REACQUIRE, LINE_LOST, JUNCTION_PAUSE, TURNING,
                               HOLDING, YIELD_TURN, YIELD_WAIT, YIELD_ESCAPE)
                and self.ultrasonic.obstacle_ahead(OBSTACLE_STOP_DISTANCE_M)):
            peer = self._peer_ahead() if self.team_enabled else None
            if peer is not None:
                peer_name, peer_pose, peer_distance = peer
                opposite = (abs(angle_difference(peer_pose['heading'],
                                                 self._world_pose()[2]))
                            > HEAD_ON_HEADING_RAD
                            and peer_pose.get('state') not in
                            PIVOTING_STATES + (GOAL_REACHED, GOAL_PARKING))
                # Only a lost peer may back into us while it searches; one
                # squaring up after a turn is driving away, so just wait.
                recovering = peer_pose.get('state') == LINE_LOST
                if opposite:
                    if self.head_on_hiding:
                        if self._on_head_on(peer_name, peer_pose):
                            self.cmd_pub.publish(cmd)
                            return
                    elif self._should_turn_back(peer_name, peer_pose):
                        self._begin_turn_back(peer_name, dodge=True)
                        self.cmd_pub.publish(cmd)
                        return
                if (recovering and self.head_on_hiding
                        and self._peer_has_priority(peer_name, peer_pose)):
                    self._begin_yield(peer_name)
                    self.cmd_pub.publish(cmd)
                    return
                if not (not self._peer_has_priority(peer_name, peer_pose)
                        and peer_pose.get('state') in
                        (YIELDING, YIELD_TURN, YIELD_ESCAPE, YIELD_WAIT)
                        and peer_distance > 0.40):
                    # Wait for the later robot to back away; do not mark its
                    # occupied corridor as a wall or a blocked branch.
                    if peer_pose.get('state') in (GOAL_REACHED, GOAL_PARKING):
                        # Queue for the goal: close up behind the parked
                        # teammate; at the parking gap this robot is parked.
                        if not self.ultrasonic.obstacle_ahead(GOAL_PARK_GAP_M):
                            if self.sensors.any_black():
                                self._follow_line(cmd, APPROACH_SPEED)
                        elif peer_pose.get('state') == GOAL_REACHED:
                            self.get_logger().info('จอดต่อท้ายเพื่อนในแถวเป้าหมายแล้ว')
                            self._change_state(GOAL_REACHED)
                            cmd = Twist()
                    elif not self.head_on_hiding:
                        if self.peer_wait is None or self.peer_wait['peer'] != peer_name:
                            self.peer_wait = {'peer': peer_name, 'since': now}
                            self._peer_moved_on(self.peer_wait, peer_pose, now)
                        elif self._peer_moved_on(self.peer_wait, peer_pose, now):
                            pass  # still moving: not stuck
                        elif (now - self.peer_wait['since']
                              > self._turn_back_patience(peer_pose)):
                            # It is not moving on: leave this corridor to it.
                            self.peer_wait = None
                            self._begin_turn_back(peer_name)
                    self.cmd_pub.publish(cmd)
                    return
            elif (self.ultrasonic.obstacle_ahead(WALL_DEAD_END_M)
                    # Just after turning at a junction the robot is not yet
                    # square and the beam can catch a wall beside the node
                    # (Map1_Walled p37: mbot1 and mbot4 took J145's east arm
                    # for a dead end 0.1 m from the node, 150 s of U-turns).
                    # A dead-end arm is at least one 0.4 m leg long.
                    and self.state not in (BRANCH_CAPTURE, ALIGN_LINE, ROUTE_ARC)
                    and self.distance_total >= self.trigger_resume_distance):
                if self.team_enabled and self.active_team_branch is not None:
                    self._team_report({'type': 'BLOCKED', **self.active_team_branch})
                    self.active_team_branch = None
                world = self._world_pose()
                self._report_node('DEAD_END', world[:2], world[2])
                self._trail_event('BLOCKED_BRANCH')
                # Turn on the spot, never back away: the robot has no rear
                # sensor, and a timed reverse in a short arm can carry it
                # past the junction it came from, off every line.
                self._start_turn(math.pi, RETURNING, 'UTURN')
                self.dead_end_behind = True
                self.get_logger().warning('เจอกำแพง: หมุนกลับตัวอยู่กับที่ แล้วตามเส้นย้อน')
                self.cmd_pub.publish(cmd)
                return

        if self.state == BRANCH_CAPTURE:
            # The centered yellow marker separates crossing from branch.
            # Accept black almost immediately after leaving that marker.
            progress = self.distance_total - self.branch_capture_start_distance
            if (progress >= BRANCH_CAPTURE_IGNORE_M
                    and not self.sensors.any_yellow()
                    and self.sensors.any_black()):
                self.get_logger().debug(
                    f'จับกิ่งที่เลือกได้หลัง {progress:.2f} m; '
                    f'pose={self.pose[:2]}, black={self.sensors.black}')
                self.align_last_black_at = now
                self.inner_confirm_ticks = 0
                self.line_search_after = FOLLOW
                self._change_state(ALIGN_LINE)
            elif progress >= BRANCH_CAPTURE_MAX_M:
                self.get_logger().warning(
                    'เลี้ยวแล้วจับเส้นไม่ได้ กลับมาตั้งหลักและให้ทีมลองทางนี้ใหม่')
                self._reject_unseen_branch()
            else:
                target = (self.active_junction_world
                          if self.team_enabled and self.use_ground_truth
                          and self.active_junction_world is not None
                          else self.junctions[-1]['position'])
                sensor_x, sensor_y = self._sensor_position()
                dx = target[0] - sensor_x
                dy = target[1] - sensor_y
                heading = self.branch_capture_heading
                lateral_error = -dx * math.sin(heading) + dy * math.cos(heading)
                yaw_error = angle_difference(heading, self.pose[2])
                cmd.linear.x = BRANCH_CAPTURE_SPEED
                cmd.angular.z = max(-0.6, min(
                    0.6, 3.0 * lateral_error + 1.5 * yaw_error))
                self.cmd_pub.publish(cmd)
                return

        if self.state in (REACQUIRE, LINE_LOST):
            if self.state == LINE_LOST and (self.lost_back_off is not None
                                            or self.lost_cycles >= LOST_CYCLE_LIMIT):
                # A retry first: black under it now is the line it kept
                # losing (crosswise at a corner, Map1_Walled run_p38 r2), so
                # squaring up on it again would only repeat the cycle.
                self._recover_lost_line(cmd, now)
                self.cmd_pub.publish(cmd)
                return
            if self.sensors.any_black():
                # A black pixel while facing backwards is not yet a recovered
                # route. Reorient to the recorded line direction first.
                if self.state == LINE_LOST and not self._lost_line_heading_ok():
                    self._recover_lost_line(cmd, now)
                    self.cmd_pub.publish(cmd)
                    return
                if self.state == REACQUIRE and not self._reacquire_heading_ok():
                    # The arm it came along, not the one it turned onto.
                    self._reacquire_sweep(cmd, now)
                    self.cmd_pub.publish(cmd)
                    return
                # Keep the turn's target while squaring up on the line: if
                # the line slips away, search on that heading again.
                self.align_guard = (self.reacquire_anchor
                                    if self.state == REACQUIRE else None)
                self.reacquire_anchor = None
                self.align_last_black_at = now
                self.inner_confirm_ticks = 0
                error = self._line_error()
                if error:
                    self.align_last_side = 1 if error > 0 else -1
                self._change_state(ALIGN_LINE)
                self.get_logger().debug(
                    f'เห็นเส้นดำ เริ่มจัดแนว: black={self.sensors.black}')
            elif self.state == LINE_LOST:
                self._recover_lost_line(cmd, now)
                if now - self.last_search_log_at >= SEARCH_LOG_SECONDS:
                    self.last_search_log_at = now
                    self.get_logger().debug(
                        f'กำลังหาเส้นดำ ({self.line_lost_phase}): '
                        f'black={self.sensors.black}, RGB={self.sensors.rgb}')
                self.cmd_pub.publish(cmd)
                return
            else:
                self._reacquire_sweep(cmd, now)
                if now - self.last_search_log_at >= SEARCH_LOG_SECONDS:
                    self.last_search_log_at = now
                    self.get_logger().debug(
                        f'ยังหาเส้นดำอยู่: black={self.sensors.black}, '
                        f'RGB={self.sensors.rgb}')
                self.cmd_pub.publish(cmd)
                return

        if self.state == ALIGN_LINE:
            if (self.align_guard is not None and abs(angle_difference(
                    self.align_guard[2], self.pose[2])) > 2 * REACQUIRE_HEADING_RAD):
                # Squaring up swung it round toward another arm: search on
                # the turn's heading instead.
                guard, self.align_guard = self.align_guard, None
                self._begin_line_recovery(self.line_search_after, guard)
                self.cmd_pub.publish(cmd)
                return
            if self.sensors.any_black():
                self.align_last_black_at = now
                error = self._line_error()
                if error:
                    self.align_last_side = 1 if error > 0 else -1
                # Both inner sensors, even right after a turn: leaving on one
                # inner sensor left the robot up to 14 deg off the line (the
                # turn's target comes from a measured arm angle), and with 3
                # robots loading the PC its outer sensor then touched its own
                # line and swept a junction that is not there (MapLoop1:
                # 15-39 such sweeps per run, 0-1 before that shortcut).
                inner_pair = self.sensors.black[1] and self.sensors.black[2]
                # ...or square to the grid with one inner sensor on the line
                # and no outer one (both inner need +-2.5 mm: see config).
                squared = ((self.sensors.black[1] or self.sensors.black[2])
                           and not self.sensors.black[0] and not self.sensors.black[3]
                           and self._square_to_grid(ALIGN_EXIT_HEADING_RAD))
                self.inner_confirm_ticks = (
                    self.inner_confirm_ticks + 1 if inner_pair or squared else 0)
                if self.inner_confirm_ticks >= INNER_CONFIRM_TICKS:
                    self.align_guard = None
                    self._change_state(self.line_search_after)
                    self.get_logger().debug(
                        f'สองตัวในอยู่บนเส้นแล้ว: black={self.sensors.black}')
                else:
                    # With only an outer sensor on black, pivot the front RGB
                    # array toward the line. Do not drive along its edge.
                    inner_seen = self.sensors.black[1] or self.sensors.black[2]
                    cmd.linear.x = ALIGN_SPEED if inner_seen else 0.0
                    cmd.angular.z = max(-ALIGN_MAX_TURN, min(
                        ALIGN_MAX_TURN, ALIGN_TURN_GAIN * error))
                    if not inner_seen and abs(cmd.angular.z) < ALIGN_MAX_TURN:
                        cmd.angular.z = self.align_last_side * ALIGN_MAX_TURN
                    self.cmd_pub.publish(cmd)
                    return
            elif now - self.align_last_black_at < ALIGN_LOST_GRACE_SECONDS:
                # Brief colour dropout: search toward the last detected side.
                self.inner_confirm_ticks = 0
                cmd.angular.z = self.align_last_side * ALIGN_MAX_TURN
                self.cmd_pub.publish(cmd)
                return
            else:
                guard, self.align_guard = self.align_guard, None
                self._begin_line_recovery(self.line_search_after, guard)
                self.inner_confirm_ticks = 0
                self.cmd_pub.publish(cmd)
                return

        if self.state == SEARCH:
            if self.sensors.any_black():
                self.get_logger().info('ออกจากจุดเริ่มสีฟ้าและพบเส้นดำแล้ว')
                world = self._world_pose()
                self._report_node('START', self._world_sensor_position(),
                                  world[2], heading=world[2])
                self._new_segment()
                self._change_state(FOLLOW)
            else:
                if self.search_start_pose is None:
                    self.search_start_pose = self.pose
                distance = math.hypot(
                    self.pose[0] - self.search_start_pose[0],
                    self.pose[1] - self.search_start_pose[1])
                if distance >= SEARCH_MAX_M:
                    self._begin_line_recovery(
                        SEARCH, anchor=self.search_start_pose)
                else:
                    cmd.linear.x = SEARCH_SPEED

        # With a team, the way back from a dead end is decided like the way
        # out: from the team map at each junction met, never from this
        # robot's own list of junctions (that list only draws its trail).
        team_map_steers = self.team_enabled and self.black_mode
        if (self.black_mode and self.outer_hit_position is not None
                and self.state in (FOLLOW, RETURNING, YIELD_ESCAPE)):
            arrived = (self._arrive_with_route_step()
                       if self.goal_route_active and self.escape is None else None)
            if arrived == 'turn':
                cmd = Twist()
                if self.state == ROUTE_ARC:
                    self._route_arc_step(cmd)  # no stop: the arc begins now
                self.cmd_pub.publish(cmd)
                return
            if arrived == 'pass':
                pass  # crossed a planned node straight: keep following
            elif (self.state == RETURNING and self.junctions
                    and not self.goal_route_active and not team_map_steers
                    and math.hypot(
                        self.outer_hit_position[0] - self.junctions[-1]['position'][0],
                        self.outer_hit_position[1] - self.junctions[-1]['position'][1])
                    <= RETURN_MARKER_RADIUS_M):
                # The saved junction itself: RETURNING handles it from memory.
                self.outer_hit_position = None
            elif ((self.state == FOLLOW or (team_map_steers and self.state == RETURNING))
                    and self._arrive_with_ahead_request()):
                if self.state == ROUTE_ARC:
                    self._route_arc_step(cmd)  # no stop: the arc begins now
                    self.cmd_pub.publish(cmd)
                    return
                # else passed straight through: keep following this tick
            elif ((self.state == FOLLOW or (team_map_steers and self.state == RETURNING))
                    and self._arc_at_known_corner()):
                cmd = Twist()
                self._route_arc_step(cmd)
                self.cmd_pub.publish(cmd)
                return
            else:
                self._begin_black_junction()
                self.cmd_pub.publish(Twist())
                return

        if self.state == YIELD_ESCAPE:
            # Dodging on its own, the arm was free of teammates when chosen:
            # something close ahead is the wall of a short arm. Go in to the
            # dead-end distance and hide there (MapSwarm1 p41: mbot5 stopped
            # 0.12 m into J17's 0.24 m stub, still in mbot4's way, and both
            # waited for good).
            local_hiding = (self.escape is not None and self.escape['hiding']
                            and self.escape.get('local'))
            if self.escape is not None and self.escape['hiding']:
                wall = local_hiding and self.ultrasonic.obstacle_ahead(WALL_DEAD_END_M)
                if self._hide_depth() >= HIDE_DEPTH_M or wall:
                    if not self.escape.get('local'):
                        self._team_report({'type': 'HIDDEN'})
                    self.get_logger().info(
                        'กิ่งที่หลบสั้น เจอกำแพง: หลบอยู่ตรงนี้ รอเพื่อนผ่าน' if wall
                        else 'หลบเข้ากิ่งข้างแล้ว: รอเพื่อนผ่าน')
                    self._change_state(YIELD_WAIT)
                    self.cmd_pub.publish(Twist())
                    return
            if self.ultrasonic.obstacle_ahead(
                    WALL_DEAD_END_M if local_hiding else OBSTACLE_STOP_DISTANCE_M):
                self.cmd_pub.publish(Twist())  # a robot, never a wall: wait
                return
            self._follow_line(cmd, RETURN_SPEED)

        if self.state == RETURNING:
            distance = self._distance_to_junction()
            yellow_now = self.sensors.any_yellow()
            at_saved_junction = (distance is not None and not team_map_steers and
                                 ((yellow_now and distance <= RETURN_MARKER_RADIUS_M)
                                  or self._return_reached_junction()))
            # On a planned route the outer sensors find each node instead.
            if (at_saved_junction and not (self.black_mode and self.goal_route_active)
                    and self._at_junction(returning=True)):
                cmd = Twist()
            elif distance is None and yellow_now:
                # If the outward pass missed this marker, recover a side branch
                # only from actual outer-sensor evidence at the yellow centre.
                left, right = self.sensors.junction_sides()
                if left or right:
                    self.junction_count += 1
                    self.junctions.append({
                        'id': self.junction_count,
                        'position': self._sensor_position(),
                        'world_position': self._world_sensor_position(),
                        'heading': self.pose[2] + math.pi,
                        'world_heading': self._world_pose()[2] + math.pi,
                        'left_open': right,
                        'right_open': left,
                    })
                    self.get_logger().warning(
                        'ขาไปพลาดการบันทึกแยก; ตรวจพบกิ่งตอนขากลับ')
                    self._at_junction(returning=True)
                    cmd = Twist()
                else:
                    cmd.linear.x = JUNCTION_RETURN_SPEED
            else:
                speed = (JUNCTION_RETURN_SPEED if (yellow_now or
                         (distance is not None and distance < JUNCTION_SLOW_RADIUS_M))
                         else RETURN_SPEED)
                cap = self._route_turn_speed_cap() if team_map_steers else None
                if cap is not None:
                    speed = min(speed, cap)  # slow for the arc round a known turn
                if (not self.black_mode and distance is not None
                        and distance < JUNCTION_SLOW_RADIUS_M
                        and not self.sensors.any_black()):
                    # Paint or a short camera dropout can hide the black line
                    # next to a junction. Use this robot's saved junction
                    # position to cross the marker instead of oscillating
                    # between RETURNING and LINE_LOST. Yellow markers only: a
                    # black maze has no paint, and steering at a junction it
                    # had just driven past swung the robot round in an arc off
                    # every line (MapSwarm1 p40: mbot4 turned back 0.16 m into
                    # J44's north arm, crossed the T and arced 0.4 m away).
                    sx, sy = self._sensor_position()
                    jx, jy = self.junctions[-1]['position']
                    desired = math.atan2(jy - sy, jx - sx)
                    cmd.linear.x = JUNCTION_RETURN_SPEED
                    cmd.angular.z = max(-MAX_TURN, min(
                        MAX_TURN, 1.5 * angle_difference(desired, self.pose[2])))
                elif yellow_now and not self.sensors.any_black():
                    # The warning stripe temporarily covers the inner black
                    # line; keep heading toward J instead of declaring loss.
                    cmd.linear.x = speed
                else:
                    self._follow_line(cmd, speed)

        if (self.state in (FOLLOW, RETURNING) and team_map_steers
                and not self.goal_route_active):
            self._ask_ahead()

        if self.state == FOLLOW:
            distance = self._distance_to_junction()
            yellow_now = self.sensors.any_yellow()
            if (self.wait_for_yellow_clear and
                    not yellow_now and
                    (distance is None or distance > JUNCTION_ESCAPE_DISTANCE_M)):
                self.wait_for_yellow_clear = False
            if not self.wait_for_yellow_clear and yellow_now:
                self.approach_start_distance = self.distance_total
                self._change_state(APPROACH_JUNCTION)
                self.get_logger().debug(
                    f'เห็นจุดเหลืองตรงแยก: ตรวจตัวนอก; '
                    f'black={self.sensors.black}, yellow={self.sensors.yellow}')
            else:
                ramp = min(1.0, (now - self.state_start_time) /
                           FOLLOW_RAMP_SECONDS)
                cruise_speed = (FOLLOW_RAMP_START_SPEED +
                                (FORWARD_SPEED - FOLLOW_RAMP_START_SPEED) * ramp)
                cap = self._route_turn_speed_cap()
                if cap is not None:
                    cruise_speed = min(cruise_speed, cap)
                self._follow_line(
                    cmd, APPROACH_SPEED if yellow_now else cruise_speed)

        if self.state == APPROACH_JUNCTION:
            left, right = self.sensors.junction_sides()
            since_marker = self.distance_total - self.approach_start_distance
            if ((left or right) and self.sensors.any_yellow()
                    and since_marker <= JUNCTION_APPROACH_MAX_M):
                candidate = (left, right)
                if candidate == self.junction_candidate:
                    self.junction_candidate_ticks += 1
                else:
                    self.junction_candidate = candidate
                    self.junction_candidate_ticks = 1
                if self.junction_candidate_ticks < 3:
                    self.cmd_pub.publish(Twist())
                    return
                self.junction_candidate = None
                self.junction_candidate_ticks = 0
                # A side branch seen by an outer sensor at the marker is the
                # junction. Stop on this control tick, before driving past it.
                self.wait_for_yellow_clear = True
                self._at_junction(returning=False, left_open=left, right_open=right)
                cmd = Twist()
            else:
                # The narrow yellow centre may be seen one frame before the
                # outer sensors reach the side line. Creep only to that point.
                self.junction_candidate = None
                self.junction_candidate_ticks = 0
                if (since_marker > JUNCTION_APPROACH_ABORT_M or
                        (not self.sensors.any_black() and
                         not self.sensors.any_yellow() and
                         self.distance_total - self.last_path_color_distance >
                         PATH_COLOR_GRACE_M)):
                    self.get_logger().warning(
                        'ยังยืนยันทางแยกไม่ได้ กลับไปหาเส้นก่อน')
                    self.wait_for_yellow_clear = True
                    if self.sensors.any_black():
                        self._change_state(FOLLOW)
                    else:
                        self._begin_line_recovery(FOLLOW)
                else:
                    cmd.linear.x = APPROACH_SPEED
                    if self.sensors.black[1] or self.sensors.black[2]:
                        cmd.angular.z = self._line_follow_turn()

        if self.state == JUNCTION_PAUSE:
            cmd = Twist()
            # Leave as soon as the team has answered; the pause is only the
            # longest wait before re-checking an unanswered request.
            answered = self.team_enabled and self.team_choice is not None
            if answered or now - self.state_start_time >= junction_pause_seconds:
                if self.team_enabled:
                    if (self.team_choice is not None and
                            self.team_choice.get('choice') is None):
                        if not self.no_route_logged:
                            message = ('ไม่มีกิ่งสำรวจที่ว่างและไปถึงได้: หยุดรอข้อมูลใหม่'
                                       if self.team_choice.get('reason') == 'WAIT_FOR_FRONTIER'
                                       else 'ยังไม่มีทางยืนยันถึงเป้าหมาย: หยุดรอข้อมูลใหม่')
                            self.get_logger().warning(message)
                            self.no_route_logged = True
                        if (self._team_choice_is_stale()
                                or now - self.last_team_request_at >= 5.0):
                            self._refresh_team_request()
                        self.cmd_pub.publish(cmd)
                        return
                    if not self._apply_team_choice():
                        self.cmd_pub.publish(cmd)
                        return
                if not self.returning:
                    # The outward pass asked from the centre already.
                    self._leave_junction_center()
                    self.cmd_pub.publish(cmd)
                    return
                # RGB sits 8.5 cm ahead of the wheel centre. The outer sensor
                # stops at the actual junction; move the wheels to its centre
                # before rotating or crossing straight.
                self.center_start = self.pose[:2]
                self.center_heading = self.pose[2]
                if self.black_mode:
                    # Exit headings were measured from the scan pivot.
                    self.center_target = self.junctions[-1]['position']
                    self.center_on_axle = True
                self._change_state(CENTERING)

        if (self.trail_id and (self.sensors.any_black() or self.sensors.any_yellow())
                and now - self.last_trail_update >= TRAIL_UPDATE_SECONDS
                and self.state in (FOLLOW, APPROACH_JUNCTION, RETURNING)):
            self._trail_event('IN_PROGRESS')
        self.cmd_pub.publish(cmd)
