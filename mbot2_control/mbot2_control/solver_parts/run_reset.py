"""Sim reset protocol (/maze_team/reset): stop, clear per-run state, wait, go."""

import json
import time

from geometry_msgs.msg import Twist

# No `go` this long after `stop`: say so once, but keep resting (never walk off).
GO_WAIT_WARN_SECONDS = 30.0
# Team state/decision of the old run_id are dropped for at most this long.
OLD_RUN_IGNORE_SECONDS = 2.0


class RunResetMixin:
    def _init_reset_state(self):
        """Fields that belong to the reset protocol itself, not to a run."""
        self.resting = False
        self.rest_reset_id = None
        self.rest_since = 0.0
        self.rest_go_at = None
        self.rest_warned = False
        self.handled_resets = set()  # (reset_id, phase) already acted on
        self.team_run_id = None  # run_id of the latest /maze_team/state seen
        self.ignore_run_id = None
        self.ignore_until = 0.0

    def _drop_old_run(self, data):
        """True for a team message that still carries the run_id being reset."""
        run_id = data.get('run_id')
        if run_id is None or run_id != self.ignore_run_id:
            return False
        if time.monotonic() >= self.ignore_until:
            self.ignore_run_id = None
            return False
        return True

    def _on_team_reset(self, msg):
        try:
            data = json.loads(msg.data)
            phase = data['phase']
            reset_id = str(data['reset_id'])
        except (ValueError, TypeError, KeyError):
            return
        if not isinstance(data, dict) or phase not in ('stop', 'go'):
            return
        key = (reset_id, phase)
        if key in self.handled_resets:
            return
        if phase == 'stop':
            self.handled_resets.add(key)
            self.cmd_pub.publish(Twist())
            now = time.monotonic()
            self.resting = True
            self.rest_reset_id = reset_id
            self.rest_since = now
            self.rest_go_at = None
            self.rest_warned = False
            self.ignore_run_id = self.team_run_id
            self.ignore_until = now + OLD_RUN_IGNORE_SECONDS
            self._init_run_state()
            self.get_logger().info(f'รีเซ็ต {reset_id}: หยุดและล้าง state แล้ว รอคำสั่ง go')
        elif self.resting and reset_id == self.rest_reset_id:
            self.handled_resets.add(key)
            delays = data.get('release_delay_s')
            delay = 0.0
            if isinstance(delays, dict):
                try:
                    delay = max(0.0, float(delays.get(self.robot_id, 0.0)))
                except (TypeError, ValueError):
                    delay = 0.0
            self.rest_go_at = time.monotonic() + delay
            self.get_logger().info(f'รีเซ็ต {reset_id}: จะออกเดินใน {delay:.1f} วินาที')

    def _reset_rest_tick(self):
        """True while resting: send a zero Twist and skip sensors and reports."""
        if not self.resting:
            return False
        now = time.monotonic()
        if self.rest_go_at is not None and now >= self.rest_go_at:
            # The robot is back at its spawn now: start from a clean slate.
            self.resting = False
            self.rest_go_at = None
            self._init_run_state()
            self.get_logger().info('รีเซ็ตเสร็จ: เริ่มค้นหาใหม่')
            return False
        if (self.rest_go_at is None and not self.rest_warned
                and now - self.rest_since > GO_WAIT_WARN_SECONDS):
            self.rest_warned = True
            self.get_logger().warning('ไม่ได้รับ go หลัง stop 30 วินาที: พักต่อไป')
        self.cmd_pub.publish(Twist())
        return True
