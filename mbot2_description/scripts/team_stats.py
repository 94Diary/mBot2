"""คำนวณสรุปผลรอบซิมจาก snapshot ของ /maze_team/state (ไม่ใช้ ROS เพื่อให้ทดสอบได้).

เวลาที่รับเข้ามา:
- ``sim_t``: sim time จาก /clock (วินาทีนับจากเปิดซิม) ข้อความที่มาถึงก่อน /clock
  (sim_t <= 0 เช่น state ที่ค้างไว้แบบ latched) จะไม่ถูกนับ เพราะยังไม่รู้เวลา
- ``wall_t``: นาฬิกาเครื่อง ใช้คำนวณว่าซิมเร็วกี่เท่าของเวลาจริงเท่านั้น

"หุ่นว่าง" คือหุ่นที่ตำแหน่งขยับไม่เกิน ``IDLE_MOVE_M`` ติดต่อกัน (ยกเว้นตอนจอดในเป้าหมายแล้ว)
นับเป็นค่าโดยประมาณ: หุ่นที่หมุนอยู่กับที่นานๆ (เช่นสแกนแยก) ก็ถูกนับว่าว่างด้วย
"""

import math

COUNTED_STATES = ('JUNCTION_SCAN', 'LINE_LOST', 'YIELDING', 'HOLDING')
PARKED_STATES = ('GOAL_PARKING', 'GOAL_REACHED')
IDLE_MOVE_M = 0.02
IDLE_REPORT_S = 10.0


class TeamStats:

    def __init__(self, expected_robots):
        self.expected_robots = int(expected_robots)
        self.robot_state = {}
        self.counts = {}
        self.goal_at = {}
        self.first_goal_report = None
        self.sim_first = self.sim_last = None
        self.wall_first = self.wall_last = None
        # หุ่นแต่ละตัว: (x, y, t ที่เริ่มนิ่ง, t ล่าสุดที่ยังนิ่ง, นับตอนนี้แล้วหรือยัง)
        self.still = {}
        self.idle_count = {}
        self.idle_closed_s = {}

    def _tick(self, sim_t, wall_t):
        if self.sim_first is None:
            self.sim_first, self.wall_first = sim_t, wall_t
        self.sim_last, self.wall_last = sim_t, wall_t

    def on_goal_report(self, sim_t, robot):
        if sim_t > 0 and self.first_goal_report is None:
            self.first_goal_report = (round(sim_t, 2), robot)

    def on_state(self, sim_t, wall_t, data):
        if sim_t <= 0:
            return
        self._tick(sim_t, wall_t)
        for robot, info in data.get('robots', {}).items():
            state = info.get('state')
            if state != self.robot_state.get(robot):
                self.robot_state[robot] = state
                entries = self.counts.setdefault(robot, {s: 0 for s in COUNTED_STATES})
                if state in entries:
                    entries[state] += 1
                if state == 'GOAL_REACHED' and robot not in self.goal_at:
                    self.goal_at[robot] = round(sim_t, 2)
            self._track_idle(robot, sim_t, state, info)

    def _close_idle(self, robot):
        x, y, start, last, counted = self.still[robot]
        if counted:
            self.idle_closed_s[robot] = self.idle_closed_s.get(robot, 0.0) + (last - start)

    def _track_idle(self, robot, sim_t, state, info):
        self.idle_count.setdefault(robot, 0)
        try:
            x, y = float(info['x']), float(info['y'])
        except (KeyError, TypeError, ValueError):
            return
        current = self.still.get(robot)
        if state in PARKED_STATES:  # จอดในเป้าหมายแล้ว: นิ่งได้ ไม่นับว่าว่าง
            if current is not None:
                self._close_idle(robot)
                del self.still[robot]
            return
        if current is None or math.hypot(x - current[0], y - current[1]) > IDLE_MOVE_M:
            if current is not None:
                self._close_idle(robot)
            self.still[robot] = (x, y, sim_t, sim_t, False)
            return
        x0, y0, start, _, counted = current
        if not counted and sim_t - start >= IDLE_REPORT_S:
            counted = True
            self.idle_count[robot] += 1
        self.still[robot] = (x0, y0, start, sim_t, counted)

    def summary(self, wall_now):
        idle_s = dict(self.idle_closed_s)
        for robot, (_, _, start, last, counted) in self.still.items():
            if counted:
                idle_s[robot] = idle_s.get(robot, 0.0) + (last - start)
        span_wall = (self.wall_last - self.wall_first) if self.wall_first is not None else 0.0
        span_sim = (self.sim_last - self.sim_first) if self.sim_first is not None else 0.0
        return {
            'expected_robots': self.expected_robots,
            'sim_first_t': self.sim_first,
            'sim_last_t': self.sim_last,
            'wall_stopped_s': round(wall_now, 1),
            'real_time_factor': round(span_sim / span_wall, 3) if span_wall > 0 else None,
            'first_goal_report': self.first_goal_report,
            'goal_reached_sim_t': dict(self.goal_at),
            'all_reached_sim_t': (max(self.goal_at.values())
                                  if len(self.goal_at) >= self.expected_robots else None),
            'final_states': dict(self.robot_state),
            'state_entries': self.counts,
            'idle_over_10s': dict(self.idle_count),
            'idle_seconds': {r: round(v, 2) for r, v in idle_s.items()},
        }
