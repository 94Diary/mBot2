#!/usr/bin/env python3
"""บันทึก topic ของทีมเป็น JSONL พร้อม sim time แล้วสรุปผลเมื่อหยุด (Ctrl+C / SIGINT).

ใช้วัดผลรอบซิม: เวลาที่หุ่นแต่ละตัวถึงเป้าหมายนับเป็น sim time (เวลาของหุ่นในซิม)
ไม่ใช่นาฬิกาเครื่อง เพราะซิมบน WSL วิ่งช้ากว่าเวลาจริงหลายเท่า

    python3 record_team.py OUT.jsonl
ต้อง source ROS และใช้ ROS_DOMAIN_ID เดียวกับซิม; launch หลายหุ่น bridge /clock ไว้แล้ว

บรรทัดใน OUT.jsonl: {"sim_t", "wall_t", "topic", "data"} (state เก็บทุก 1 วินาทีของ sim time)
สรุปเขียนที่ OUT.summary.json และพิมพ์ออกจอ

ข้อจำกัด: นับการเปลี่ยน state จาก /maze_team/state ที่ออกทุก 0.5 วินาที state ที่สั้นกว่านั้น
(เช่นสแกนแยกที่จบเร็ว) อาจไม่ถูกนับ จึงเป็นค่าต่ำสุด ไม่ใช่ค่าแน่นอน
"""

import json
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

COUNTED_STATES = ('JUNCTION_SCAN', 'LINE_LOST', 'YIELDING', 'HOLDING')
STATE_EVERY_S = 1.0


class TeamRecorder(Node):

    def __init__(self, out_path):
        super().__init__('team_recorder',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out_path = out_path
        self.out = open(out_path, 'w', buffering=1, encoding='utf-8')
        self.wall0 = time.monotonic()
        self.sim0 = None
        self.wall_at_sim0 = None
        self.last_state_saved = -1e9
        self.robot_state = {}
        self.counts = {}
        self.goal_at = {}
        self.first_goal_report = None
        self.last_sim = 0.0
        latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/maze_team/state', self.on_state, latched)
        self.create_subscription(String, '/maze_team/decision',
                                 lambda m: self.write('decision', m.data), latched)
        self.create_subscription(String, '/maze_team/report', self.on_report, 50)

    def sim_now(self):
        t = self.get_clock().now().nanoseconds / 1e9
        if t > 0 and self.sim0 is None:
            self.sim0 = t
            self.wall_at_sim0 = time.monotonic()
        if t > 0:
            self.last_sim = t
        return t

    def write(self, topic, text):
        self.out.write(json.dumps({'sim_t': round(self.sim_now(), 2),
                                   'wall_t': round(time.monotonic() - self.wall0, 2),
                                   'topic': topic, 'data': json.loads(text)}) + '\n')

    def on_report(self, msg):
        data = json.loads(msg.data)
        if data.get('type') == 'POSE':
            return
        if data.get('type') == 'GOAL' and self.first_goal_report is None:
            self.first_goal_report = (round(self.sim_now(), 2), data.get('robot'))
        self.write('report', msg.data)

    def on_state(self, msg):
        now = self.sim_now()
        data = json.loads(msg.data)
        for robot, info in data.get('robots', {}).items():
            state = info.get('state')
            if state != self.robot_state.get(robot):
                self.robot_state[robot] = state
                per_robot = self.counts.setdefault(robot, {s: 0 for s in COUNTED_STATES})
                if state in per_robot:
                    per_robot[state] += 1
                if state == 'GOAL_REACHED' and robot not in self.goal_at:
                    self.goal_at[robot] = round(now, 2)
        if now - self.last_state_saved >= STATE_EVERY_S:
            self.last_state_saved = now
            self.write('state', msg.data)

    def summary(self):
        sim_elapsed = (self.last_sim - self.sim0) if self.sim0 else 0.0
        wall_elapsed = (time.monotonic() - self.wall_at_sim0) if self.wall_at_sim0 else 0.0
        return {
            'sim_elapsed_s': round(sim_elapsed, 1),
            'wall_elapsed_s': round(wall_elapsed, 1),
            'real_time_factor': round(sim_elapsed / wall_elapsed, 3) if wall_elapsed else None,
            'first_goal_report': self.first_goal_report,
            'goal_reached_sim_t': self.goal_at,
            'all_reached_sim_t': (max(self.goal_at.values())
                                  if self.goal_at and len(self.goal_at) == len(self.robot_state)
                                  else None),
            'final_states': self.robot_state,
            'state_entries': self.counts,
        }


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: record_team.py OUT.jsonl')
    rclpy.init()
    node = TeamRecorder(sys.argv[1])
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))
    while not stop and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
    result = node.summary()
    with open(sys.argv[1].rsplit('.', 1)[0] + '.summary.json', 'w', encoding='utf-8') as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    node.out.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
