#!/usr/bin/env python3
"""บันทึก topic ของทีมเป็น JSONL พร้อม sim time แล้วสรุปผลเมื่อหยุด (Ctrl+C / SIGINT).

ใช้วัดผลรอบซิม: เวลาที่หุ่นแต่ละตัวถึงเป้าหมายนับเป็น sim time (เวลาของหุ่นในซิม)
ไม่ใช่นาฬิกาเครื่อง เพราะซิมบน WSL วิ่งช้ากว่าเวลาจริงหลายเท่า

    python3 record_team.py OUT.jsonl ROBOT_COUNT
ต้อง source ROS และใช้ ROS_DOMAIN_ID เดียวกับซิม; launch หลายหุ่น bridge /clock ไว้แล้ว

บรรทัดใน OUT.jsonl: {"sim_t", "wall_t", "topic", "data"} (state เก็บทุก 1 วินาทีของ sim time)
สรุป (ดู team_stats.py) เขียนที่ OUT.summary.json และพิมพ์ออกจอ

ข้อจำกัด: นับการเปลี่ยน state จาก /maze_team/state ที่ออกทุก 0.5 วินาที state ที่สั้นกว่านั้น
(เช่นสแกนแยกที่จบเร็ว) อาจไม่ถูกนับ จึงเป็นค่าต่ำสุด ไม่ใช่ค่าแน่นอน
"""

import json
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from team_stats import TeamStats  # noqa: E402

STATE_EVERY_S = 1.0


class TeamRecorder(Node):

    def __init__(self, out_path, robot_count):
        super().__init__('team_recorder',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out = open(out_path, 'w', buffering=1, encoding='utf-8')
        self.wall0 = time.monotonic()
        self.stats = TeamStats(robot_count)
        self.last_state_saved = -1e9
        self.bad_messages = 0
        latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/maze_team/state', self.on_state, latched)
        self.create_subscription(String, '/maze_team/decision',
                                 lambda m: self.on_message('decision', m), latched)
        self.create_subscription(String, '/maze_team/report', self.on_report, 50)

    def times(self):
        return self.get_clock().now().nanoseconds / 1e9, time.monotonic() - self.wall0

    def parse(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            self.bad_messages += 1
            return None
        return data if isinstance(data, dict) else None

    def write(self, topic, data, sim_t, wall_t):
        self.out.write(json.dumps({'sim_t': round(sim_t, 2), 'wall_t': round(wall_t, 2),
                                   'topic': topic, 'data': data}) + '\n')

    def on_message(self, topic, msg):
        data = self.parse(msg)
        if data is not None:
            self.write(topic, data, *self.times())

    def on_report(self, msg):
        data = self.parse(msg)
        if data is None or data.get('type') == 'POSE':
            return
        sim_t, wall_t = self.times()
        if data.get('type') == 'GOAL':
            self.stats.on_goal_report(sim_t, data.get('robot'))
        self.write('report', data, sim_t, wall_t)

    def on_state(self, msg):
        data = self.parse(msg)
        if data is None:
            return
        sim_t, wall_t = self.times()
        self.stats.on_state(sim_t, wall_t, data)
        if sim_t - self.last_state_saved >= STATE_EVERY_S:
            self.last_state_saved = sim_t
            self.write('state', data, sim_t, wall_t)


def main():
    if len(sys.argv) != 3:
        sys.exit('usage: record_team.py OUT.jsonl ROBOT_COUNT')
    out_path, robot_count = sys.argv[1], int(sys.argv[2])
    rclpy.init()
    node = TeamRecorder(out_path, robot_count)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))
    while not stop and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
    result = node.stats.summary(wall_now=time.monotonic() - node.wall0)
    result['bad_messages'] = node.bad_messages
    with open(os.path.splitext(out_path)[0] + '.summary.json', 'w', encoding='utf-8') as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    node.out.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
