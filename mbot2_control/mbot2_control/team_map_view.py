"""Show the team map (/maze_team/state) in the terminal.

Keys: 1-5 show the path that robot has walked, 0 hides it, q quits.
The walked path is drawn from the positions in /maze_team/state and is for
display only; no robot uses it.
"""

import json
import math
import os
import select
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from mbot2_control.map_view import legend, render, robot_number

TRAIL_STEP_M = 0.02  # keep a walked-path point every 2 cm


class TeamMapView(Node):
    def __init__(self):
        super().__init__('team_map_view')
        self.declare_parameter('colour', True)
        self.colour = self.get_parameter('colour').value
        self.state = None
        self.run_id = None
        self.trails = {}
        self.shown = None
        self.dirty = True
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/maze_team/state', self._on_state, qos)
        self.create_timer(0.1, self._on_keys)
        self.create_timer(1.0, self._draw)
        self.quit = False

    def _on_state(self, message):
        try:
            state = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if state.get('run_id') != self.run_id:  # a new run: forget old paths
            self.run_id = state.get('run_id')
            self.trails = {}
        for name, robot in state.get('robots', {}).items():
            trail = self.trails.setdefault(name, [])
            point = (robot['x'], robot['y'])
            if not trail or math.dist(trail[-1], point) >= TRAIL_STEP_M:
                trail.append(point)
        self.state = state
        self.dirty = True

    def _on_keys(self):
        if not sys.stdin.isatty():
            return
        while select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)
            if key in ('q', 'Q'):
                self.quit = True
            elif key == '0':
                self.shown = None
            elif key.isdigit() and self.state:
                names = sorted(self.state.get('robots', {}))
                for name in names:
                    if robot_number(name, names) == key:
                        self.shown = name
            self.dirty = True
        if self.dirty:
            self._draw()

    def _draw(self):
        self.dirty = False
        if self.state is None:
            text = 'รอข้อมูลจาก /maze_team/state ... (ตัวกลาง team_coordinator ต้องทำงานอยู่)'
        else:
            trail = self.trails.get(self.shown, []) if self.shown else []
            text = '\n'.join([
                'แผนที่ทีม (Main Map)  ขึ้นบน = +y (เหนือ)  1 ช่อง = %.2f ม. แนวนอน' % 0.05,
                render(self.state, trail, colour=self.colour),
                '',
                legend(self.state, self.shown, colour=self.colour),
                'กด 1-5 = ดูเส้นทางที่หุ่นตัวนั้นเดินมา, 0 = ซ่อน, q = ออก',
            ])
        sys.stdout.write('\033[H\033[2J' + text + '\n')
        sys.stdout.flush()


def main(args=None):
    rclpy.init(args=args)
    node = TeamMapView()
    saved = None
    if sys.stdin.isatty():
        import termios
        import tty
        saved = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
    try:
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if saved is not None:
            import termios
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        os.write(sys.stdout.fileno(), b'\n')


if __name__ == '__main__':
    main()
