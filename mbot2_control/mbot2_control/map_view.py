"""Draw the team map from /maze_team/state as text (no ROS imports).

Everything here comes from the coordinator's snapshot: the junctions the
robots reported, the links between them, the robots' last positions and the
goal. Nothing is loaded from the maze file.
"""

import math

# Metres per character. A terminal cell is about twice as tall as it is wide,
# so rows cover twice the distance of columns to keep the map square.
COL_M = 0.05
ROW_M = 0.10
STUB_M = 0.12  # how far an arm with an unknown far end is drawn

RESET = '\033[0m'
ROBOT_STYLES = ['robot_0', 'robot_1', 'robot_2', 'robot_3', 'robot_4']
COLOURS = {
    'robot_0': '\033[1;30;106m',
    'robot_1': '\033[1;30;105m',
    'robot_2': '\033[1;30;103m',
    'robot_3': '\033[1;30;102m',
    'robot_4': '\033[1;30;104m',
    'link': '\033[37m',
    'open': '\033[1;33m',
    'claimed': '\033[36m',
    'blocked': '\033[31m',
    'node': '\033[1;37m',
    'goal': '\033[1;41;97m',
    'start': '\033[1;44;97m',
    'trail': '\033[2;96m',
}

NODE_CHARS = {'JUNCTION': '+', 'CORNER': '+', 'DEAD_END': 'x',
              'START': 'S', 'GOAL': 'G'}


def robot_number(name, names):
    digits = ''.join(ch for ch in name if ch.isdigit())
    return digits[-1:] or str(sorted(names).index(name) + 1)


def arm_kind(branch):
    """Short label for an arm: link, open (not explored), claimed, blocked."""
    if branch.get('leads_to'):
        return 'link'
    status = branch.get('status')
    if status == 'BLOCKED':
        return 'blocked'
    if branch.get('owner') or status == 'CLAIMED':
        return 'claimed'
    return 'open'


class Canvas:
    def __init__(self, x_min, y_max, cols, rows, colour):
        self.x_min, self.y_max = x_min, y_max
        self.cols, self.rows = cols, rows
        self.colour = colour
        self.cells = [[(' ', None)] * cols for _ in range(rows)]

    def cell(self, x, y):
        return (round((self.y_max - y) / ROW_M), round((x - self.x_min) / COL_M))

    def put(self, x, y, char, style=None, over=True):
        row, col = self.cell(x, y)
        if 0 <= row < self.rows and 0 <= col < self.cols:
            if over or self.cells[row][col][0] == ' ':
                self.cells[row][col] = (char, style)

    def line(self, x0, y0, x1, y1, style, over=False):
        r0, c0 = self.cell(x0, y0)
        r1, c1 = self.cell(x1, y1)
        steps = max(abs(r1 - r0), abs(c1 - c0), 1)
        char = '-' if r0 == r1 else '|' if c0 == c1 else '.'
        for i in range(1, steps):
            row = round(r0 + (r1 - r0) * i / steps)
            col = round(c0 + (c1 - c0) * i / steps)
            if 0 <= row < self.rows and 0 <= col < self.cols:
                if over or self.cells[row][col][0] == ' ':
                    self.cells[row][col] = (char, style)

    def text(self):
        lines = []
        for row in self.cells:
            parts = []
            for char, style in row:
                if self.colour and style:
                    parts.append(COLOURS[style] + char + RESET)
                else:
                    parts.append(char)
            lines.append(''.join(parts).rstrip())
        return '\n'.join(lines)


def _bounds(points, margin):
    xs = [p[0] for p in points] or [0.0]
    ys = [p[1] for p in points] or [0.0]
    return min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin


def render(state, trail=None, colour=True):
    """Return the map as text; trail is a list of (x, y) for trail_robot."""
    nodes = {node['id']: node for node in state.get('junctions', [])}
    robots = state.get('robots', {})
    goal = state.get('goal')
    trail = trail or []
    points = [(n['x'], n['y']) for n in nodes.values()]
    points += [(r['x'], r['y']) for r in robots.values()]
    points += list(trail)
    if goal:
        points.append((goal['x'], goal['y']))
    if not points:
        return 'ยังไม่มีข้อมูลแผนที่ (รอ /maze_team/state)'
    x_min, x_max, y_min, y_max = _bounds(points, STUB_M + COL_M)
    canvas = Canvas(x_min, y_max,
                    round((x_max - x_min) / COL_M) + 1,
                    round((y_max - y_min) / ROW_M) + 1, colour)

    for (x0, y0), (x1, y1) in zip(trail, trail[1:]):
        canvas.line(x0, y0, x1, y1, 'trail', over=True)
        canvas.put(x1, y1, ':', 'trail')

    for node in nodes.values():
        for key, branch in node.get('branches', {}).items():
            kind = arm_kind(branch)
            if kind == 'link':
                far = nodes.get(branch['leads_to']['node'])
                if far is not None:
                    canvas.line(node['x'], node['y'], far['x'], far['y'], 'link')
                continue
            heading = branch.get('heading', int(key) * math.pi / 2)
            end_x = node['x'] + STUB_M * math.cos(heading)
            end_y = node['y'] + STUB_M * math.sin(heading)
            canvas.line(node['x'], node['y'], end_x, end_y, kind)
            canvas.put(end_x, end_y, {'open': '?', 'claimed': '~',
                                      'blocked': '#'}[kind], kind)

    for node in nodes.values():
        style = {'GOAL': 'goal', 'START': 'start'}.get(node['kind'], 'node')
        canvas.put(node['x'], node['y'], NODE_CHARS.get(node['kind'], 'o'), style)
    if goal:
        canvas.put(goal['x'], goal['y'], 'G', 'goal')

    names = sorted(robots)
    for index, name in enumerate(names):
        robot = robots[name]
        canvas.put(robot['x'], robot['y'], robot_number(name, names),
                   ROBOT_STYLES[index % len(ROBOT_STYLES)])
    return canvas.text()


def legend(state, trail_robot=None, colour=True):
    nodes = state.get('junctions', [])
    robots = state.get('robots', {})
    names = sorted(robots)
    kinds = {}
    arms = {'open': 0, 'claimed': 0, 'blocked': 0, 'link': 0}
    for node in nodes:
        kinds[node['kind']] = kinds.get(node['kind'], 0) + 1
        for branch in node.get('branches', {}).values():
            arms[arm_kind(branch)] += 1

    def paint(style, text):
        return COLOURS[style] + text + RESET if colour else text

    lines = [
        'สัญลักษณ์: + แยก/มุม  x ทางตัน  S จุดเริ่ม  G เป้าหมาย  '
        + paint('open', '?') + ' กิ่งที่ยังไม่มีใครไป  '
        + paint('claimed', '~') + ' กิ่งที่มีหุ่นกำลังสำรวจ  '
        + paint('blocked', '#') + ' กิ่งตัน/ปิด  ตัวเลข = หุ่น',
        'แผนที่ทีม: จุด %d (%s) | กิ่งเชื่อมแล้ว %d, ยังไม่ไป %d, กำลังสำรวจ %d, ตัน %d' % (
            len(nodes),
            ', '.join('%s %d' % (k, v) for k, v in sorted(kinds.items())) or '-',
            arms['link'] // 2, arms['open'], arms['claimed'], arms['blocked']),
    ]
    goal = state.get('goal')
    lines.append('เป้าหมาย: ' + ('เจอแล้วโดย %s ที่ (%.2f, %.2f)' % (
        goal['robot'], goal['x'], goal['y']) if goal else 'ยังไม่เจอ'))
    assignments = state.get('assignments', {})
    for index, name in enumerate(names):
        robot = robots[name]
        mark = ' <- กำลังแสดงเส้นทางที่เดิน' if name == trail_robot else ''
        line = '  %s %s: (%.2f, %.2f) %s' % (
            paint(ROBOT_STYLES[index % len(ROBOT_STYLES)], robot_number(name, names)),
            name, robot['x'], robot['y'], robot['state'])
        if name in assignments:
            line += ' งาน=%s' % (assignments[name],)
        if robot.get('waiting_for'):
            line += ' รอ=%s' % (robot['waiting_for'],)
        lines.append(line + mark)
    return '\n'.join(lines)
