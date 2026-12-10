"""สร้างเขาวงกตเส้นดำบนกริดแบบมีวง (ไม่ใช้ ROS เพื่อให้ทดสอบได้ด้วย pytest ล้วน).

เขาวงกตคือกราฟของช่องกริด ``size × size`` โดยแต่ละช่องคือจุดที่เส้นมาบรรจบกัน
(บนสนามจริงคือจุดตัดของเส้นดำ) และแต่ละ edge คือเส้นดำหนึ่งชิ้นระหว่างช่องที่ติดกัน

ขั้นตอน:
1. สร้างต้นไม้ครอบทุกช่องด้วย recursive backtracker (ระหว่างสองช่องมีทางเดียว)
2. ถ้าช่องเริ่มมีกิ่งเดียว เปิดทางเพิ่มให้เป็นทางแยก หุ่นจะได้แยกกันตั้งแต่ต้น
3. เปิดทางเพิ่มแบบสุ่มจนได้จำนวนวงที่ขอ โดยไม่ให้เกิดช่องเปิด 2×2
   (วงขนาด 1 ช่องมีทางแยก 4 จุดติดกัน แคบเกินไปสำหรับหุ่น)

seed เดียวกันให้ผลเดียวกันทุกครั้ง เพราะใช้ ``random.Random(seed)`` ตัวเดียวตลอด
และเรียงข้อมูลก่อนสุ่มทุกครั้ง
"""

from collections import deque
from dataclasses import dataclass
import random

Cell = tuple  # (col, row) โดย row 0 อยู่บนสุดของแผนที่ (+y)


@dataclass(frozen=True)
class Maze:
    size: int
    edges: frozenset        # frozenset ของ frozenset({cell_a, cell_b})
    loop_edges: frozenset   # edge ที่เปิดเพิ่มหลังสร้างต้นไม้ (เป็นส่วนหนึ่งของ edges)
    start: Cell             # ช่องที่เส้นนำเข้าจากกล่องเริ่มมาต่อ (คอลัมน์ 0)
    goal: Cell              # ช่องที่เส้นจอดของพื้นที่เป้าหมายต่อ (คอลัมน์สุดท้าย)
    seed: int
    goal2: Cell = None      # เป้าหมายที่สอง (แถวล่างสุด, เส้นจอดลงทิศใต้) หรือ None


def _grid_neighbours(size, cell):
    c, r = cell
    for dc, dr in ((1, 0), (0, 1), (-1, 0), (0, -1)):
        if 0 <= c + dc < size and 0 <= r + dr < size:
            yield (c + dc, r + dr)


def _edge(a, b):
    return frozenset((a, b))


def _squares_of(edge):
    """มุมซ้ายบนของช่อง 2×2 ที่ edge นี้เป็นด้านหนึ่ง."""
    (c1, r1), (c2, r2) = sorted(edge)
    if r1 == r2:  # แนวนอน: สี่เหลี่ยมด้านบนและด้านล่าง
        return ((c1, r1 - 1), (c1, r1))
    return ((c1 - 1, r1), (c1, r1))  # แนวตั้ง: สี่เหลี่ยมด้านซ้ายและด้านขวา


def _square_open(edges, size, corner):
    c, r = corner
    if not (0 <= c < size - 1 and 0 <= r < size - 1):
        return False
    a, b, d, e = (c, r), (c + 1, r), (c, r + 1), (c + 1, r + 1)
    return all(_edge(x, y) in edges for x, y in ((a, b), (d, e), (a, d), (b, e)))


def _creates_open_2x2(edges, size, edge):
    trial = edges | {edge}
    return any(_square_open(trial, size, corner) for corner in _squares_of(edge))


def neighbors(maze, cell):
    """ช่องที่ต่อกับ cell ด้วยเส้น เรียงลำดับแน่นอน."""
    return sorted(n for n in _grid_neighbours(maze.size, cell)
                  if _edge(cell, n) in maze.edges)


def degree(maze, cell):
    return len(neighbors(maze, cell))


def shortest_path_len(maze, a, b):
    """จำนวนชิ้นเส้นบนทางสั้นสุดจาก a ไป b หรือ -1 ถ้าไปไม่ถึง."""
    dist = {a: 0}
    queue = deque([a])
    while queue:
        cell = queue.popleft()
        if cell == b:
            return dist[cell]
        for n in neighbors(maze, cell):
            if n not in dist:
                dist[n] = dist[cell] + 1
                queue.append(n)
    return -1


def has_open_2x2(maze):
    return any(_square_open(maze.edges, maze.size, (c, r))
               for c in range(maze.size - 1) for r in range(maze.size - 1))


def loop_count(maze):
    """จำนวนวงอิสระ: edge ที่เกินจากต้นไม้ครอบทุกช่อง."""
    return len(maze.edges) - (maze.size * maze.size - 1)


def _pick_rows(rng, size):
    lo, hi = (2, size - 2) if size >= 6 else (0, size)
    start_row = rng.randrange(lo, hi)
    goal_rows = [r for r in range(size) if abs(r - start_row) >= 3]
    if not goal_rows:  # กริดเล็กมาก: ใช้แถวที่ไกลที่สุด
        far = max(abs(r - start_row) for r in range(size))
        goal_rows = [r for r in range(size) if abs(r - start_row) == far]
    return start_row, rng.choice(goal_rows)


def generate(seed, size=10, loops=7, goals=1):
    """สร้างเขาวงกต ``size × size`` ที่มีวงอิสระ ``loops`` วง.

    ``goals=2`` เพิ่มเป้าหมายที่สองที่แถวล่างสุด (สุ่มหลังขั้นอื่นทั้งหมด
    เขาวงกตของ seed เดิมจึงไม่เปลี่ยน) ห่างจากเป้าแรกและจุดเริ่มอย่างน้อย 3 ช่อง
    """
    if goals not in (1, 2):
        raise ValueError(f'goals must be 1 or 2: {goals!r}')
    rng = random.Random(seed)
    start_row, goal_row = _pick_rows(rng, size)
    start, goal = (0, start_row), (size - 1, goal_row)

    edges = set()
    visited = {start}
    stack = [start]
    while stack:
        cell = stack[-1]
        fresh = [n for n in _grid_neighbours(size, cell) if n not in visited]
        if not fresh:
            stack.pop()
            continue
        nxt = rng.choice(fresh)
        edges.add(_edge(cell, nxt))
        visited.add(nxt)
        stack.append(nxt)

    loop_edges = set()

    def try_open(candidates):
        for edge in candidates:
            if edge not in edges and not _creates_open_2x2(edges, size, edge):
                edges.add(edge)
                loop_edges.add(edge)
                return True
        return False

    start_degree = sum(_edge(start, n) in edges for n in _grid_neighbours(size, start))
    if start_degree < 2:
        options = sorted(sorted((start, n)) for n in _grid_neighbours(size, start))
        rng.shuffle(options)
        if not try_open([_edge(*pair) for pair in options]):
            raise ValueError('cannot make the start cell a junction')

    pairs = sorted(sorted((cell, n)) for c in range(size) for r in range(size)
                   for cell in [(c, r)] for n in _grid_neighbours(size, cell)
                   if cell < n)
    rng.shuffle(pairs)
    for pair in pairs:
        if len(loop_edges) >= loops:
            break
        try_open([_edge(*pair)])
    if len(loop_edges) < loops:
        raise ValueError(f'cannot open {loops} loops in a {size}x{size} maze '
                         'without an open 2x2 block')
    goal2 = None
    if goals == 2:
        bottom = size - 1
        columns = [c for c in range(1, size - 1)
                   if abs(c - goal[0]) + abs(bottom - goal[1]) >= 3
                   and abs(c - start[0]) + abs(bottom - start[1]) >= 3]
        if not columns:
            raise ValueError(f'no room for a second goal in a {size}x{size} maze')
        goal2 = (rng.choice(columns), bottom)
    return Maze(size=size, edges=frozenset(edges), loop_edges=frozenset(loop_edges),
                start=start, goal=goal, seed=seed, goal2=goal2)


def loop_quadrants(maze):
    """ส่วนของแผนที่ (เครื่องหมาย x, y ของกึ่งกลาง edge) ที่มีเส้นซึ่งทำให้เกิดวง.

    edge ที่กึ่งกลางอยู่บนแกนกลางพอดีไม่นับเข้าส่วนใด
    """
    found = set()
    for edge in maze.loop_edges:
        (ax, ay), (bx, by) = (cell_xy(maze, c) for c in edge)
        mx, my = round((ax + bx) / 2, 6), round((ay + by) / 2, 6)
        if mx and my:
            found.add((1 if mx > 0 else -1, 1 if my > 0 else -1))
    return found


def meets_criteria(maze, min_path):
    """ทางจากเริ่มถึงเป้าหมายยาวพอ และมีวงกระจายครบทั้ง 4 ส่วนของแผนที่.

    ถ้ามีเป้าที่สอง ทางถึงเป้านั้นต้องยาวอย่างน้อยครึ่งหนึ่งของ ``min_path`` ด้วย
    """
    second = (maze.goal2 is None
              or shortest_path_len(maze, maze.start, maze.goal2) >= min_path / 2)
    return (shortest_path_len(maze, maze.start, maze.goal) >= min_path
            and len(loop_quadrants(maze)) == 4 and second)


def pick_seed(size=10, loops=7, min_path=22, first=1, last=500, goals=1):
    """seed แรกในช่วง [first, last] ที่ผ่าน ``meets_criteria``."""
    for seed in range(first, last + 1):
        if meets_criteria(generate(seed, size, loops, goals), min_path):
            return seed
    raise ValueError(f'no seed in {first}..{last} meets the criteria')


# ---------------------------------------------------------------- แปลงเป็นไฟล์
SPACING = 0.4         # ระยะระหว่างจุดตัดของเส้น (ม.) เท่ากับ Map1
LINE_WIDTH = 0.025
LINE_LENGTH = SPACING + LINE_WIDTH  # ยาวเลยจุดตัดครึ่งความกว้างเส้น ให้มุมต่อกันสนิท
MAX_STEP_SIZE = 0.001  # ค่าเฉพาะซิม (ช่วง 1 Task 4 ทดลองค่าที่เร็วกว่า)
GROUND_SIZE = 8.0     # ครอบเขาวงกต (≤ 4.4 ม.) + กล่องเริ่ม + พื้นที่เป้าหมาย (ยาว 1.4 ม. ต่อข้าง)
WALL_OFFSET = 0.015   # กำแพงทางตันอยู่เลยจุดปลายเส้นเท่านี้ (เหมือน Map1)
WALL_LONG, WALL_THIN, WALL_HEIGHT = 0.220, 0.030, 0.150
# กล่องเริ่มและพื้นที่เป้าหมายจุหุ่นได้ 5 ตัวเรียงแถว (หุ่นยาว ~0.16 ม. + ช่องว่าง 0.10 ม.)
# กล่องเริ่ม: จาก 1.40 ม. ถึง 0.10 ม. ก่อนจุดเริ่ม
# เส้นนำเข้าวิ่งตลอดกล่องจนถึงจุดเริ่ม
START_PLATE = (1.30, 0.30)
START_PLATE_X = -0.75
LEAD_LENGTH = 1.42
LEAD_X = -0.69
# พื้นที่เป้าหมาย: จาก 0.10 ม. ถึง 1.45 ม. เลยจุดเป้าหมาย, เส้นจอดเริ่มที่จุดเป้าหมายจนเกือบสุดแผ่น
GOAL_PLATE = (1.35, 0.30)
GOAL_PLATE_X = 0.775
PARK_LENGTH = 1.42
PARK_X = 0.70
BLUE = '0.02 0.27 0.90 1'
RED = '0.90 0.05 0.05 1'
BLACK = '0 0 0 1'
WALL_GREY = '0.35 0.38 0.42 1'


def cell_xy(maze, cell):
    """ตำแหน่งจุดตัดของช่องในโลก Gazebo (กลางเขาวงกตอยู่ที่ 0, 0)."""
    half = SPACING * (maze.size - 1) / 2
    return (-half + SPACING * cell[0], half - SPACING * cell[1])


def dead_ends(maze):
    """ช่องที่มีเส้นเดียว ยกเว้นช่องเริ่ม/เป้าหมาย (มีเส้นนำเข้า/เส้นจอดต่ออยู่)."""
    return sorted(cell for c in range(maze.size) for r in range(maze.size)
                  for cell in [(c, r)]
                  if degree(maze, cell) == 1
                  and cell not in (maze.start, maze.goal, maze.goal2))


def shortest_path(maze, a, b):
    """ลำดับช่องบนทางสั้นสุดจาก a ไป b (ว่างถ้าไปไม่ถึง)."""
    came = {a: None}
    queue = deque([a])
    while queue:
        cell = queue.popleft()
        if cell == b:
            path = []
            while cell is not None:
                path.append(cell)
                cell = came[cell]
            return path[::-1]
        for n in neighbors(maze, cell):
            if n not in came:
                came[n] = cell
                queue.append(n)
    return []


def _f(value):
    return format(round(value, 3) + 0.0, '.3f')  # + 0.0 ตัด -0.000


def _sorted_edges(maze):
    return [tuple(sorted(edge)) for edge in sorted(tuple(sorted(e)) for e in maze.edges)]


def _box_visual(name, x, y, z, sx, sy, sz, color):
    return (f'        <visual name="{name}"><pose>{_f(x)} {_f(y)} {z} 0 0 0</pose>'
            f'<geometry><box><size>{_f(sx)} {_f(sy)} {sz}</size></box></geometry>'
            f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse>'
            f'</material></visual>')


def header_comment(maze, walls=True):
    # XML ห้ามมี "--" ใน comment จึงไม่เขียนเป็นรูป --seed
    loops = len(maze.loop_edges)
    goals = ' goals=2' if maze.goal2 is not None else ''
    return (f'<!-- generated by generate_maze_world.py seed={maze.seed} '
            f'size={maze.size} loops={loops} walls={"yes" if walls else "no"}{goals} -->')


def to_sdf(maze, world_name, walls=True):
    """เขียนเขาวงกตเป็น world ของ Gazebo Fortress (แบบเดียวกับ Map1 เดิม)."""
    step_ms = round(MAX_STEP_SIZE * 1000)
    out = [
        '<?xml version="1.0" ?>',
        header_comment(maze, walls),
        '<sdf version="1.6">',
        f'  <world name="{world_name}">',
        '    <plugin filename="libignition-gazebo-physics-system.so"',
        '            name="ignition::gazebo::systems::Physics"/>',
        '    <plugin filename="libignition-gazebo-user-commands-system.so"',
        '            name="ignition::gazebo::systems::UserCommands"/>',
        '    <plugin filename="libignition-gazebo-scene-broadcaster-system.so"',
        '            name="ignition::gazebo::systems::SceneBroadcaster"/>',
        '    <plugin filename="libignition-gazebo-sensors-system.so"',
        '            name="ignition::gazebo::systems::Sensors">',
        '      <render_engine>ogre2</render_engine>',
        '    </plugin>',
        '    <scene>',
        '      <shadows>false</shadows>',
        '    </scene>',
        '',
        f'    <physics name="{step_ms}ms" type="ode">',
        f'      <max_step_size>{MAX_STEP_SIZE}</max_step_size>',
        '      <real_time_factor>1.0</real_time_factor>',
        '    </physics>',
        '    <light type="directional" name="sun">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 10 0 0 0</pose>',
        '      <diffuse>1.0 1.0 1.0 1</diffuse>',
        '      <specular>0.5 0.5 0.5 1</specular>',
        '      <direction>-0.5 0.2 -0.9</direction>',
        '    </light>',
        '',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        '      <link name="link">',
        '        <collision name="collision"><geometry><plane><normal>0 0 1</normal>'
        f'<size>{GROUND_SIZE} {GROUND_SIZE}</size></plane></geometry></collision>',
        '        <visual name="visual">',
        '          <geometry><plane><normal>0 0 1</normal>'
        f'<size>{GROUND_SIZE} {GROUND_SIZE}</size></plane></geometry>',
        '          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '',
        f'    <!-- เส้นดำ {len(maze.edges)} ชิ้น กว้าง {LINE_WIDTH} ม. ช่องกริด {SPACING} ม. -->',
        '    <model name="maze_lines">',
        '      <static>true</static>',
        '      <link name="lines_link">',
    ]
    for k, (a, b) in enumerate(_sorted_edges(maze), start=1):
        (ax, ay), (bx, by) = cell_xy(maze, a), cell_xy(maze, b)
        horizontal = a[1] == b[1]
        sx, sy = (LINE_LENGTH, LINE_WIDTH) if horizontal else (LINE_WIDTH, LINE_LENGTH)
        out.append(_box_visual(f'ln{k}', (ax + bx) / 2, (ay + by) / 2, 0.002,
                               sx, sy, 0.001, BLACK))
    sx, sy = cell_xy(maze, maze.start)
    gx, gy = cell_xy(maze, maze.goal)
    out += [
        '',
        '        <!-- จุดเริ่มต้น (สีฟ้า) และเป้าหมาย (สีแดง) จุหุ่นได้ 5 ตัว -->',
        _box_visual('start_plate', sx + START_PLATE_X, sy, 0.0035, *START_PLATE, 0.001, BLUE),
        _box_visual('goal_plate', gx + GOAL_PLATE_X, gy, 0.0035, *GOAL_PLATE, 0.001, RED),
        _box_visual('start_lead_in', sx + LEAD_X, sy, 0.0045,
                    LEAD_LENGTH, LINE_WIDTH, 0.001, BLACK),
        _box_visual('goal_parking_line', gx + PARK_X, gy, 0.0045,
                    PARK_LENGTH, LINE_WIDTH, 0.001, BLACK),
    ]
    if maze.goal2 is not None:  # เป้าที่สองอยู่แถวล่างสุด พื้นที่เป้าหมายยื่นลงทิศใต้
        hx, hy = cell_xy(maze, maze.goal2)
        out += [
            _box_visual('goal_plate_2', hx, hy - GOAL_PLATE_X, 0.0035,
                        GOAL_PLATE[1], GOAL_PLATE[0], 0.001, RED),
            _box_visual('goal_parking_line_2', hx, hy - PARK_X, 0.0045,
                        LINE_WIDTH, PARK_LENGTH, 0.001, BLACK),
        ]
    out += ['      </link>', '    </model>']
    if walls:
        out += ['',
                '    <!-- กำแพงตรงทางตัน: ให้อัลตราโซนิกเห็นทางตันได้ก่อนเส้นหมด -->',
                '    <model name="maze_deadend_walls">',
                '      <static>true</static>',
                '      <link name="walls_link">']
        for k, cell in enumerate(dead_ends(maze), start=1):
            (other,) = neighbors(maze, cell)
            cx, cy = cell_xy(maze, cell)
            ox, oy = cell_xy(maze, other)
            ux, uy = (cx - ox) / SPACING, (cy - oy) / SPACING
            x, y = cx + WALL_OFFSET * ux, cy + WALL_OFFSET * uy
            wx, wy = (WALL_THIN, WALL_LONG) if ux else (WALL_LONG, WALL_THIN)
            geometry = (f'<pose>{_f(x)} {_f(y)} {_f(WALL_HEIGHT / 2)} 0 0 0</pose>'
                        f'<geometry><box><size>{_f(wx)} {_f(wy)} {_f(WALL_HEIGHT)}</size>'
                        '</box></geometry>')
            out.append(f'        <collision name="wall_de_{k}_col">{geometry}</collision>')
            out.append(f'        <visual name="wall_de_{k}_vis">{geometry}'
                       f'<material><ambient>{WALL_GREY}</ambient>'
                       f'<diffuse>{WALL_GREY}</diffuse></material></visual>')
        out += ['      </link>', '    </model>']
    out += ['  </world>', '</sdf>', '']
    return '\n'.join(out)


def to_svg(maze, px_per_m=150):
    """รูปเฉลย: เส้นดำ, เส้นที่ทำให้เกิดวงสีส้ม, ทางสั้นสุดสีเขียว, กำแพงสีเทา."""
    half = SPACING * (maze.size - 1) / 2
    margin = 1.6  # กล่องเริ่ม/พื้นที่เป้าหมายยื่นออกนอกเขาวงกต 1.45 ม.
    width = 2 * (half + margin)

    def p(x, y):
        return _f((x + half + margin) * px_per_m), _f((half + margin - y) * px_per_m)

    def line(a, b, color, w):
        (x1, y1), (x2, y2) = p(*a), p(*b)
        return (f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" '
                f'stroke-width="{w}" stroke-linecap="square"/>')

    def rect(cx, cy, w, h, color):
        x, y = p(cx - w / 2, cy + h / 2)
        return (f'<rect x="{x}" y="{y}" width="{_f(w * px_per_m)}" '
                f'height="{_f(h * px_per_m)}" fill="{color}"/>')

    size_px = _f(width * px_per_m)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{size_px}" height="{size_px}" '
           f'viewBox="0 0 {size_px} {size_px}">',
           f'<rect width="{size_px}" height="{size_px}" fill="white"/>']
    sx, sy = cell_xy(maze, maze.start)
    gx, gy = cell_xy(maze, maze.goal)
    out.append(rect(sx + START_PLATE_X, sy, *START_PLATE, '#0545e6'))
    out.append(rect(gx + GOAL_PLATE_X, gy, *GOAL_PLATE, '#e60d0d'))
    if maze.goal2 is not None:
        hx, hy = cell_xy(maze, maze.goal2)
        out.append(rect(hx, hy - GOAL_PLATE_X, GOAL_PLATE[1], GOAL_PLATE[0], '#e60d0d'))
    path = shortest_path(maze, maze.start, maze.goal)
    for a, b in zip(path, path[1:]):
        out.append(line(cell_xy(maze, a), cell_xy(maze, b), '#7ee0a0', 14))
    if maze.goal2 is not None:
        path2 = shortest_path(maze, maze.start, maze.goal2)
        for a, b in zip(path2, path2[1:]):
            out.append(line(cell_xy(maze, a), cell_xy(maze, b), '#9ec8ff', 10))
    for a, b in _sorted_edges(maze):
        color = '#f08c00' if frozenset((a, b)) in maze.loop_edges else 'black'
        out.append(line(cell_xy(maze, a), cell_xy(maze, b), color, 4))
    out.append(line((sx + LEAD_X - LEAD_LENGTH / 2, sy), (sx, sy), 'black', 4))
    out.append(line((gx, gy), (gx + PARK_X + PARK_LENGTH / 2, gy), 'black', 4))
    if maze.goal2 is not None:
        out.append(line((hx, hy), (hx, hy - PARK_X - PARK_LENGTH / 2), 'black', 4))
    for cell in dead_ends(maze):
        (other,) = neighbors(maze, cell)
        cx, cy = cell_xy(maze, cell)
        ox, oy = cell_xy(maze, other)
        ux, uy = (cx - ox) / SPACING, (cy - oy) / SPACING
        wx, wy = (WALL_THIN, WALL_LONG) if ux else (WALL_LONG, WALL_THIN)
        out.append(rect(cx + WALL_OFFSET * ux, cy + WALL_OFFSET * uy, wx, wy, '#5a616b'))
    out.append(f'<text x="10" y="24" font-size="18" font-family="sans-serif">'
               f'seed {maze.seed} · {maze.size}x{maze.size} · loops {len(maze.loop_edges)} · '
               f'shortest {len(path) - 1} segments · green = shortest path, '
               f'orange = loop edges</text>')
    out.append('</svg>')
    return '\n'.join(out) + '\n'
