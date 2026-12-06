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


def generate(seed, size=10, loops=7):
    """สร้างเขาวงกต ``size × size`` ที่มีวงอิสระ ``loops`` วง."""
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
    return Maze(size=size, edges=frozenset(edges), loop_edges=frozenset(loop_edges),
                start=start, goal=goal, seed=seed)
