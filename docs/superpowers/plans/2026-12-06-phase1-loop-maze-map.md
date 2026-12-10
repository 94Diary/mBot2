# ช่วง 1: ตัวสร้างเขาวงกตแบบมีวง + แผนที่ MapLoop1 — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** สร้างสคริปต์ที่สร้างเขาวงกตเส้นดำแบบมีวงเป็นไฟล์ `.sdf` แล้วใช้สคริปต์นั้นสร้างแผนที่ `MapLoop1` (10×10) ที่ launch หลายหุ่นเปิดได้ พร้อมวัด baseline เป็น sim time

**Architecture:** โมดูล Python ล้วน `maze_gen.py` (ไม่ import ROS) สร้างกราฟเขาวงกตบนกริด
แล้วแปลงเป็น SDF/SVG; CLI `generate_maze_world.py` เรียกใช้ ทั้งสองอยู่ใน
`mbot2_description/scripts/` (เครื่องมือคนพัฒนา ไม่ install) แผนที่ที่ได้เป็นไฟล์ปกติใน
`worlds/` ที่ `world_profiles.py` รู้จัก

**Tech Stack:** Python 3.10 stdlib (random, dataclasses, xml.etree), pytest, ROS 2 Humble, Gazebo Fortress

**Spec:** `docs/superpowers/specs/2026-12-06-fast-swarm-loop-maze-design.md` (ช่วง 1)

## ผลการทำ (2026-12-06)

ทำครบทุก Task แล้ว commit `165efcc`, `2c1e5e6`, `1bfe6c0`, `8eb5cda`, `d3a774e`, `a06c9ca` ที่ต่างจากแผน:
- หัวไฟล์ SDF ใช้รูป `seed=12 size=10 loops=7 walls=yes` แทน `--seed ...` เพราะ XML ห้ามมี `--` ใน comment
- Task 4 Step 3 ใช้หุ่น 3 ตัวแทน 1 ตัว เพราะหุ่นตัวเดียวค้างตั้งแต่วินาทีที่ 69 จึงเทียบค่าฟิสิกส์ไม่ได้
  ผลคือ**คง `max_step_size = 0.001`** (รายละเอียดใน `mbot2_control/MULTI_ROBOT.md`)
- รอบวัดผลแรกมี Gazebo จากรอบก่อนค้างรันซ้อนอยู่ ผลรอบนั้นทิ้งแล้วรันใหม่
- ตัวตรวจอิสระขอให้เพิ่ม: ตรรกะสรุปผลย้ายไปที่ `scripts/team_stats.py` (มีเทสต์), `record_team.py OUT.jsonl ROBOT_COUNT`,
  ตัวชี้วัด "หุ่นว่างเกิน 10 วินาที", เทสต์ทิศของเส้น/กำแพง และระยะเส้นนำเข้า
- จุดวางหุ่นของ MapLoop1 commit แยก (`a06c9ca`) เฉพาะส่วนของ MapLoop1 ส่วนงานเก่าที่ยังไม่ commit
  ใน `world_profiles.py` ยังอยู่ใน working tree
- `toRealbot.md`, `CLAUDE.md`, `MULTI_ROBOT.md` แก้แล้วแต่ยังไม่ commit เพราะมีงานเก่าปนอยู่

## Global Constraints

- ช่องกริด 0.4 ม., เส้นกว้าง 0.025 ม., ชิ้นเส้นยาว 0.425 ม. (เหมือน Map1)
- กริด 10×10, วง 6–8 จุด (ใช้ 7), ห้ามมีช่องเปิด 2×2
- กล่องเริ่มสีฟ้า 0.80×0.30 ม. สี `0.02 0.27 0.90 1`, พื้นที่เป้าหมายสีแดง 0.90×0.30 ม. สี `0.90 0.05 0.05 1`
  รูปแบบเดียวกับ Map1 (`start_plate`, `start_lead_in`, `goal_plate`, `goal_parking_line`)
- กล่องเริ่มต่อเข้าทางแยกภายใน 1 ช่อง (โหนดแรกต้องมีกิ่งในเขาวงกต ≥ 2)
- กำแพงทางตันแบบ Map1: 0.22×0.03×0.15 ม. ห่างจากโหนดปลาย 0.015 ม.
- ชื่อแผนที่ `MapLoop1`; ห้ามแตะ Map1, Map1_Walled, Map2, seed7
- ห้าม import rclpy ใน `maze_gen.py`
- ทุกงานจด `toRealbot.md` (ต้องรู้ / ต้องแก้แน่ๆ)
- รันซิมด้วย `ROS_DOMAIN_ID=37` เสมอ; วัดเวลาเป็น sim time จาก `/clock`

## Review Focus

- seed เดียวกันต้องได้ไฟล์เดิมทุกไบต์ (ทีมจะ diff แผนที่ใน PR) → `test_same_seed_same_sdf` ใน Task 1
- โหนดเริ่ม/เป้าหมายที่มีกิ่งเดียวในเขาวงกต ต้องไม่ถูกวางกำแพงทางตัน (มีเส้นนำเข้า/เส้นจอดต่ออยู่) → `test_no_wall_on_start_or_goal` ใน Task 2
- ทุกช่องต้องไปถึงได้จากจุดเริ่ม (ไม่มีเกาะ) แม้หลังเปิดวง → `test_all_cells_connected` ใน Task 1
- จุดวางหุ่น 5 ตัวต้องอยู่บนพื้น (ground plane ครอบคลุม) และอยู่บนเส้นนำเข้า → `test_maploop1_spawns_on_lead_in` ใน Task 3
- ขอจำนวนวงมากเกินกว่าที่จะเปิดได้โดยไม่เกิด 2×2 ต้องแจ้ง error ชัด ไม่วนไม่จบ → `test_too_many_loops_raises` ใน Task 1

---

### Task 1: แกนสร้างเขาวงกต (`maze_gen.py`)

**Files:**
- Create: `mbot2_description/scripts/maze_gen.py`
- Test: `mbot2_description/test/test_maze_gen.py`

**Interfaces:**
- Produces:
  - `Cell = tuple[int, int]` (col, row) โดย row 0 อยู่บนสุด (+y)
  - `@dataclass(frozen=True) class Maze: size: int; edges: frozenset[frozenset[Cell]]; loop_edges: frozenset[frozenset[Cell]]; start: Cell; goal: Cell; seed: int`
  - `generate(seed: int, size: int = 10, loops: int = 7) -> Maze`
  - `neighbors(maze: Maze, cell: Cell) -> list[Cell]` (เรียงแน่นอน)
  - `degree(maze: Maze, cell: Cell) -> int`
  - `shortest_path_len(maze: Maze, a: Cell, b: Cell) -> int` (จำนวนชิ้นเส้น, BFS)
  - `has_open_2x2(maze: Maze) -> bool`
  - `loop_count(maze: Maze) -> int` = `len(edges) - (size*size - 1)`

- [ ] **Step 1: เขียนเทสต์ที่ล้ม**

```python
# test_maze_gen.py: sys.path.insert ไปที่ ../scripts แบบ test_world_profiles.py
def test_tree_plus_loops():
    m = maze_gen.generate(seed=3, size=10, loops=7)
    assert len(m.edges) == 99 + 7 and loop_count(m) == 7 and len(m.loop_edges) == 7

def test_all_cells_connected():
    m = maze_gen.generate(seed=3)
    assert all(shortest_path_len(m, m.start, (c, r)) >= 0 for c in range(10) for r in range(10))

def test_no_open_2x2():
    for seed in range(20):
        assert not has_open_2x2(maze_gen.generate(seed=seed))

def test_start_is_junction():
    for seed in range(20):
        m = maze_gen.generate(seed=seed)
        assert degree(m, m.start) >= 2 and m.start[0] == 0 and m.goal[0] == 9

def test_same_seed_same_maze():
    assert maze_gen.generate(seed=5) == maze_gen.generate(seed=5)
    assert maze_gen.generate(seed=5) != maze_gen.generate(seed=6)

def test_too_many_loops_raises():
    with pytest.raises(ValueError, match='loops'):
        maze_gen.generate(seed=1, size=4, loops=50)
```

`shortest_path_len` คืน -1 เมื่อไปไม่ถึง (เทสต์ connected จึงเช็ค `>= 0`)

- [ ] **Step 2: รันให้เห็นว่าล้ม**

Run: `cd ~/claude_check_ws/src/mbot2_description && python3 -m pytest test/test_maze_gen.py -q`
Expected: FAIL `ModuleNotFoundError: maze_gen`

- [ ] **Step 3: เขียน `maze_gen.py`**

- ต้นไม้: recursive backtracker แบบวนลูป (ไม่ใช้ recursion) ด้วย `random.Random(seed)`
  เริ่มที่ `start`; ลำดับเพื่อนบ้านสุ่มจาก rng ตัวเดียวกัน เพื่อให้ seed เดิมได้ผลเดิม
- start = `(0, rng.randrange(2, size-2))`, goal = `(size-1, r)` โดย `abs(r - start_row) >= 3`
  สุ่มจาก rng ก่อนสร้างต้นไม้
- ถ้า `degree(start) < 2` หลังสร้างต้นไม้: เปิดทางจาก start ไปเพื่อนบ้านที่ยังไม่ต่อกัน
  (ทางนี้นับเป็น loop edge ตัวแรก)
- เปิดวง: สุ่มสลับลำดับคู่ช่องติดกันที่ยังไม่ต่อกันทั้งหมด แล้วเพิ่มทีละคู่ถ้าไม่ทำให้เกิด 2×2
  จนครบ `loops`; ถ้าหมดคู่แล้วยังไม่ครบ → `ValueError(f'cannot open {loops} loops ...')`

- [ ] **Step 4: รันให้ผ่าน**

Run: `python3 -m pytest test/test_maze_gen.py -q`
Expected: 6 passed

- [ ] **Step 5: Commit**

```bash
git add mbot2_description/scripts/maze_gen.py mbot2_description/test/test_maze_gen.py
git commit -m "feat: add loop maze generator core"
```

---

### Task 2: แปลงเป็น SDF + SVG และ CLI

**Files:**
- Modify: `mbot2_description/scripts/maze_gen.py` (เพิ่มฟังก์ชันแปลง)
- Create: `mbot2_description/scripts/generate_maze_world.py`
- Test: `mbot2_description/test/test_maze_gen.py`

**Interfaces:**
- Consumes: `Maze`, `generate`, `degree`, `neighbors` จาก Task 1
- Produces:
  - `SPACING = 0.4`
  - `cell_xy(maze: Maze, cell: Cell) -> tuple[float, float]` = `(-0.2*(size-1) + 0.4*c, 0.2*(size-1) - 0.4*r)` (กลางแผนที่อยู่ที่ 0,0)
  - `dead_ends(maze: Maze) -> list[Cell]` = ช่องที่ degree 1 ยกเว้น start/goal
  - `to_sdf(maze: Maze, world_name: str, walls: bool = True) -> str`
  - `to_svg(maze: Maze) -> str` (รูปเฉลย: เส้นทั้งหมด, เส้นทางสั้นสุดสีเขียว, loop edges สีส้ม)
  - CLI: `python3 generate_maze_world.py --seed N [--size 10] [--loops 7] --name MapLoop1 --out DIR`
    เขียน `DIR/<name>.sdf` และ `DIR/<name>_answer.svg`

- [ ] **Step 1: เขียนเทสต์ที่ล้ม**

```python
def test_sdf_lines_match_edges():
    m = maze_gen.generate(seed=3)
    world = ET.fromstring(to_sdf(m, 'X')).find('world')
    assert world.get('name') == 'X'
    lines = [v for v in world.iter('visual') if v.get('name').startswith('ln')]
    assert len(lines) == len(m.edges)

def test_start_and_goal_plates():
    m = maze_gen.generate(seed=3)
    root = ET.fromstring(to_sdf(m, 'X'))
    sx, sy = cell_xy(m, m.start); gx, gy = cell_xy(m, m.goal)
    assert pose_of(root, 'start_plate')[:2] == pytest.approx((sx - 0.5, sy))
    assert pose_of(root, 'goal_plate')[:2] == pytest.approx((gx + 0.55, gy))
    assert pose_of(root, 'start_lead_in')[:2] == pytest.approx((sx - 0.44, sy))
    assert pose_of(root, 'goal_parking_line')[:2] == pytest.approx((gx + 0.44, gy))

def test_one_wall_per_dead_end():
    m = maze_gen.generate(seed=3)
    root = ET.fromstring(to_sdf(m, 'X'))
    assert len([c for c in root.iter('collision') if c.get('name').startswith('wall_de_')]) == len(dead_ends(m))

def test_no_wall_on_start_or_goal():
    for seed in range(20):
        m = maze_gen.generate(seed=seed)
        assert m.start not in dead_ends(m) and m.goal not in dead_ends(m)

def test_same_seed_same_sdf():
    assert to_sdf(maze_gen.generate(seed=4), 'X') == to_sdf(maze_gen.generate(seed=4), 'X')

def test_sdf_header_records_seed():
    # XML ห้ามมี "--" ใน comment จึงใช้รูป key=value
    assert '<!-- generated by generate_maze_world.py seed=4 size=10 loops=7 walls=yes -->' in to_sdf(maze_gen.generate(seed=4), 'X')
```

`pose_of(root, name)` เป็น helper ในไฟล์เทสต์ อ่าน `<pose>` ของ visual ชื่อนั้นเป็น tuple ของ float

- [ ] **Step 2: รันให้เห็นว่าล้ม**

Run: `python3 -m pytest test/test_maze_gen.py -q`
Expected: FAIL `AttributeError: ... to_sdf`

- [ ] **Step 3: เขียนตัวแปลงและ CLI**

- โครง SDF: plugin, scene, light, ground_plane เหมือนหัวไฟล์ `worlds/Map1.sdf` บรรทัด 1–38
  ยกเว้น ground plane เป็น 8.0×8.0 และ `<physics>` ใช้ค่าคงที่ `MAX_STEP_SIZE = 0.001` ไว้ก่อน
  (Task 4 เป็นคนตัดสินว่าเปลี่ยนได้ไหม)
- ชิ้นเส้น: model `maze_lines` link `lines_link`, visual `ln1..lnN` เรียงตาม `sorted` ของ edge
  เพื่อให้ไฟล์คงที่, ขนาด `0.425 0.025 0.001` (แนวนอน) หรือ `0.025 0.425 0.001` (แนวตั้ง),
  z = 0.002, ตัวเลขพิมพ์ทศนิยม 3 ตำแหน่ง
- กำแพง: model `maze_deadend_walls` คู่ `wall_de_K_col` / `wall_de_K_vis` วางเลยโหนดปลาย 0.015 ม.
  ไปทางตรงข้ามกับกิ่ง ตั้งฉากกับกิ่ง, z = 0.075, สี `0.35 0.38 0.42 1`
- `generate_maze_world.py`: argparse → `generate` → เขียนไฟล์ทั้งสอง พิมพ์ seed, start, goal,
  `shortest_path_len(start, goal)`, `loop_count`

- [ ] **Step 4: รันให้ผ่าน**

Run: `python3 -m pytest test/test_maze_gen.py -q`
Expected: 12 passed

- [ ] **Step 5: Commit**

```bash
git add mbot2_description/scripts/ mbot2_description/test/test_maze_gen.py
git commit -m "feat: export loop mazes to Gazebo SDF and SVG answer"
```

---

### Task 3: สร้าง MapLoop1 และลงทะเบียนใน world_profiles

**Files:**
- Create: `mbot2_description/worlds/MapLoop1.sdf`, `mbot2_description/worlds/MapLoop1_answer.svg`
- Modify: `mbot2_description/scripts/generate_maze_world.py` (เพิ่ม `--pick`)
- Modify: `mbot2_description/launch/world_profiles.py` (เพิ่ม `_LOOP10_SPAWNS` และ entry `MapLoop1`)
- Test: `mbot2_description/test/test_world_profiles.py`, `mbot2_description/test/test_maze_gen.py`

**Interfaces:**
- Consumes: ทุกอย่างจาก Task 1–2
- Produces: แผนที่ `MapLoop1` ที่ `ros2 launch mbot2_description two_mbot2.launch.py world:=MapLoop1` เปิดได้

- [ ] **Step 1: เพิ่ม `--pick` และเลือก seed**

`--pick` ไล่ seed 1–500 แล้วพิมพ์ seed แรกที่ผ่านเกณฑ์ทั้งหมด:
`shortest_path_len(start, goal) >= 22` และ loop edges อยู่ครบทั้ง 4 ส่วนของแผนที่
(แบ่งด้วยแกนกลาง ใช้จุดกึ่งกลางของ edge)

Run: `cd ~/claude_check_ws/src/mbot2_description && python3 scripts/generate_maze_world.py --pick --size 10 --loops 7`
แล้ว `python3 scripts/generate_maze_world.py --seed <ที่ได้> --name MapLoop1 --out worlds`
Expected: ได้ไฟล์ 2 ไฟล์; เปิด SVG ดูว่าไม่คล้าย Map1 (จุดเริ่มไม่ได้อยู่มุมบนซ้าย)

- [ ] **Step 2: เขียนเทสต์ที่ล้ม**

```python
# test_world_profiles.py
def test_maploop1_spawns_on_lead_in():
    world = world_profiles.resolve(WORLDS, 'MapLoop1')
    assert world['gz_name'] == 'MapLoop1'
    lead = pose_of_visual(world['file'], 'start_lead_in')  # x, y
    for name, x, y, yaw in world['spawns']:
        assert y == pytest.approx(lead[1]) and lead[0] - 0.46 - 2.0 <= x <= lead[0] + 0.46 and yaw == 0.0
        assert abs(x) <= 4.0 and abs(y) <= 4.0   # on the 8 m ground plane
```
และเพิ่ม `'MapLoop1'` ในรายชื่อของ `test_up_to_five_robots_per_map`

```python
# test_maze_gen.py: ไฟล์ที่ commit ต้องสร้างซ้ำได้จาก seed ที่จดไว้ในหัวไฟล์
def test_maploop1_matches_generator():
    text = open(WORLDS / 'MapLoop1.sdf').read()
    seed, size, loops = parse_header(text)
    assert to_sdf(maze_gen.generate(seed, size, loops), 'MapLoop1') == text
```

- [ ] **Step 3: รันให้เห็นว่าล้ม**

Run: `python3 -m pytest test/ -q`
Expected: FAIL ที่ `test_maploop1_spawns_on_lead_in` (ยังไม่มี entry ใน profile)

- [ ] **Step 4: เพิ่ม entry ใน `world_profiles.py`**

`_LOOP10_SPAWNS`: mbot1 อยู่ที่ `x = start_node_x - 0.25` แล้วตัวถัดไปถอยไปทีละ 0.25 ม.
(5 ตัว: −0.25 ถึง −1.25 จากโหนดเริ่ม), `y = start_node_y`, yaw 0.0 ใช้ค่าที่ CLI พิมพ์ออกมา
และเขียนเป็นตัวเลขตายตัว (แบบเดียวกับ `_MAP1_SPAWNS`) พร้อมคอมเมนต์อ้าง seed
`junction_match_radius`: 0.2 (ช่องกริดเท่า Map1)

- [ ] **Step 5: รันให้ผ่าน**

Run: `python3 -m pytest test/ -q`
Expected: เทสต์ทั้งหมดใน `mbot2_description/test` ผ่าน

- [ ] **Step 6: Commit**

```bash
git add mbot2_description/worlds/MapLoop1.sdf mbot2_description/worlds/MapLoop1_answer.svg \
        mbot2_description/scripts/generate_maze_world.py mbot2_description/launch/world_profiles.py \
        mbot2_description/test/
git commit -m "feat: add MapLoop1 10x10 loop maze world"
```

---

### Task 4: ทดลองในซิม, ค่าฟิสิกส์ และ baseline เป็น sim time

**Files:**
- Create: `mbot2_description/scripts/record_team.py` (บันทึก topic ทีมพร้อม sim time)
- Modify: `mbot2_description/scripts/maze_gen.py` (`MAX_STEP_SIZE` ถ้าผลทดลองผ่าน) และสร้าง `MapLoop1.sdf` ใหม่
- Modify: `toRealbot.md`, `CLAUDE.md`, `mbot2_control/MULTI_ROBOT.md`

**Interfaces:**
- Consumes: `MapLoop1` จาก Task 3
- Produces: `record_team.py OUT.jsonl` ที่เขียนบรรทัด JSON `{"sim_t": float, "wall_t": float, "topic": ..., "data": ...}`
  และเมื่อหยุด (SIGINT) พิมพ์สรุป: sim time ที่หุ่นแต่ละตัวเข้า `GOAL_REACHED`, RTF เฉลี่ย
  (sim_t / wall_t), จำนวนครั้งที่เข้า `JUNCTION_SCAN` ต่อหุ่น; ช่วงต่อไปใช้ตัวนี้วัดผลทุกครั้ง

- [ ] **Step 1: เขียน `record_team.py`**

ต่อยอดจาก recorder เดิม (QoS RELIABLE + TRANSIENT_LOCAL สำหรับ state/decision),
ตั้ง `use_sim_time=True` แล้วอ่านเวลาจาก `self.get_clock()`; เก็บ state ทุก 1 วินาทีของ sim time
นับ `JUNCTION_SCAN` จากการเปลี่ยน state ใน snapshot (อาจนับพลาดถ้าสแกนสั้นกว่า 0.5 วินาที
ให้เขียนข้อจำกัดนี้ในคอมเมนต์หัวไฟล์)

- [ ] **Step 2: smoke run 1 ตัว (โค้ดหุ่นเดิม)**

Run (WSL): sync ด้วย rsync แบบ `rebuild_test.sh` → build →
`ROS_DOMAIN_ID=37 ros2 launch mbot2_description two_mbot2.launch.py world:=MapLoop1 robot_count:=1 headless:=true`
พร้อม `record_team.py` 10 นาทีนาฬิกาจริง
Expected: ไม่มี SDF error, ไม่มี `WARN: Failed to create a bridge`, mbot1 ออกจากกล่องฟ้าและ
log `ออกจากจุดเริ่มสีฟ้าและพบเส้นดำแล้ว`, รายงาน NODE แรกเป็นทางแยก (ไม่ใช่มุม)

- [ ] **Step 3: ทดลอง `max_step_size`**

สร้างแผนที่ด้วย `MAX_STEP_SIZE = 0.002` แล้วรัน 1 ตัวซ้ำ 10 นาที เทียบกับ Step 2:
RTF, จำนวน `LINE_LOST`, จำนวน "เลี้ยวแล้วจับเส้นไม่ได้"
เกณฑ์: RTF ดีขึ้น และ LINE_LOST ไม่มากกว่าเดิม → ใช้ 0.002 · ไม่อย่างนั้น → คง 0.001
(ถ้าเปลี่ยน ให้สร้าง `MapLoop1.sdf` ใหม่จาก seed เดิม และ `test_maploop1_matches_generator` ต้องยังผ่าน)

- [ ] **Step 4: baseline 3 ตัว (โค้ดหุ่นเดิม)**

Run: 3 ตัว 30 นาทีนาฬิกาจริง บันทึกด้วย `record_team.py` ไปที่ `~/claude_check_ws/run_loop1_base3/`
Expected: ได้สรุปตัวเลข (ถึงเป้าหรือไม่, sim time, RTF, จำนวนสแกน) ใช้เป็นเส้นฐานของช่วง 2–5
โค้ดเดิมคิดว่าเขาวงกตเป็นต้นไม้ จะล้มเพราะวงก็ได้ ให้จดว่าล้มที่ไหน ไม่ต้องแก้ในช่วงนี้

- [ ] **Step 5: อัปเดตเอกสาร**

- `toRealbot.md` "ต้องรู้": ขนาดสนามจริงของ MapLoop1 (ประมาณ 3.6×3.6 ม. + พื้นที่เริ่ม/เป้าหมาย),
  วิธีพิมพ์/ติดเทปตามรูปเฉลย, กำแพงทางตันสูง 15 ซม. · ถ้าเปลี่ยน `max_step_size`
  ให้จดว่าเป็นค่าเฉพาะซิม
- `CLAUDE.md`: เพิ่ม `world:=MapLoop1`, คำสั่งสร้างแผนที่ใหม่, และแก้บรรทัด
  "Map1/Map2/Map1_Walled เป็นเขาวงกตแบบต้นไม้" ให้บอกว่า MapLoop1 มีวง (โค้ดยังรองรับไม่ครบจนจบช่วง 4)
- `MULTI_ROBOT.md`: ผล baseline จาก Step 4

- [ ] **Step 6: รันเทสต์ทั้งหมดแล้ว commit**

Run: `rebuild_test.sh` (เทสต์ mbot2_control) และ `python3 -m pytest mbot2_description/test -q`
Expected: ผ่านทั้งหมด (ยกเว้น `test_pep257` ที่ล้มอยู่ก่อนแล้ว)

```bash
git add mbot2_description/scripts/record_team.py mbot2_description/scripts/maze_gen.py \
        mbot2_description/worlds/MapLoop1.sdf toRealbot.md CLAUDE.md mbot2_control/MULTI_ROBOT.md
git commit -m "test: MapLoop1 sim smoke run and sim-time baseline"
```
