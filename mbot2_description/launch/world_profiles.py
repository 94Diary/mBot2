"""ค่าที่ขึ้นกับสนามแต่ละอัน: ชื่อโลกใน Gazebo, จุดวางหุ่น และระยะจับทางแยก."""

import os
import re
import xml.etree.ElementTree as ET

DEFAULT_WORLD = 'mbot2_seed7_maze'
MAX_ROBOTS = 5
WORLD_NAME_RE = re.compile(r'^[A-Za-z0-9_]+$')

# name, x (m), y (m), yaw (rad) · หุ่นตัวแรกอยู่หน้าสุด หันเข้าเขาวงกต (+x)
_SEED7_SPAWNS = (
    ('mbot1', -1.95, -1.25, 0.0),
    ('mbot2', -2.20, -1.25, 0.0),
    ('mbot3', -2.45, -1.25, 0.0),
    ('mbot4', -2.70, -1.25, 0.0),
    ('mbot5', -2.95, -1.25, 0.0),
)
# Map1_Walled: กล่องเริ่มยาว 1.25 ม. (x -4.15 ถึง -2.90) ต่อจากจุดเริ่ม (-3, 3) ไปทางตะวันตก
# มีเส้นนำเข้าตลอดกล่อง หุ่นทั้ง 5 ตัวอยู่บนเส้นนั้น (พื้นขยายเป็น 9.6 ม.)
_GRID16_SPAWNS = (
    ('mbot1', -3.00, 3.00, 0.0),
    ('mbot2', -3.25, 3.00, 0.0),
    ('mbot3', -3.50, 3.00, 0.0),
    ('mbot4', -3.75, 3.00, 0.0),
    ('mbot5', -4.00, 3.00, 0.0),
)

# MapSwarm1 (generate_maze_world.py --seed 94 --size 12 --loops 4 --goals 2): สนามทดสอบหุ่น 5 ตัว
# กริด 12×12 (4.4 ม.) มีวง 4 วง เป้า 2 จุดอยู่คนละมุม: (2.2, 2.2) ขวาบน
# พื้นที่เป้ายื่นไปทางตะวันออก
# และ (-1.8, -2.2) ซ้ายล่าง ยื่นลงทิศใต้ ทีมต้องแยกกันไปหา; โหนดแรกอยู่ที่ (-2.2, 0.6)
_SWARM1_SPAWNS = (
    ('mbot1', -2.45, 0.60, 0.0),
    ('mbot2', -2.70, 0.60, 0.0),
    ('mbot3', -2.95, 0.60, 0.0),
    ('mbot4', -3.20, 0.60, 0.0),
    ('mbot5', -3.45, 0.60, 0.0),
)
# MapReal1 (generate_maze_world.py --seed 223 --size 5 --loops 0): สนามสำหรับซิมและหุ่นจริง
# กริด 5×5 (1.6 ม.) เป็นต้นไม้ ยกเว้นวงเดียวที่ตัวสร้างเปิดให้จุดเริ่มเป็นแยก; เป้า 1 จุด
# ทั้งสนามรวมกล่องเริ่มและพื้นที่เป้ากว้าง ~4.5 × 1.9 ม. โหนดแรกอยู่ที่ (-0.8, 0.0)
_REAL1_SPAWNS = (
    ('mbot1', -1.05, 0.00, 0.0),
    ('mbot2', -1.30, 0.00, 0.0),
    ('mbot3', -1.55, 0.00, 0.0),
    ('mbot4', -1.80, 0.00, 0.0),
    ('mbot5', -2.05, 0.00, 0.0),
)

# สนามทดสอบ 3 ระดับ (ตั้งแต่ 2026-12-09; Map1, Map2, MapLoop1 ถูกลบ สำรองไว้ที่
# ~/claude_check_ws/removed_worlds_20261209 ในเครื่องผู้พัฒนา):
#   ง่าย  = mbot2_seed7_maze  เส้น (กำแพงแค่ปลายทางตัน) เป้า 1
#   กลาง = Map1_Walled       เส้นและกำแพงเลยทุกจุดต่อ เป้า 1
#   ยาก  = MapSwarm1         เส้น (กำแพงแค่ปลายทางตัน) 12×12 มีวง เป้า 2
# และสนามสำหรับหุ่นจริง MapReal1 (เล็กพอจะติดเทปบนพื้นห้อง)
# 'robots' = จำนวนหุ่นที่แนะนำ ใช้เมื่อสั่ง launch โดยไม่ใส่ robot_count:
#   ตัวละราวหนึ่งกิ่งหลักของสนาม มากกว่านี้หุ่นจะยืนรองานหรือขวางทางกันเสียมากกว่า
#   สนามที่มี 2 เป้าต้องมีหุ่นพอแยกไปหาทั้งสองฝั่ง
PROFILES = {
    'mbot2_seed7_maze': {'spawns': _SEED7_SPAWNS, 'junction_match_radius': 0.25,
                         'robots': 3},
    'Map1_Walled': {'spawns': _GRID16_SPAWNS, 'junction_match_radius': 0.2, 'robots': 4},
    'MapSwarm1': {'spawns': _SWARM1_SPAWNS, 'junction_match_radius': 0.2, 'goal_count': 2,
                  'robots': 5},
    'MapReal1': {'spawns': _REAL1_SPAWNS, 'junction_match_radius': 0.2, 'robots': 2},
    # Approved training layout; lead-in reaches (-2.4, 0), first junction (-1.2, 0).
    'MapEasyTwoGoals': {'spawns': tuple(
        (f'mbot{i}', -2.4 - 0.25 * i, 0.0, 0.0) for i in range(1, 6)),
        'junction_match_radius': 0.2, 'goal_count': 2, 'robots': 3},
}


def gazebo_world_name(sdf_path):
    """อ่านชื่อจาก <world name="..."> ซึ่งอาจไม่ตรงกับชื่อไฟล์."""
    world = ET.parse(sdf_path).getroot().find('world')
    if world is None or not world.get('name'):
        raise ValueError(f'{os.path.basename(sdf_path)} has no <world name>')
    return world.get('name')


def spawns_for(world, robot_count):
    """จุดวางหุ่น `robot_count` ตัวแรก (1 ถึง MAX_ROBOTS) ของสนามที่ resolve() คืนมา.

    ไม่ใส่ (ค่าว่าง) = จำนวนที่แนะนำของสนาม
    """
    if robot_count == '':
        robot_count = world['robots']
    try:
        count = int(robot_count)
    except (TypeError, ValueError):
        raise ValueError(f'robot_count must be a number: {robot_count!r}') from None
    if not 1 <= count <= min(MAX_ROBOTS, len(world['spawns'])):
        raise ValueError(f'robot_count must be 1 to {MAX_ROBOTS}: {robot_count!r}')
    return world['spawns'][:count]


def goal_count_for(world, override=''):
    """จำนวนเป้าหมาย: ค่าที่สั่งตอน launch (goal_count:=N) หรือค่าของสนาม."""
    if override in (None, ''):
        return world['goal_count']
    try:
        count = int(override)
    except (TypeError, ValueError):
        raise ValueError(f'goal_count must be a number: {override!r}') from None
    if count < 1:
        raise ValueError(f'goal_count must be at least 1: {override!r}')
    return count


def resolve(worlds_dir, world):
    """คืนค่าทั้งหมดที่ launch ต้องใช้สำหรับสนาม `world`."""
    if not isinstance(world, str) or not WORLD_NAME_RE.match(world):
        raise ValueError(f'world must match {WORLD_NAME_RE.pattern}: {world!r}')
    sdf_path = os.path.join(worlds_dir, f'{world}.sdf')
    if not os.path.isfile(sdf_path):
        raise ValueError(f'world file not found: {sdf_path}')
    profile = PROFILES.get(world, PROFILES[DEFAULT_WORLD])
    return {
        'file': sdf_path,
        'gz_name': gazebo_world_name(sdf_path),
        'spawns': profile['spawns'],
        'junction_match_radius': profile['junction_match_radius'],
        # จำนวนเป้าหมายในสนาม: ทีมสำรวจจนเจอครบก่อน แล้วแต่ละตัวไปเป้าที่ใกล้ตัวเอง
        'goal_count': profile.get('goal_count', 1),
        'robots': profile.get('robots', 3),
    }
