import os
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'launch'))
import world_profiles  # noqa: E402

WORLDS = os.path.join(HERE, '..', 'worlds')


def test_seed7_keeps_original_values():
    result = world_profiles.resolve(WORLDS, 'mbot2_seed7_maze')
    assert result['gz_name'] == 'mbot2_seed7_maze'
    assert result['spawns'][0] == ('mbot1', -1.95, -1.25, 0.0)
    assert result['junction_match_radius'] == 0.25


def test_gazebo_name_comes_from_sdf():
    assert world_profiles.resolve(WORLDS, 'Map1_Walled')['gz_name'] == 'Map1_FullyLined_16x16'


def test_three_test_worlds_easy_medium_hard():
    assert set(world_profiles.PROFILES) == {'mbot2_seed7_maze', 'Map1_Walled', 'MapSwarm1', 'MapReal1', 'MapEasyTwoGoals'}
    assert world_profiles.DEFAULT_WORLD in world_profiles.PROFILES


def test_recommended_robot_count_when_none_given():
    wanted = {'mbot2_seed7_maze': 3, 'Map1_Walled': 4, 'MapSwarm1': 5, 'MapReal1': 2, 'MapEasyTwoGoals': 3}
    for name, count in wanted.items():
        world = world_profiles.resolve(WORLDS, name)
        assert len(world_profiles.spawns_for(world, '')) == count, name
        assert len(world_profiles.spawns_for(world, '1')) == 1


def test_map_spawns_on_start_plate():
    assert world_profiles.resolve(WORLDS, 'Map1_Walled')['spawns'][0][1:3] == (-3.0, 3.0)


@pytest.mark.parametrize('bad', [
    '../x', 'nope', '', 'a b', 'Map1_Walled.sdf', 'Map1', 'Map2', 'MapLoop1'])
def test_bad_world_rejected(bad):
    with pytest.raises(ValueError):
        world_profiles.resolve(WORLDS, bad)


def _visual_pose(sdf_path, name):
    root = ET.parse(sdf_path).getroot()
    visual = next(v for v in root.iter('visual') if v.get('name') == name)
    return tuple(float(t) for t in visual.find('pose').text.split())


def test_mapswarm1_spawns_on_lead_in():
    world = world_profiles.resolve(WORLDS, 'MapSwarm1')
    lead_y = _visual_pose(world['file'], 'start_lead_in')[1]
    for _, x, y, yaw in world['spawns']:
        assert y == pytest.approx(lead_y) and yaw == 0.0


def test_mapswarm1_two_goals_and_spawns_before_first_node():
    world = world_profiles.resolve(WORLDS, 'MapSwarm1')
    assert world['gz_name'] == 'MapSwarm1'
    assert world['goal_count'] == 2
    xs = [x for _, x, y, _ in world['spawns'] if y == pytest.approx(0.6)]
    assert xs == pytest.approx([-2.2 - 0.25 * k for k in range(1, 6)])


# ---- every world: the start box and each goal area hold 5 robots
ROBOT_BACK, ROBOT_FRONT, ROBOT_HALF_WIDTH = 0.065, 0.095, 0.065  # from the axle (urdf)
SENSOR_AHEAD = 0.085   # Quad RGB row ahead of the axle
QUEUE_PITCH = 0.26     # robot length 0.16 + GOAL_PARK_GAP_M 0.10 (ultrasonic stop)


def _floor_boxes(sdf_path):
    """Thin floor visuals as (kind, x0, x1, y0, y1): kind black/blue/red."""
    out = []
    for v in ET.parse(sdf_path).getroot().iter('visual'):
        size = v.find('geometry/box/size')
        mat = v.find('material/diffuse')
        if mat is None:
            mat = v.find('material/ambient')
        if size is None or mat is None:
            continue
        sx, sy, sz = (float(t) for t in size.text.split())
        if sz > 0.01:
            continue  # a wall
        x, y = (float(t) for t in v.find('pose').text.split()[:2])
        r, g, b = (float(t) for t in mat.text.split()[:3])
        kind = ('black' if max(r, g, b) < 0.1 else 'red' if r > 0.5 and g < 0.3
                else 'blue' if b > 0.5 and r < 0.3 else None)
        if kind:
            out.append((kind, x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return out


def _on(boxes, kind, x, y):
    return any(k == kind and x0 <= x <= x1 and y0 <= y <= y1
               for k, x0, x1, y0, y1 in boxes)


@pytest.mark.parametrize('name', sorted(world_profiles.PROFILES))
def test_start_box_holds_five_robots_on_the_lead_in(name):
    world = world_profiles.resolve(WORLDS, name)
    boxes = _floor_boxes(world['file'])
    for robot, x, y, yaw in world_profiles.spawns_for(world, 5):
        assert yaw == 0.0
        # the whole body is on the blue box, the RGB row over the black lead-in
        for cx in (x - ROBOT_BACK, x + ROBOT_FRONT):
            for cy in (y - ROBOT_HALF_WIDTH, y + ROBOT_HALF_WIDTH):
                assert _on(boxes, 'blue', cx, cy), (name, robot, cx, cy)
        assert _on(boxes, 'black', x + SENSOR_AHEAD, y), (name, robot)


@pytest.mark.parametrize('name', sorted(world_profiles.PROFILES))
def test_each_goal_area_queues_five_robots_on_red(name):
    boxes = _floor_boxes(world_profiles.resolve(WORLDS, name)['file'])
    plates = [b for b in boxes if b[0] == 'red']
    assert plates
    for _, x0, x1, y0, y1 in plates:
        along_x = x1 - x0 > y1 - y0
        mid = (y0 + y1) / 2 if along_x else (x0 + x1) / 2

        def at(t):
            return (t, mid) if along_x else (mid, t)
        lo, hi = (x0, x1) if along_x else (y0, y1)
        # the far end is where the parking line stops (no black just past it)
        far, step = ((hi, -1) if not _on(boxes, 'black', *at(hi + 0.05))
                     else (lo, 1))
        # robot 1 parks at the line's end, 4 more queue behind it: every RGB
        # row is over red and over the parking line it follows
        for k in range(5):
            t = far + step * (0.06 + QUEUE_PITCH * k)
            assert _on(boxes, 'red', *at(t)), (name, k, t)
            assert _on(boxes, 'black', *at(t)), (name, k, t)


def test_up_to_five_robots_per_map():
    for name in world_profiles.PROFILES:
        world = world_profiles.resolve(WORLDS, name)
        spawns = world_profiles.spawns_for(world, '5')
        assert [s[0] for s in spawns] == ['mbot1', 'mbot2', 'mbot3', 'mbot4', 'mbot5']
        assert world_profiles.spawns_for(world, 2) == world['spawns'][:2]


@pytest.mark.parametrize('bad', ['0', '6', 'three', None, ' '])
def test_bad_robot_count_rejected(bad):
    world = world_profiles.resolve(WORLDS, 'Map1_Walled')
    with pytest.raises(ValueError):
        world_profiles.spawns_for(world, bad)


def test_goal_count_matches_red_plates_in_each_world():
    # The team searches until it has found goal_count goals: it must match
    # the red goal plates painted in the world, or the search never ends.
    for name in world_profiles.PROFILES:
        root = ET.parse(os.path.join(WORLDS, f'{name}.sdf')).getroot()
        plates = [v for v in root.iter('visual')
                  if v.get('name', '').startswith(('goal_plate', 'goal_area'))]
        assert world_profiles.resolve(WORLDS, name)['goal_count'] == len(plates), name


def test_goal_count_override():
    world = world_profiles.resolve(WORLDS, 'MapSwarm1')
    assert world_profiles.goal_count_for(world, '') == 2
    assert world_profiles.goal_count_for(world, '3') == 3


@pytest.mark.parametrize('bad', ['0', '-1', 'two'])
def test_bad_goal_count_rejected(bad):
    world = world_profiles.resolve(WORLDS, 'Map1_Walled')
    with pytest.raises(ValueError):
        world_profiles.goal_count_for(world, bad)


def test_easy_two_goals_profile_and_simple_connected_layout():
    world = world_profiles.resolve(WORLDS, 'MapEasyTwoGoals')
    assert world['goal_count'] == 2
    assert len(world_profiles.spawns_for(world, '')) == 3
    sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
    from generate_easy_two_goals import build_maze
    import maze_gen
    maze = build_maze()
    assert maze_gen.shortest_path_len(maze, maze.start, maze.goal) == 15
    assert maze_gen.shortest_path_len(maze, maze.start, maze.goal2) == 15
    assert len(maze.edges) == 39
    vertices = set().union(*maze.edges)
    assert len(maze.edges) - len(vertices) + 1 == 1
    assert len(maze_gen.dead_ends(maze)) == 2
    assert sum(maze_gen.degree(maze, (c, r)) >= 3
               for c in range(maze.size) for r in range(maze.size)) == 5
