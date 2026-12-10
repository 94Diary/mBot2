import os
import re
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import maze_gen  # noqa: E402
from maze_gen import (  # noqa: E402
    cell_xy, dead_ends, degree, has_open_2x2, loop_count, shortest_path_len, to_sdf, to_svg)


def test_tree_plus_loops():
    m = maze_gen.generate(seed=3, size=10, loops=7)
    assert len(m.edges) == 99 + 7
    assert loop_count(m) == 7
    assert len(m.loop_edges) == 7
    assert m.loop_edges <= m.edges


def test_all_cells_connected():
    m = maze_gen.generate(seed=3)
    assert all(shortest_path_len(m, m.start, (c, r)) >= 0
               for c in range(10) for r in range(10))


def test_unreachable_is_minus_one():
    m = maze_gen.Maze(size=2, edges=frozenset({frozenset({(0, 0), (1, 0)})}),
                      loop_edges=frozenset(), start=(0, 0), goal=(1, 1), seed=0)
    assert shortest_path_len(m, (0, 0), (1, 1)) == -1
    assert shortest_path_len(m, (0, 0), (1, 0)) == 1


def test_edges_join_grid_neighbours_only():
    m = maze_gen.generate(seed=3)
    for edge in m.edges:
        (c1, r1), (c2, r2) = sorted(edge)
        assert abs(c1 - c2) + abs(r1 - r2) == 1
        assert all(0 <= v < 10 for v in (c1, r1, c2, r2))


def test_no_open_2x2():
    for seed in range(20):
        assert not has_open_2x2(maze_gen.generate(seed=seed))


def test_open_2x2_detected():
    square = [((0, 0), (1, 0)), ((0, 1), (1, 1)), ((0, 0), (0, 1)), ((1, 0), (1, 1))]
    m = maze_gen.Maze(size=2, edges=frozenset(frozenset(e) for e in square),
                      loop_edges=frozenset(), start=(0, 0), goal=(1, 1), seed=0)
    assert has_open_2x2(m)


def test_start_is_junction():
    for seed in range(20):
        m = maze_gen.generate(seed=seed)
        assert degree(m, m.start) >= 2
        assert m.start[0] == 0 and m.goal[0] == 9
        assert abs(m.start[1] - m.goal[1]) >= 3


def test_same_seed_same_maze():
    assert maze_gen.generate(seed=5) == maze_gen.generate(seed=5)
    assert maze_gen.generate(seed=5) != maze_gen.generate(seed=6)


def test_too_many_loops_raises():
    with pytest.raises(ValueError, match='loops'):
        maze_gen.generate(seed=1, size=4, loops=50)


def pose_of(root, name):
    visual = next(v for v in root.iter('visual') if v.get('name') == name)
    return tuple(float(v) for v in visual.find('pose').text.split())


def test_cell_xy_centres_the_grid():
    m = maze_gen.generate(seed=3)
    assert cell_xy(m, (0, 0)) == pytest.approx((-1.8, 1.8))
    assert cell_xy(m, (9, 9)) == pytest.approx((1.8, -1.8))


def test_sdf_lines_match_edges():
    m = maze_gen.generate(seed=3)
    world = ET.fromstring(to_sdf(m, 'X')).find('world')
    assert world.get('name') == 'X'
    lines = [v for v in world.iter('visual') if v.get('name').startswith('ln')]
    assert len(lines) == len(m.edges)


def test_each_line_spans_its_edge():
    m = maze_gen.generate(seed=3)
    root = ET.fromstring(to_sdf(m, 'X'))
    boxes = {}
    for v in root.iter('visual'):
        if v.get('name').startswith('ln'):
            x, y = (float(t) for t in v.find('pose').text.split()[:2])
            sx, sy, _ = (float(t) for t in v.find('geometry/box/size').text.split())
            boxes[(round(x, 3), round(y, 3))] = (sx, sy)
    expected = {}
    for edge in m.edges:
        (ax, ay), (bx, by) = (cell_xy(m, c) for c in edge)
        horizontal = ay == by  # box runs along the edge
        expected[(round((ax + bx) / 2, 3), round((ay + by) / 2, 3))] = (
            (0.425, 0.025) if horizontal else (0.025, 0.425))
    assert boxes.keys() == expected.keys()
    for centre, size in expected.items():
        assert boxes[centre] == pytest.approx(size)


def test_start_and_goal_plates():
    m = maze_gen.generate(seed=3)
    root = ET.fromstring(to_sdf(m, 'X'))
    sx, sy = cell_xy(m, m.start)
    gx, gy = cell_xy(m, m.goal)
    # 5 robots in a row: start box 1.40-0.10 m before the start node, goal area
    # 0.10-1.45 m past the goal node
    assert pose_of(root, 'start_plate')[:2] == pytest.approx((sx - 0.75, sy))
    assert pose_of(root, 'goal_plate')[:2] == pytest.approx((gx + 0.775, gy))
    assert pose_of(root, 'start_lead_in')[:2] == pytest.approx((sx - 0.69, sy))
    assert pose_of(root, 'goal_parking_line')[:2] == pytest.approx((gx + 0.70, gy))
    assert not [v for v in root.iter('visual') if v.get('name') == 'goal_plate_2']
    # the lead-in and parking line reach past their node, so no gap at the join
    sizes = {v.get('name'): float(v.find('geometry/box/size').text.split()[0])
             for v in root.iter('visual')
             if v.get('name') in ('start_lead_in', 'goal_parking_line')}
    assert pose_of(root, 'start_lead_in')[0] + sizes['start_lead_in'] / 2 >= sx
    assert pose_of(root, 'goal_parking_line')[0] - sizes['goal_parking_line'] / 2 <= gx


def test_one_wall_per_dead_end():
    m = maze_gen.generate(seed=3)
    root = ET.fromstring(to_sdf(m, 'X'))
    walls = [c for c in root.iter('collision') if c.get('name').startswith('wall_de_')]
    assert len(walls) == len(dead_ends(m))
    assert dead_ends(m)  # a tree with a few loops still has dead ends


def test_wall_sits_past_the_dead_end():
    m = maze_gen.generate(seed=3)
    root = ET.fromstring(to_sdf(m, 'X'))
    walls = {c.get('name'): c for c in root.iter('collision')
             if c.get('name').startswith('wall_de_')}
    for k, cell in enumerate(dead_ends(m), start=1):
        (other,) = maze_gen.neighbors(m, cell)
        cx, cy = cell_xy(m, cell)
        ox, oy = cell_xy(m, other)
        ux, uy = (cx - ox) / 0.4, (cy - oy) / 0.4  # away from the arm
        wall = walls[f'wall_de_{k}_col']
        x, y, z = (float(t) for t in wall.find('pose').text.split()[:3])
        assert (x, y, z) == pytest.approx((cx + 0.015 * ux, cy + 0.015 * uy, 0.075))
        wx, wy, wz = (float(t) for t in wall.find('geometry/box/size').text.split())
        # thin along the arm, wide across it (blocks the line end)
        assert (wx, wy, wz) == pytest.approx((0.03, 0.22, 0.15) if ux else (0.22, 0.03, 0.15))


def test_walls_can_be_left_out():
    root = ET.fromstring(to_sdf(maze_gen.generate(seed=3), 'X', walls=False))
    assert not [c for c in root.iter('collision') if c.get('name').startswith('wall_de_')]


def test_no_wall_on_start_or_goal():
    for seed in range(20):
        m = maze_gen.generate(seed=seed)
        assert m.start not in dead_ends(m) and m.goal not in dead_ends(m)


def test_same_seed_same_sdf():
    assert to_sdf(maze_gen.generate(seed=4), 'X') == to_sdf(maze_gen.generate(seed=4), 'X')


def test_sdf_header_records_seed():
    text = to_sdf(maze_gen.generate(seed=4), 'X')
    assert ('<!-- generated by generate_maze_world.py seed=4 size=10 loops=7 walls=yes -->'
            in text)
    ET.fromstring(text)  # "--" inside an XML comment would make the file invalid


def test_pick_seed_meets_criteria():
    seed = maze_gen.pick_seed(size=10, loops=7, min_path=22)
    m = maze_gen.generate(seed, 10, 7)
    assert shortest_path_len(m, m.start, m.goal) >= 22
    assert maze_gen.loop_quadrants(m) == {(1, 1), (1, -1), (-1, 1), (-1, -1)}
    assert all(not maze_gen.meets_criteria(maze_gen.generate(s, 10, 7), 22)
               for s in range(1, seed))


def test_pick_seed_gives_up():
    with pytest.raises(ValueError, match='no seed'):
        maze_gen.pick_seed(size=10, loops=7, min_path=500, last=5)


@pytest.mark.parametrize('name', ['MapSwarm1', 'MapReal1'])
def test_generated_world_matches_generator(name):
    """The committed world must be exactly what its recorded seed generates."""
    worlds = os.path.join(HERE, '..', 'worlds')
    with open(os.path.join(worlds, f'{name}.sdf'), encoding='utf-8') as f:
        text = f.read()
    match = re.search(r'seed=(\d+) size=(\d+) loops=(\d+) walls=(yes|no)( goals=2)?', text)
    seed, size, loops = (int(match.group(k)) for k in (1, 2, 3))
    maze = maze_gen.generate(seed, size, loops, goals=2 if match.group(5) else 1)
    assert to_sdf(maze, name, walls=match.group(4) == 'yes') == text
    with open(os.path.join(worlds, f'{name}_answer.svg'), encoding='utf-8') as f:
        assert to_svg(maze) == f.read()


def test_second_goal_leaves_the_maze_unchanged():
    one, two = maze_gen.generate(5, 12, 4), maze_gen.generate(5, 12, 4, goals=2)
    assert (one.edges, one.start, one.goal) == (two.edges, two.start, two.goal)
    assert one.goal2 is None


def test_second_goal_on_bottom_row_away_from_start_and_goal():
    for seed in range(30):
        m = maze_gen.generate(seed, 12, 4, goals=2)
        c, r = m.goal2
        assert r == 11 and 1 <= c <= 10
        for other in (m.start, m.goal):
            assert abs(c - other[0]) + abs(r - other[1]) >= 3
        assert m.goal2 not in dead_ends(m)  # its parking line continues it
        assert shortest_path_len(m, m.start, m.goal2) > 0


def test_second_goal_area_points_south():
    m = maze_gen.generate(5, 12, 4, goals=2)
    root = ET.fromstring(to_sdf(m, 'X'))
    hx, hy = cell_xy(m, m.goal2)
    assert pose_of(root, 'goal_plate_2')[:2] == pytest.approx((hx, hy - 0.775))
    assert pose_of(root, 'goal_parking_line_2')[:2] == pytest.approx((hx, hy - 0.70))
    sizes = {v.get('name'): [float(t) for t in v.find('geometry/box/size').text.split()]
             for v in root.iter('visual') if v.find('geometry/box/size') is not None}
    assert sizes['goal_plate_2'][:2] == pytest.approx([0.30, 1.35])
    assert sizes['goal_parking_line_2'][:2] == pytest.approx([0.025, 1.42])
    assert 'goals=2' in to_sdf(m, 'X').splitlines()[1]


def test_bad_goal_count_rejected():
    with pytest.raises(ValueError, match='goals'):
        maze_gen.generate(5, 12, 4, goals=3)


def test_svg_is_xml():
    root = ET.fromstring(to_svg(maze_gen.generate(seed=4)))
    assert root.tag.endswith('svg')
