import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import maze_gen  # noqa: E402
from maze_gen import degree, has_open_2x2, loop_count, shortest_path_len  # noqa: E402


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
