#!/usr/bin/env python3
"""Generate the approved two-goal training map: five junctions and one loop."""
from pathlib import Path
import maze_gen


def build_maze():
    # 0.4 m cells, grouped into 1.2 m legs. North is decreasing row.
    nodes = {'S': (0, 6), 'A': (3, 6), 'B': (3, 3), 'C': (6, 3),
             'D': (9, 3), 'E': (3, 9), 'F': (6, 9), 'G': (9, 9),
             'H': (6, 6), 'X': (3, 0), 'Y': (9, 6),
             'G1': (12, 3), 'G2': (9, 12)}
    legs = [('S', 'A'), ('A', 'B'), ('B', 'C'), ('C', 'D'), ('D', 'G1'),
            ('A', 'E'), ('E', 'F'), ('F', 'G'), ('G', 'G2'),
            ('C', 'H'), ('H', 'F'), ('B', 'X'), ('H', 'Y')]
    edges = set()
    closing = set()
    for a, b in legs:
        x, y = nodes[a]
        tx, ty = nodes[b]
        dx, dy = (tx > x) - (tx < x), (ty > y) - (ty < y)
        while (x, y) != (tx, ty):
            next_cell = (x + dx, y + dy)
            edge = frozenset(((x, y), next_cell))
            edges.add(edge)
            if (a, b) == ('H', 'F') and not closing:
                closing.add(edge)
            x, y = next_cell
    return maze_gen.Maze(size=13, edges=frozenset(edges),
                         loop_edges=frozenset(closing), start=nodes['S'],
                         goal=nodes['G1'], goal2=nodes['G2'], seed=0)


def main():
    maze = build_maze()
    out = Path(__file__).resolve().parent.parent / 'worlds'
    sdf = maze_gen.to_sdf(maze, 'MapEasyTwoGoals', walls=True)
    sdf = sdf.replace(maze_gen.header_comment(maze, True),
                      '<!-- MapEasyTwoGoals: 5 junctions, 1 loop, 2 dead ends, 2 goals; generate_easy_two_goals.py -->')
    svg = maze_gen.to_svg(maze).replace('seed 0 · 13x13 · loops 1',
                                      'MapEasyTwoGoals · 5 junctions · 1 loop')
    (out / 'MapEasyTwoGoals.sdf').write_text(sdf, encoding='utf-8')
    (out / 'MapEasyTwoGoals_answer.svg').write_text(svg, encoding='utf-8')


if __name__ == '__main__':
    main()
