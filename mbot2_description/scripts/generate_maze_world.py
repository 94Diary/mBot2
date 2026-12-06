#!/usr/bin/env python3
"""สร้าง world เขาวงกตเส้นดำแบบมีวงสำหรับ Gazebo Fortress.

ตัวอย่าง:
    python3 generate_maze_world.py --seed 12 --name MapLoop1 --out ../worlds
เขียน ``<out>/<name>.sdf`` และรูปเฉลย ``<out>/<name>_answer.svg``
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import maze_gen  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--size', type=int, default=10)
    parser.add_argument('--loops', type=int, default=7)
    parser.add_argument('--name', required=True, help='ชื่อไฟล์และชื่อ <world name>')
    parser.add_argument('--out', default='.', help='โฟลเดอร์ที่จะเขียนไฟล์')
    parser.add_argument('--no-walls', action='store_true', help='ไม่วางกำแพงทางตัน')
    args = parser.parse_args(argv)

    maze = maze_gen.generate(args.seed, args.size, args.loops)
    sdf_path = os.path.join(args.out, f'{args.name}.sdf')
    svg_path = os.path.join(args.out, f'{args.name}_answer.svg')
    with open(sdf_path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(maze_gen.to_sdf(maze, args.name, walls=not args.no_walls))
    with open(svg_path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(maze_gen.to_svg(maze))
    start_xy = maze_gen.cell_xy(maze, maze.start)
    goal_xy = maze_gen.cell_xy(maze, maze.goal)
    print(f'seed={maze.seed} size={maze.size} loops={maze_gen.loop_count(maze)}')
    print(f'start cell={maze.start} xy=({start_xy[0]:.3f}, {start_xy[1]:.3f})')
    print(f'goal  cell={maze.goal} xy=({goal_xy[0]:.3f}, {goal_xy[1]:.3f})')
    print(f'shortest start->goal: '
          f'{maze_gen.shortest_path_len(maze, maze.start, maze.goal)} segments')
    print(f'dead ends: {len(maze_gen.dead_ends(maze))}')
    print(f'wrote {sdf_path} and {svg_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
