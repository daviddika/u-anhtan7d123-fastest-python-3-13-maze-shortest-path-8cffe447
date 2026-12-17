# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/daviddika/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/daviddika/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

`main.py` (Python 3.13, standard library only) reads the single file in
`/input`: several grid mazes separated by one empty line, each maze a
rectangle of `#` (wall), `.` (open), `S` (start) and `E` (exit) rows
with no dimension line. It writes one line per maze to the matching
file in `/output`: the number of moves (up/down/left/right, never
through a wall or off the grid) in a shortest path from `S` to `E`, or
`-1` when `E` cannot be reached.

## How it is fast

The strategy is chosen per maze from a cheap stride-sampled estimate
of wall density, because the hidden mazes mix shapes whose best
search differs by an order of magnitude:

- **Dense mazes** (perfect/looped mazes and dense walls, at least 43%
  walls in the sample) have long paths and narrow frontiers, so they
  get a bidirectional level-by-level BFS over a wall-padded
  `bytearray` grid, always expanding the smaller frontier and marking
  visited cells in place.
- **Everything else** (open grids, random walls, rooms, lattices) gets
  bit-parallel BFS: the whole grid is packed into one Python integer,
  one bit per cell, with each row's newline acting as a wall column so
  shifts can never wrap around an edge. Each BFS level is then a few
  big-integer shifts and ANDs executed in C, however wide the frontier
  is. Parsing is a `bytes.translate` plus `int(..., 2)`, both C loops.
- **Corridor safety net:** a serpentine corridor has low wall density
  but a path thousands of moves long, which would make bit-parallel
  BFS pay grid-size work per step. If the frontier is still tiny after
  64, 192 or 512 levels, the search converts its unvisited set back to
  a byte grid and finishes with plain per-cell BFS from the current
  frontier.

Answers are exact BFS distances in every branch, the program is
deterministic, and it imports nothing beyond `os` for finding its
input file.
