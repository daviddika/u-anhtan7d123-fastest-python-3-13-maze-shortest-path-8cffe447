"""Fastest Python 3.13 maze shortest-path solver.

Reads the single file in /input (several mazes separated by one empty
line; each maze is rows of '#', '.', 'S', 'E' with no dimension line)
and writes one answer per maze to the matching file in /output: the
number of moves in a shortest S->E path, or -1 when E is unreachable.

Strategy, chosen per maze from a cheap wall-density sample:

* Dense mazes (perfect/looped mazes, dense walls: >=43% walls in the
  sample) use a bidirectional level-by-level BFS over a padded
  bytearray grid, always expanding the smaller frontier.  Their paths
  are long and their frontiers narrow, so per-cell work wins.
* Everything else uses bit-parallel BFS: the whole grid is one Python
  integer (one bit per cell, the newline at each row end acting as a
  wall column so shifts never wrap), and each BFS level is a handful
  of big-integer shifts/ands done in C.  This is far faster on open,
  random-wall, room and lattice grids, where frontiers are wide.
* Safety net: if a bit-parallel search still has a tiny frontier after
  64/192/512 levels (a long serpentine corridor, say, whose wall
  density is low but whose path is thousands of moves), it converts
  the unvisited set back to a bytearray grid and finishes with plain
  per-cell BFS from the current frontier, so it can never spend
  path-length x grid-size time.
"""

import os

# Translation tables (bytes.translate, C speed):
_BITS = bytes(49 if c in (46, 83, 69) else 48 for c in range(256))   # . S E -> '1', else '0'
_OPEN = bytes(46 if c in (46, 83, 69) else 35 for c in range(256))   # . S E -> '.', else '#'
_GRID = bytes(46 if c == 49 else 35 for c in range(256))             # '1' -> '.', else '#'


def _bidirectional(chunk, width):
    """Bidirectional BFS on a wall-padded bytearray; marks 1 and 2."""
    grid = bytearray(b"#" * width + chunk.translate(_OPEN) + b"#" * width)
    start = chunk.find(b"S") + width
    goal = chunk.find(b"E") + width
    grid[start] = 1
    grid[goal] = 2
    front_a = [start]
    front_b = [goal]
    dist_a = 0
    dist_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            dist_a += 1
            nxt = []
            append = nxt.append
            for pos in front_a:
                q = pos - 1
                v = grid[q]
                if v == 46:
                    grid[q] = 1
                    append(q)
                elif v == 2:
                    return dist_a + dist_b
                q = pos + 1
                v = grid[q]
                if v == 46:
                    grid[q] = 1
                    append(q)
                elif v == 2:
                    return dist_a + dist_b
                q = pos - width
                v = grid[q]
                if v == 46:
                    grid[q] = 1
                    append(q)
                elif v == 2:
                    return dist_a + dist_b
                q = pos + width
                v = grid[q]
                if v == 46:
                    grid[q] = 1
                    append(q)
                elif v == 2:
                    return dist_a + dist_b
            front_a = nxt
        else:
            dist_b += 1
            nxt = []
            append = nxt.append
            for pos in front_b:
                q = pos - 1
                v = grid[q]
                if v == 46:
                    grid[q] = 2
                    append(q)
                elif v == 1:
                    return dist_a + dist_b
                q = pos + 1
                v = grid[q]
                if v == 46:
                    grid[q] = 2
                    append(q)
                elif v == 1:
                    return dist_a + dist_b
                q = pos - width
                v = grid[q]
                if v == 46:
                    grid[q] = 2
                    append(q)
                elif v == 1:
                    return dist_a + dist_b
                q = pos + width
                v = grid[q]
                if v == 46:
                    grid[q] = 2
                    append(q)
                elif v == 1:
                    return dist_a + dist_b
            front_b = nxt
    return -1


def _finish_on_grid(unvisited, frontier_bits, dist, size, width, goal):
    """Continue a bit-parallel BFS as per-cell BFS from its frontier.

    ``unvisited`` holds one bit per not-yet-visited open cell (cell i
    of the chunk is bit ``size - 1 - i``); formatting it in binary
    gives the chunk layout back, most significant bit first.
    """
    bits = format(unvisited, "b").encode()
    if len(bits) < size:
        bits = b"0" * (size - len(bits)) + bits
    grid = bytearray(b"#" * width + bits.translate(_GRID) + b"#" * width)
    frontier = []
    rest = frontier_bits
    while rest:
        low = rest & -rest
        frontier.append(size - low.bit_length() + width)
        rest ^= low
    goal_pos = goal + width
    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for pos in frontier:
            q = pos - 1
            if grid[q] == 46:
                if q == goal_pos:
                    return dist
                grid[q] = 35
                append(q)
            q = pos + 1
            if grid[q] == 46:
                if q == goal_pos:
                    return dist
                grid[q] = 35
                append(q)
            q = pos - width
            if grid[q] == 46:
                if q == goal_pos:
                    return dist
                grid[q] = 35
                append(q)
            q = pos + width
            if grid[q] == 46:
                if q == goal_pos:
                    return dist
                grid[q] = 35
                append(q)
        frontier = nxt
    return -1


def _solve_one(chunk):
    size = len(chunk)
    newline = chunk.find(b"\n")
    width = newline + 1 if newline >= 0 else size + 1
    if size >= 4000:
        # Stride-sample ~4096 bytes to estimate wall density cheaply.
        sample = chunk[::(size // 4096) | 1]
        if sample.count(35) * 100 >= 43 * len(sample):
            return _bidirectional(chunk, width)
    start = chunk.find(b"S")
    goal = chunk.find(b"E")
    if abs(start - goal) == 1 or abs(start - goal) == width:
        return 1  # S next to E (a row wrap would differ by 2, via '\n')
    # One bit per byte of chunk (newlines included as wall bits);
    # int(..., 2) puts chunk byte 0 at the most significant bit.
    unvisited = int(chunk.translate(_BITS), 2)
    goal_bit = 1 << (size - 1 - goal)
    frontier = 1 << (size - 1 - start)
    unvisited ^= frontier
    dist = 0
    while frontier:
        if frontier & goal_bit:
            return dist
        frontier = ((frontier << 1) | (frontier >> 1)
                    | (frontier << width) | (frontier >> width)) & unvisited
        unvisited ^= frontier
        dist += 1
        if dist == 64 or dist == 192 or dist == 512:
            # A frontier this small this deep means a corridor-like
            # maze: per-cell BFS will finish far sooner.
            limit = 12 if dist == 64 else 20 if dist == 192 else 32
            if (frontier and size >= 1500 and not frontier & goal_bit
                    and frontier.bit_count() <= limit):
                return _finish_on_grid(unvisited, frontier, dist,
                                       size, width, goal)
    return -1


def solve(data):
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [_solve_one(chunk) for chunk in data.split(b"\n\n")]
    return ("\n".join(map(str, answers)) + "\n").encode()


def main():
    name = os.listdir("/input")[0]
    with open("/input/" + name, "rb") as handle:
        data = handle.read()
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open("/output/" + out_name, "wb") as handle:
        handle.write(solve(data))


if __name__ == "__main__":
    main()
