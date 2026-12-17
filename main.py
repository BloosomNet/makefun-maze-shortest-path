"""Shortest path through grid mazes, several mazes per test file.

Reads the single file in /input and writes one answer per maze to the
matching file in /output: the number of moves in a shortest path from
S to E (4-directional, never through '#'), or -1 when E is unreachable.
Mazes in the file are separated by one empty line.

Method: bidirectional breadth-first search, expanding the smaller
frontier one level at a time, over the grid padded with a wall border
so neighbour steps need no bounds checks.  For large, mostly open
grids the frontier is instead a Python integer used as a bit set and
a whole level is expanded with a few big-integer shifts.
"""

import os
import sys

# Translation tables for bytes.translate (C-speed grid preparation).
# _WALL_MARK: '#' -> 255, everything else -> 0.  In the distance list
# 255 means wall, 0 means unvisited, a positive value v means visited
# from S at distance v - 1 (v - 2 when v > 255: the value 255 itself
# is skipped so it stays the wall mark), a negative value v means
# visited from E at distance -v - 1.
_WALL_MARK = bytes(255 if i == 35 else 0 for i in range(256))
# _BIT_CHARS: '#' -> '0', everything else -> '1', for int(..., 2).
_BIT_CHARS = bytes(48 if i == 35 else 49 for i in range(256))


def _bidirectional_bfs(padded, width, start, goal):
    dist = list(padded.translate(_WALL_MARK))
    dist[start] = 1
    dist[goal] = -1
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    w = width
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            depth_a += 1
            mark = depth_a + 1 if depth_a < 254 else depth_a + 2
            nxt = []
            append = nxt.append
            for pos in front_a:
                n = pos - 1
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v < 0:
                    return depth_a - v - 1
                n = pos + 1
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v < 0:
                    return depth_a - v - 1
                n = pos - w
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v < 0:
                    return depth_a - v - 1
                n = pos + w
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v < 0:
                    return depth_a - v - 1
            front_a = nxt
        else:
            depth_b += 1
            mark = -depth_b - 1
            nxt = []
            append = nxt.append
            for pos in front_b:
                n = pos - 1
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v > 0 and v != 255:
                    return depth_b + (v - 1 if v < 255 else v - 2)
                n = pos + 1
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v > 0 and v != 255:
                    return depth_b + (v - 1 if v < 255 else v - 2)
                n = pos - w
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v > 0 and v != 255:
                    return depth_b + (v - 1 if v < 255 else v - 2)
                n = pos + w
                v = dist[n]
                if v == 0:
                    dist[n] = mark
                    append(n)
                elif v > 0 and v != 255:
                    return depth_b + (v - 1 if v < 255 else v - 2)
            front_b = nxt
    return -1


def _bitset_bfs(padded, width, start, goal):
    size = len(padded)
    open_mask = int(padded.translate(_BIT_CHARS), 2)
    front_a = 1 << (size - 1 - start)
    front_b = 1 << (size - 1 - goal)
    seen_a = front_a
    seen_b = front_b
    depth_a = 0
    depth_b = 0
    w = width
    while front_a and front_b:
        if front_a.bit_count() <= front_b.bit_count():
            depth_a += 1
            f = front_a
            front_a = ((f << 1) | (f >> 1) | (f << w) | (f >> w)) \
                & open_mask & ~seen_a
            if front_a & seen_b:
                return depth_a + depth_b
            seen_a |= front_a
        else:
            depth_b += 1
            f = front_b
            front_b = ((f << 1) | (f >> 1) | (f << w) | (f >> w)) \
                & open_mask & ~seen_b
            if front_b & seen_a:
                return depth_a + depth_b
            seen_b |= front_b
    return -1


def solve_maze(block):
    rows = block.split(b"\n")
    cols = len(rows[0])
    width = cols + 2
    border = b"#" * width
    padded = border + b"#" + b"##".join(rows) + b"#" + border
    start = padded.find(b"S")
    goal = padded.find(b"E")
    cells = len(padded)
    # Bit-set levels cost grows with path length times grid size, so
    # use them only on large grids that are mostly open (short paths
    # relative to the area); corridors and mazes go to the plain
    # bidirectional search, whose cost tracks the cells visited.
    if cells >= 40000:
        walls = padded.count(35)
        if walls * 5 <= cells:  # at most 20% walls
            return _bitset_bfs(padded, width, start, goal)
    return _bidirectional_bfs(padded, width, start, goal)


def main():
    if os.path.isdir("/input"):
        names = os.listdir("/input")
        name = names[0]
        with open(os.path.join("/input", name), "rb") as fh:
            data = fh.read()
        out_path = os.path.join(
            "/output", name[:-3] + ".out" if name.endswith(".in") else name + ".out")
    else:
        data = sys.stdin.buffer.read()
        out_path = None
    answers = [str(solve_maze(block))
               for block in data.strip(b"\n").split(b"\n\n")]
    text = "\n".join(answers) + "\n"
    if out_path is None:
        sys.stdout.write(text)
    else:
        with open(out_path, "w") as fh:
            fh.write(text)


if __name__ == "__main__":
    main()
