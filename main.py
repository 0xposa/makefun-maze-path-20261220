import os
import sys
from array import array

# Maze shortest path, built for speed:
# - each maze becomes one flat bytes grid padded with a wall border, so
#   the four neighbours of a cell are pos-1, pos+1, pos-W, pos+W with no
#   bounds checks and no row wrap-around
# - bidirectional BFS expands the smaller frontier one level at a time;
#   the first level that touches the other side's visited cells gives
#   the shortest distance (minimum over that whole level)
# - distances live in C int arrays, frontiers in plain lists


def shortest(maze):
    rows = maze.split(b"\n")
    w = len(rows[0]) + 2
    border = b"#" * w
    grid = border + b"".join(b"#" + r + b"#" for r in rows) + border
    start = grid.find(b"S")
    goal = grid.find(b"E")
    size = len(grid)
    dist_f = array("i", [-1]) * size
    dist_b = array("i", [-1]) * size
    dist_f[start] = 0
    dist_b[goal] = 0
    front_f = [start]
    front_b = [goal]
    depth_f = 0
    depth_b = 0
    wall = 35  # '#'
    while front_f and front_b:
        if len(front_f) <= len(front_b):
            depth_f += 1
            nxt = []
            append = nxt.append
            best = -1
            for pos in front_f:
                nb = pos - 1
                if grid[nb] != wall and dist_f[nb] < 0:
                    other = dist_b[nb]
                    if other >= 0:
                        cand = depth_f + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_f[nb] = depth_f
                        append(nb)
                nb = pos + 1
                if grid[nb] != wall and dist_f[nb] < 0:
                    other = dist_b[nb]
                    if other >= 0:
                        cand = depth_f + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_f[nb] = depth_f
                        append(nb)
                nb = pos - w
                if grid[nb] != wall and dist_f[nb] < 0:
                    other = dist_b[nb]
                    if other >= 0:
                        cand = depth_f + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_f[nb] = depth_f
                        append(nb)
                nb = pos + w
                if grid[nb] != wall and dist_f[nb] < 0:
                    other = dist_b[nb]
                    if other >= 0:
                        cand = depth_f + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_f[nb] = depth_f
                        append(nb)
            if best >= 0:
                return best
            front_f = nxt
        else:
            depth_b += 1
            nxt = []
            append = nxt.append
            best = -1
            for pos in front_b:
                nb = pos - 1
                if grid[nb] != wall and dist_b[nb] < 0:
                    other = dist_f[nb]
                    if other >= 0:
                        cand = depth_b + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_b[nb] = depth_b
                        append(nb)
                nb = pos + 1
                if grid[nb] != wall and dist_b[nb] < 0:
                    other = dist_f[nb]
                    if other >= 0:
                        cand = depth_b + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_b[nb] = depth_b
                        append(nb)
                nb = pos - w
                if grid[nb] != wall and dist_b[nb] < 0:
                    other = dist_f[nb]
                    if other >= 0:
                        cand = depth_b + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_b[nb] = depth_b
                        append(nb)
                nb = pos + w
                if grid[nb] != wall and dist_b[nb] < 0:
                    other = dist_f[nb]
                    if other >= 0:
                        cand = depth_b + other
                        if best < 0 or cand < best:
                            best = cand
                    else:
                        dist_b[nb] = depth_b
                        append(nb)
            if best >= 0:
                return best
            front_b = nxt
    return -1


def run(data):
    if data.endswith(b"\n"):
        data = data[:-1]
    if not data:
        return b""
    answers = [str(shortest(maze)) for maze in data.split(b"\n\n")]
    return ("\n".join(answers) + "\n").encode()


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    files = []
    try:
        files = [f for f in os.listdir(in_dir) if f.endswith(".in")]
    except OSError:
        files = []
    if files:
        os.makedirs(out_dir, exist_ok=True)
        for f in files:
            with open(os.path.join(in_dir, f), "rb") as fh:
                data = fh.read()
            with open(os.path.join(out_dir, f[:-3] + ".out"), "wb") as fh:
                fh.write(run(data))
    else:
        sys.stdout.buffer.write(run(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
