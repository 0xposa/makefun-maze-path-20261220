import os
import sys
from heapq import heappop, heappush

# Maze shortest path, built for speed. Two exact searches, chosen by
# wall density (counted in C via bytes.count):
#
# - Sparse mazes (open grids, pillar lattices, scattered random walls,
#   rooms): A* with the Manhattan heuristic and a heap, ties broken
#   toward larger g so it dives along a shortest route instead of
#   flooding every equal-length path. On an open 500x600 grid this
#   visits about a thousand cells where plain BFS visits all 300,000.
#   A pop budget guards the trap case (a wall line with no gap looks
#   sparse but has no path, so A* would flood its whole side): if the
#   budget runs out, the maze falls back to bidirectional BFS.
# - Dense mazes (perfect/looped mazes, serpentine corridors, dense
#   random walls): bidirectional BFS expanding the smaller frontier
#   one level at a time; the first level that touches the other
#   side's visited cells gives the shortest distance (minimum over
#   that whole level). It also settles no-path mazes by exhausting
#   the smaller component.
#
# Both run on one flat bytes grid: the maze's own newlines act as the
# wall between row ends, with a wall row padded above and below, so
# neighbours are pos-1, pos+1, pos-W, pos+W with no bounds checks and
# no wrap-around. A byte above '#' (35) is open ('.', 'S', 'E'); '#'
# and '\n' are walls. Distances live in one plain list.


def _prep(maze):
    nl = maze.find(b"\n")
    width = (nl if nl >= 0 else len(maze)) + 1
    grid = b"#" * width + maze + b"\n" + b"#" * width
    return grid, width, grid.find(b"S"), grid.find(b"E")


def _astar(grid, width, start, goal, budget):
    """A* with Manhattan heuristic; None if the pop budget runs out."""
    gr, gc = divmod(goal, width)
    sr, sc = divmod(start, width)
    h0 = abs(gr - sr) + abs(gc - sc)
    dist = [-1] * len(grid)
    dist[start] = 0
    heap = [(h0, 0, start)]
    pops = 0
    while heap:
        f, neg_g, pos = heappop(heap)
        g = -neg_g
        if dist[pos] != g:
            continue
        if pos == goal:
            return g
        pops += 1
        if pops > budget:
            return None
        h = f - g
        ng = g + 1
        row, col = divmod(pos, width)
        nb = pos - 1
        if grid[nb] > 35 and (dist[nb] < 0 or ng < dist[nb]):
            dist[nb] = ng
            nh = h - 1 if col > gc else h + 1
            heappush(heap, (ng + nh, -ng, nb))
        nb = pos + 1
        if grid[nb] > 35 and (dist[nb] < 0 or ng < dist[nb]):
            dist[nb] = ng
            nh = h - 1 if col < gc else h + 1
            heappush(heap, (ng + nh, -ng, nb))
        nb = pos - width
        if grid[nb] > 35 and (dist[nb] < 0 or ng < dist[nb]):
            dist[nb] = ng
            nh = h - 1 if row > gr else h + 1
            heappush(heap, (ng + nh, -ng, nb))
        nb = pos + width
        if grid[nb] > 35 and (dist[nb] < 0 or ng < dist[nb]):
            dist[nb] = ng
            nh = h - 1 if row < gr else h + 1
            heappush(heap, (ng + nh, -ng, nb))
    return -1


def _bidir(grid, width, start, goal):
    """Bidirectional BFS; dist holds +(d+1) forward, -(d+1) backward."""
    dist = [0] * len(grid)
    dist[start] = 1
    dist[goal] = -1
    front_f = [start]
    front_b = [goal]
    depth_f = 0
    depth_b = 0
    w = width
    while front_f and front_b:
        if len(front_f) <= len(front_b):
            depth_f += 1
            nd = depth_f + 1
            nxt = []
            append = nxt.append
            best = -1
            for pos in front_f:
                nb = pos - 1
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv < 0:
                        cand = depth_f - dv - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = pos + 1
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv < 0:
                        cand = depth_f - dv - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = pos - w
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv < 0:
                        cand = depth_f - dv - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = pos + w
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv < 0:
                        cand = depth_f - dv - 1
                        if best < 0 or cand < best:
                            best = cand
            if best >= 0:
                return best
            front_f = nxt
        else:
            depth_b += 1
            nd = -(depth_b + 1)
            nxt = []
            append = nxt.append
            best = -1
            for pos in front_b:
                nb = pos - 1
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv > 0:
                        cand = depth_b + dv - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = pos + 1
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv > 0:
                        cand = depth_b + dv - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = pos - w
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv > 0:
                        cand = depth_b + dv - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = pos + w
                if grid[nb] > 35:
                    dv = dist[nb]
                    if dv == 0:
                        dist[nb] = nd
                        append(nb)
                    elif dv > 0:
                        cand = depth_b + dv - 1
                        if best < 0 or cand < best:
                            best = cand
            if best >= 0:
                return best
            front_b = nxt
    return -1


def shortest(maze):
    grid, width, start, goal = _prep(maze)
    size = len(maze)
    if size >= 4096:
        walls = maze.count(35)  # '#'
        if walls == 0:
            sr, sc = divmod(start, width)
            gr, gc = divmod(goal, width)
            return abs(gr - sr) + abs(gc - sc)
        if walls * 5 <= size * 2:  # density <= 0.40: try A* first
            got = _astar(grid, width, start, goal,
                         budget=max(8192, size // 6))
            if got is not None:
                return got
    return _bidir(grid, width, start, goal)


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
