"""Finds the shortest route that sees every cell of the maze.

Reads the maze from lib/maze/maze_map.h. The robot starts on the start cell
facing west and must end back on it. It sees every cell it drives through, and
with the ultrasonic it sees down its heading, up to PING cells or the next
wall, on arriving in a cell and before leaving it. A look turns it to face
another side of a cell and back, and costs LOOK_COST cell moves.

Prints, for each ping distance, the route in the format of maze_map.h.

    python3 tools/search_route.py [ping distances...]
"""
import heapq
import itertools
import multiprocessing
import re
import sys
from pathlib import Path

LOOK_COST = 0.5
N, E, S, W = range(4)
DR = [-1, 0, 1, 0]
DC = [0, 1, 0, -1]

text = (Path(__file__).parent.parent / "lib/maze/maze_map.h").read_text()
grid = re.search(r'R"\((.*?)\)"', text, re.S).group(1).split("\n")[1:]
ROWS = COLS = 7
START = (int(re.search(r"START_ROW = (\d+)", text).group(1)) - 1,
         int(re.search(r"START_COL = (\d+)", text).group(1)) - 1)


def wall(r, c, d):
    # Cell r, c is drawn on line 2r + 1, its middle at column 4c + 5
    y, x = 2 * r + 1, 4 * c + 5
    if d == N:
        return grid[y - 1][x] == "-"
    if d == S:
        return grid[y + 1][x] == "-"
    return grid[y][x + 2 * DC[d]] == "|"


def step(r, c, d):
    r2, c2 = r + DR[d], c + DC[d]
    if wall(r, c, d) or not (0 <= r2 < ROWS and 0 <= c2 < COLS):
        return None
    return r2, c2


def bit(cell):
    return 1 << (cell[0] * COLS + cell[1])


def sight(cell, d, ping):
    seen = 0
    for _ in range(ping):
        cell = step(*cell, d)
        if cell is None:
            break
        seen |= bit(cell)
    return seen


def solve(ping):
    """A* over (cells seen, cell). Costs are in half cell moves so a look is 1.
    The estimate of what is left: every unseen cell needs some cell that sees
    it to be driven to, and the route then has to get back to the start."""
    full = (1 << ROWS * COLS) - 1
    cells = [(r, c) for r in range(ROWS) for c in range(COLS)]
    index = {cell: i for i, cell in enumerate(cells)}
    dist = [[0] * len(cells) for _ in cells]
    for i, a in enumerate(cells):
        far = {a: 0}
        todo = [a]
        for cur in todo:
            for d in range(4):
                nxt = step(*cur, d)
                if nxt and nxt not in far:
                    far[nxt] = far[cur] + 1
                    todo.append(nxt)
        for cell, n in far.items():
            dist[i][index[cell]] = n
    home = index[START]
    # For each cell, the cells it can be seen from, with the cost to get
    # there and then home, per cell the robot might be on
    viewers = [[v for v in range(len(cells))
                if v == u or any(sight(cells[v], d, ping) & bit(cells[u]) for d in range(4))]
               for u in range(len(cells))]

    def estimate(seen, at):
        worst = dist[at][home]
        for u in range(len(cells)):
            if not seen >> u & 1:
                worst = max(worst, min(dist[at][v] + dist[v][home] for v in viewers[u]))
        return 2 * worst

    look_cost = round(2 * LOOK_COST)
    start = (bit(START) | sight(START, W, ping), index[START])
    cost_of = {start: 0}
    parent = {start: None}
    tie = itertools.count()
    heap = [(estimate(*start), next(tie), start)]
    while heap:
        _, _, state = heapq.heappop(heap)
        seen, at = state
        cost = cost_of[state]
        if seen == full and at == home:
            return cost / 2, path(state, parent)
        cell = cells[at]
        for d in range(4):
            look = sight(cell, d, ping)
            moves = [(look_cost, seen | look, at, ("look", d))] if seen | look != seen else []
            to = step(*cell, d)
            if to:
                moves.append((2, seen | look | bit(to) | sight(to, d, ping), index[to], ("move", d)))
            for extra, s2, at2, how in moves:
                nxt = (s2, at2)
                if cost + extra < cost_of.get(nxt, 1 << 30):
                    cost_of[nxt] = cost + extra
                    parent[nxt] = (state, how)
                    heapq.heappush(heap, (cost + extra + estimate(s2, at2), next(tie), nxt))
    return None


def path(state, parent):
    steps = []
    while parent[state]:
        state, how = parent[state]
        steps.append(how)
    return steps[::-1]


def route_text(steps):
    """The route in maze_map.h format: cell, looks relative to the heading on
    arrival, then the action on leaving relative to it."""
    entries = []
    cell, heading, looks = START, W, ""
    # The run treats the robot as having come in heading north, then turned
    # left on the start cell
    arrival = N
    for kind, d in steps:
        rel = (d - arrival) % 4
        if kind == "look":
            looks += "?rul"[rel]
            continue
        entries.append(f"{cell[0] + 1}{cell[1] + 1}{looks}{'SRUL'[rel]}")
        looks = ""
        cell, arrival = step(*cell, d), d
    entries.append(f"{cell[0] + 1}{cell[1] + 1}X")
    return " ".join(entries)


if __name__ == "__main__":
    pings = [int(a) for a in sys.argv[1:]] or [2, 3, 4, 5]
    # Each ping distance is a separate search, one process each
    with multiprocessing.Pool(len(pings)) as pool:
        results = pool.map(solve, pings)
    for ping, (cost, steps) in zip(pings, results):
        moves = sum(1 for k, _ in steps if k == "move")
        looks = len(steps) - moves
        cells = {START}
        cell = START
        for k, d in steps:
            if k == "move":
                cell = step(*cell, d)
                cells.add(cell)
        print(f"ping {ping} cells: {moves} moves, {looks} looks, drives through {len(cells)} cells")
        print("  " + route_text(steps))
