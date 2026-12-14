"""Draws a route over the maze from lib/maze/maze_map.h and saves it as a PNG.

    python3 tools/draw_route.py ROUTE PING OUT.png [TITLE]

ROUTE is in the format of maze_map.h. Cells the robot drives through are
green, cells it only sees with the ultrasonic (up to PING cells ahead) are
blue. Each move is an arrow, coloured from the start of the run to the end;
moves along the same edge again are drawn side by side. Looks are dashed.
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyArrowPatch, Patch

sys.path.insert(0, str(Path(__file__).parent))
from search_route import COLS, DC, DR, N, E, S, W, ROWS, START, bit, grid, sight, step, wall

route_text, ping, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
title = sys.argv[4] if len(sys.argv) > 4 else f"Search route, ping {ping} cells"


def turn(heading, action):
    return (heading + {"S": 0, "R": 1, "U": 2, "L": 3, "X": 0}[action]) % 4


# Walk the route as maze_run does: in on the start cell heading north
heading = N
moves, looks = [], []
driven = seen = 0
for entry in route_text.split():
    cell = (int(entry[0]) - 1, int(entry[1]) - 1)
    driven |= bit(cell)
    seen |= sight(cell, heading, ping)
    for ch in entry[2:-1]:
        d = turn(heading, {"l": "L", "r": "R", "u": "U"}[ch])
        looks.append((cell, d))
        seen |= sight(cell, d, ping)
    action = entry[-1]
    if action == "X":
        break
    heading = turn(heading, action)
    seen |= sight(cell, heading, ping)
    moves.append((cell, heading))
seen &= ~driven
full = (1 << ROWS * COLS) - 1

fig, ax = plt.subplots(figsize=(9, 9.6))
ax.set_aspect("equal")
ax.invert_yaxis()
ax.axis("off")


def xy(cell):
    return cell[1] + 0.5, cell[0] + 0.5


for r in range(ROWS):
    for c in range(COLS):
        b = bit((r, c))
        face = "#cfeccc" if driven & b else "#cfe0f6" if seen & b else "#f6d0d0"
        ax.add_patch(Rectangle((c, r), 1, 1, color=face, zorder=0))
        mark = grid[2 * r + 1][4 * c + 5]
        if mark != " ":
            ax.text(c + 0.85, r + 0.85, mark, ha="center", va="center", fontsize=11,
                    color="#444", weight="bold")
        ax.text(c + 0.1, r + 0.12, f"{r + 1}{c + 1}", fontsize=7, color="#888", va="center")
        for d in range(4):
            if not wall(r, c, d):
                continue
            if d == N:
                ax.plot([c, c + 1], [r, r], color="black", lw=3.5, zorder=3)
            elif d == S:
                ax.plot([c, c + 1], [r + 1, r + 1], color="black", lw=3.5, zorder=3)
            elif d == W:
                ax.plot([c, c], [r, r + 1], color="black", lw=3.5, zorder=3)
            else:
                ax.plot([c + 1, c + 1], [r, r + 1], color="black", lw=3.5, zorder=3)

cmap = plt.get_cmap("viridis")
passes = {}
for i, (cell, d) in enumerate(moves):
    edge = frozenset((cell, step(*cell, d)))
    k = passes.get(edge, 0)
    passes[edge] = k + 1
    # Side by side: offset each pass across the edge
    shift = (k - 0.5) * 0.22
    ox, oy = -DR[d] * shift, DC[d] * shift
    (x0, y0), (x1, y1) = xy(cell), xy(step(*cell, d))
    ax.add_patch(FancyArrowPatch((x0 + ox, y0 + oy), (x1 + ox, y1 + oy), arrowstyle="-|>",
                                 mutation_scale=11, lw=2, color=cmap(i / len(moves)),
                                 shrinkA=6, shrinkB=6, zorder=4))

for cell, d in looks:
    x0, y0 = xy(cell)
    reach = 0
    c2 = cell
    while reach < ping and step(*c2, d):
        c2 = step(*c2, d)
        reach += 1
    ax.annotate("", xy=(x0 + DC[d] * (reach + 0.3), y0 + DR[d] * (reach + 0.3)), xytext=(x0, y0),
                arrowprops=dict(arrowstyle="->", ls="--", color="#c0392b", lw=1.6), zorder=5)

sx, sy = xy(START)
ax.plot(sx, sy, "o", color="black", ms=9, zorder=6)
ax.annotate("exit", xy=(sx, ROWS + 0.35), ha="center", fontsize=9)

sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(1, len(moves)))
bar = fig.colorbar(sm, ax=ax, orientation="horizontal", fraction=0.035, pad=0.04)
bar.set_label("move number")
ax.legend(handles=[Patch(color="#cfeccc", label="driven through"),
                   Patch(color="#cfe0f6", label=f"seen by ultrasonic (≤ {ping} cells)"),
                   Patch(color="#f6d0d0", label="not seen")]
          + [plt.Line2D([], [], color="#c0392b", ls="--", label="look")],
          loc="upper center", bbox_to_anchor=(0.5, 1.07), ncol=4, frameon=False, fontsize=9)
unseen = bin(full & ~(driven | seen)).count("1")
ax.set_title(f"{title}: {len(moves)} moves, {len(looks)} looks, "
             f"{bin(driven).count('1')} cells driven, {unseen} unseen", pad=34)
fig.savefig(out, dpi=150, bbox_inches="tight")
