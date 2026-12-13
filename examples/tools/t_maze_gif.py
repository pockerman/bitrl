"""Make a GIF of the T-maze episodes that the t_maze example wrote.

t_maze writes t_maze.csv, a row per step: window,episode,t,goal,position,action,
return. window is k, the observations the policy sees; episode is 0 or 1, the
goal north or south; position goes from 0 at the sign to the length of the
corridor at the junction, and one more after the agent went north or south.

The GIF has a panel for each window, one above the other. Each shows the
episode with the goal north, then the one with it south: the maze, the goal in
gold, the sign at the start, the agent, and in blue the cells of the
observations the policy sees.

Usage: python t_maze_gif.py t_maze.csv --out t_maze.gif

Needs imageio and Pillow.
"""
import argparse
import csv

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw

WIDTH, HEIGHT = 640, 170
CELL = 40
LEFT, MIDDLE = 40, 95   # the left of the corridor and the middle of it, in pixels
HOLD = 4                # frames an episode's end stays


def cell_box(x, y):
    """The box of the cell x along the corridor, y = 0 in it, -1 north, 1 south."""
    left = LEFT + x * CELL
    top = MIDDLE - CELL / 2 + y * CELL
    return [left, top, left + CELL, top + CELL]


def where(row, length):
    """The cell of the agent: along the corridor, or at the north or south end."""
    p = int(row["position"])
    if p <= length:
        return p, 0
    return length, -1 if row["action"] == "north" else 1


def draw(rows, i, length, k):
    row = rows[i]
    image = Image.new("RGB", (WIDTH, HEIGHT), "white")
    d = ImageDraw.Draw(image)
    north = row["goal"] == "north"

    # the cells of the observations the policy sees: this one and the k - 1 before
    seen = {where(r, length) for r in rows[max(0, i - k + 1): i + 1]}
    cells = [(x, 0) for x in range(length + 1)] + [(length, -1), (length, 1)]
    for x, y in cells:
        goal = (x, y) == (length, -1 if north else 1)
        fill = "#f4c542" if goal else "#eeeeee"
        if (x, y) in seen:
            fill = "#9ecae1" if not goal else "#c6b850"
        d.rectangle(cell_box(x, y), fill=fill, outline="#555555", width=2)
    # the sign
    box = cell_box(0, 0)
    d.text((box[0] + 15, box[1] + 13), "N" if north else "S", fill="black")

    # the agent
    x, y = where(row, length)
    b = cell_box(x, y)
    d.ellipse([b[0] + 10, b[1] + 10, b[2] - 10, b[3] - 10], fill="#08306b")

    d.text((10, 8), f"sees the last {k} observation{'s' if k > 1 else ''}", fill="black")
    status = f"goal {row['goal']}   step {int(row['t'])}"
    d.text((LEFT + (length + 2) * CELL, MIDDLE - 8), status, fill="black")
    if i == len(rows) - 1:
        reached = float(row["return"]) > 0
        d.text((LEFT + (length + 2) * CELL, MIDDLE + 10),
               "reached the goal" if reached else "went the wrong way",
               fill="#2ca02c" if reached else "#d62728")
    return np.asarray(image)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv")
    parser.add_argument("--out", default="t_maze.gif")
    parser.add_argument("--duration", type=float, default=0.25, help="seconds a frame")
    args = parser.parse_args()

    runs = {}
    with open(args.csv) as f:
        for r in csv.DictReader(f):
            runs.setdefault(int(r["window"]), {}).setdefault(int(r["episode"]), []).append(r)
    length = max(int(r["position"]) for w in runs.values() for e in w.values() for r in e) - 1

    # each panel: the first episode, held, then the second, held
    panels = []
    for k in sorted(runs):
        frames = []
        for e in sorted(runs[k]):
            rows = runs[k][e]
            frames += [draw(rows, i, length, k) for i in range(len(rows))]
            frames += [frames[-1]] * HOLD
        panels.append(frames)
    longest = max(len(p) for p in panels)
    line = np.full((2, WIDTH, 3), 170, dtype=np.uint8)
    out = []
    for i in range(longest):
        stacked = []
        for p in panels:
            if stacked:
                stacked.append(line)
            stacked.append(p[min(i, len(p) - 1)])
        out.append(np.vstack(stacked))
    imageio.mimsave(args.out, out, duration=args.duration, loop=0)
    print(f"{args.out}: {len(out)} frames")


if __name__ == "__main__":
    main()
