"""Make a GIF of hallway episodes that the hallway example wrote.

hallway writes hallway.csv, a row per step of the first episode of each agent:
agent,t,state,observation,action,b0,b1,...: the hidden state, what the agent
sensed, the action it took then (4 at the end), and its belief, the
probability of each state, before it acted. The states are the free cells of
the map, row by row.

The GIF has a panel for each agent given, side by side: the maze, each cell
shaded by the belief, the goal in gold, the agent where it really is, and what
it sensed.

Usage: python hallway_gif.py hallway.csv --agent qmdp --title QMDP \
           --agent pbvi --title PBVI --out hallway.gif

Needs imageio and Pillow.
"""
import argparse
import csv

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw

MAP = ["#########",
       "#.......#",
       "#.#.#.#.#",
       "#.#.#G#.#",
       "#########"]
CELL = 36
WIDTH, HEIGHT = 9 * CELL + 20, 5 * CELL + 90
ACTIONS = ["north", "east", "south", "west", ""]
WALLS = ["N", "E", "S", "W"]
HOLD = 3


def cells(m):
    return [(r, c) for r in range(len(m)) for c in range(len(m[0])) if m[r][c] != "#"]


def sensed(o):
    if o == 16:
        return "the goal"
    w = [WALLS[i] for i in range(4) if o >> i & 1]
    return "walls " + (" ".join(w) if w else "none")


def draw(row, title, m, where, last):
    image = Image.new("RGB", (WIDTH, HEIGHT), "white")
    d = ImageDraw.Draw(image)
    top, left = 50, 10
    b = [float(row[f"b{s}"]) for s in range(len(where))]
    index = {cell: s for s, cell in enumerate(where)}
    for r in range(len(m)):
        for c in range(len(m[0])):
            box = [left + c * CELL, top + r * CELL, left + (c + 1) * CELL, top + (r + 1) * CELL]
            if m[r][c] == "#":
                d.rectangle(box, fill="#555555")
                continue
            p = b[index[(r, c)]]
            shade = int(255 - 200 * p ** 0.5)  # the belief, as blue
            fill = (shade, shade, 255)
            d.rectangle(box, fill=fill, outline="#999999")
            if m[r][c] == "G":
                d.rectangle([box[0] + 3, box[1] + 3, box[2] - 3, box[3] - 3], outline="#c9a227",
                            width=3)
    r, c = where[int(row["state"])]
    x, y = left + c * CELL + CELL / 2, top + r * CELL + CELL / 2
    d.ellipse([x - 9, y - 9, x + 9, y + 9], fill="#d62728")

    d.text((10, 8), title, fill="black")
    d.text((10, 24), f"step {row['t']}: senses {sensed(int(row['observation']))}", fill="black")
    a = int(row["action"])
    below = top + len(m) * CELL + 8
    if a < 4:
        d.text((10, below), f"belief in the most likely cell {max(b):.2f}; goes {ACTIONS[a]}",
               fill="black")
    elif last:
        d.text((10, below), f"reached the goal in {row['t']} steps", fill="#2ca02c")
    return np.asarray(image)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv")
    parser.add_argument("--agent", action="append", required=True)
    parser.add_argument("--title", action="append", required=True)
    parser.add_argument("--out", default="hallway.gif")
    parser.add_argument("--duration", type=float, default=0.9, help="seconds a frame")
    args = parser.parse_args()
    if len(args.agent) != len(args.title):
        parser.error("give a title for each agent")

    episodes = {a: [] for a in args.agent}
    with open(args.csv) as f:
        for row in csv.DictReader(f):
            if row["agent"] in episodes:
                episodes[row["agent"]].append(row)
    where = cells(MAP)
    longest = max(len(e) for e in episodes.values()) + HOLD
    line = np.full((HEIGHT, 2, 3), 170, dtype=np.uint8)
    frames = []
    for i in range(longest):
        panels = []
        for agent, title in zip(args.agent, args.title):
            rows = episodes[agent]
            j = min(i, len(rows) - 1)
            if panels:
                panels.append(line)
            panels.append(draw(rows[j], title, MAP, where, j == len(rows) - 1))
        frames.append(np.hstack(panels))
    imageio.mimsave(args.out, frames, duration=args.duration, loop=0)
    print(f"{args.out}: {len(frames)} frames")


if __name__ == "__main__":
    main()
