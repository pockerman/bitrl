"""Make a GIF of demonstrations on the grid of terrain that the inverse RL examples use.

The examples write the map, a line a row (. road, g grass, w water, # a wall, S a start,
G the goal), and demonstrations as Demonstrations::save_csv writes them:
episode,step,state,action,reward, a row a state, the state numbered row by
row, with no action and no reward on the last state of an episode.

The GIF has a panel for each set of demonstrations given, side by side. Each
panel plays the same episodes, the ones --episodes lists, one after the other:
the agent, and the cells it has entered so far in this episode.

Usage: python feature_grid_gif.py feature_grid_map.txt \
           --demonstrations expert_demonstrations.csv --title "the expert" \
           --demonstrations goal_only_demonstrations.csv --title "only the goal" \
           --episodes 0,1,8,2 --out expert_demonstrations.gif

Needs imageio and Pillow.
"""
import argparse
import csv

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw

CELL = 34
COLOURS = {".": "#d9d4c7", "S": "#d9d4c7", "g": "#8cc084", "w": "#5b8fd6", "G": "#e8b730", "#": "#4a4a4a"}
TRAIL = "#c0392b"
HOLD = 4


def read_map(path):
    with open(path) as f:
        return [line.rstrip("\n") for line in f if line.strip()]


def read_episodes(path):
    episodes = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            episodes.setdefault(int(row["episode"]), []).append(int(row["state"]))
    return [episodes[k] for k in sorted(episodes)]


def draw_panel(d, m, left, top, title, states, t):
    cols = len(m[0])
    d.text((left, top - 22), title, fill="black")
    for r, line in enumerate(m):
        for c, cell in enumerate(line):
            box = [left + c * CELL, top + r * CELL, left + (c + 1) * CELL - 1, top + (r + 1) * CELL - 1]
            d.rectangle(box, fill=COLOURS[cell])
            if cell == "S":
                d.text((box[0] + 12, box[1] + 10), "S", fill="black")
    # the cells entered so far, joined
    points = [(left + (s % cols) * CELL + CELL // 2, top + (s // cols) * CELL + CELL // 2)
              for s in states[: t + 1]]
    if len(points) > 1:
        d.line(points, fill=TRAIL, width=3)
    x, y = points[-1]
    d.ellipse([x - 9, y - 9, x + 9, y + 9], fill="black")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("map")
    parser.add_argument("--demonstrations", action="append", required=True)
    parser.add_argument("--title", action="append")
    parser.add_argument("--episodes", default="0,1,2,3", help="the episodes to play, by number")
    parser.add_argument("--out", default="feature_grid.gif")
    args = parser.parse_args()

    m = read_map(args.map)
    titles = args.title or args.demonstrations
    chosen = [int(e) for e in args.episodes.split(",")]
    sets = []
    for path in args.demonstrations:
        episodes = read_episodes(path)
        sets.append([episodes[e] for e in chosen if e < len(episodes)])
    rows, cols = len(m), len(m[0])
    panel_w, panel_h = cols * CELL, rows * CELL
    width = len(sets) * (panel_w + 20) + 20
    height = panel_h + 70

    frames = []
    for e in range(len(chosen)):
        length = max(len(s[e]) for s in sets if e < len(s))
        for t in range(length + HOLD):
            image = Image.new("RGB", (width, height), "white")
            d = ImageDraw.Draw(image)
            for k, (episodes, title) in enumerate(zip(sets, titles)):
                if e >= len(episodes):
                    continue
                states = episodes[e]
                draw_panel(d, m, 20 + k * (panel_w + 20), 40, title, states, min(t, len(states) - 1))
            d.text((20, height - 22), f"episode {chosen[e]}", fill="black")
            frames.append(np.asarray(image))
    imageio.mimsave(args.out, frames, duration=0.15, loop=0)


if __name__ == "__main__":
    main()
