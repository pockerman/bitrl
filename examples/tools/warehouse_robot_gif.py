"""Make a GIF of warehouse robot episodes that the warehouse_robot example wrote.

warehouse_robot writes warehouse_map.csv, the floor, the shelves and walls, a box a row, and the
goal: kind,x0,y0,x1,y1 (for the goal x, y and its radius). For the first test episode of each
agent it writes a CSV, a row per step for the pose and, for an agent with a particle filter, a
row for each of 200 particles: step,kind,x,y,yaw, kind being pose or particle.

The GIF has a panel for each episode given, one above the other: the warehouse from above, the
goal in gold, the robot in green with the way it came, and the particles in grey. An episode that
ends first stays on its last frame.

Usage: python warehouse_robot_gif.py gru.csv filter_3000.csv --title "GRU" \
           --title "Filter" --out warehouse_robot.gif [--map warehouse_map.csv]

Needs imageio and Pillow.
"""
import argparse
import csv
import math
from collections import defaultdict

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw

SCALE = 70  # pixels per metre
MARGIN = 14
TOP = 26  # room for the title


def read_map(path):
    floor, boxes, goal = None, [], None
    for r in csv.DictReader(open(path)):
        values = [float(r[k]) for k in ("x0", "y0", "x1", "y1")]
        if r["kind"] == "floor":
            floor = values
        elif r["kind"] == "box":
            boxes.append(values)
        else:
            goal = values[:3]
    return floor, boxes, goal


def read_episode(path):
    poses, particles = [], defaultdict(list)
    for r in csv.DictReader(open(path)):
        p = (float(r["x"]), float(r["y"]), float(r["yaw"]))
        if r["kind"] == "pose":
            poses.append(p)
        else:
            particles[int(r["step"])].append(p)
    return poses, particles


def panel(world, title, poses, particles, t):
    floor, boxes, goal = world
    width, height = floor[2], floor[3]
    w = int(width * SCALE) + 2 * MARGIN
    h = int(height * SCALE) + 2 * MARGIN + TOP
    image = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(image)

    def px(x, y):
        return MARGIN + x * SCALE, TOP + MARGIN + (height - y) * SCALE

    d.rectangle([px(0, height), px(width, 0)], outline="#333333", width=3)
    for x0, y0, x1, y1 in boxes:
        d.rectangle([px(x0, y1), px(x1, y0)], fill="#8c6d46")
    gx, gy = px(goal[0], goal[1])
    gr = goal[2] * SCALE
    d.ellipse([gx - gr, gy - gr, gx + gr, gy + gr], fill="#f2d06b")

    step = min(t, len(poses) - 1)
    trail = [px(x, y) for x, y, _ in poses[: step + 1]]
    if len(trail) > 1:
        d.line(trail, fill="#2ca02c", width=2)
    for x, y, yaw in particles.get(step, []):
        cx, cy = px(x, y)
        hx, hy = px(x + 0.1 * math.cos(yaw), y + 0.1 * math.sin(yaw))
        d.line([(cx, cy), (hx, hy)], fill="#888888", width=1)
        d.ellipse([cx - 1.5, cy - 1.5, cx + 1.5, cy + 1.5], fill="#555555")
    x, y, yaw = poses[step]
    cx, cy = px(x, y)
    r = 0.25 * SCALE
    d.ellipse([cx - r, cy - r, cx + r, cy + r], outline="#2ca02c", width=3)
    hx, hy = px(x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw))
    d.line([(cx, cy), (hx, hy)], fill="#2ca02c", width=3)

    status = "at the goal" if step == len(poses) - 1 and math.hypot(x - goal[0], y - goal[1]) < goal[2] else ""
    d.text((MARGIN, 6), f"{title}    step {step}  {status}", fill="black")
    return np.asarray(image)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("episodes", nargs="+")
    parser.add_argument("--title", action="append", default=[])
    parser.add_argument("--map", default="warehouse_map.csv")
    parser.add_argument("--out", default="warehouse_robot.gif")
    parser.add_argument("--every", type=int, default=1, help="draw every n-th step")
    args = parser.parse_args()

    world = read_map(args.map)
    episodes = [read_episode(p) for p in args.episodes]
    titles = args.title + [p for p in args.episodes[len(args.title):]]
    n = max(len(poses) for poses, _ in episodes)
    frames = []
    for t in list(range(0, n, args.every)) + [n - 1] * 10:  # hold the end
        panels = [panel(world, title, poses, particles, t)
                  for (poses, particles), title in zip(episodes, titles)]
        frames.append(np.vstack(panels))
    imageio.mimsave(args.out, frames, duration=0.12, loop=0)
    print(f"{args.out}: {len(frames)} frames")


if __name__ == "__main__":
    main()
