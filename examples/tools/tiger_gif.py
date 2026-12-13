"""Make a GIF of a tiger episode that the tiger example wrote.

tiger writes tiger.csv, a row per step: t,tiger,belief_left,action,observation,
reward, with tiger 0 left or 1 right, belief_left the probability the agent
gives to the tiger being left before it acts, action 0 listen, 1 open left,
2 open right, and observation 0 hear left, 1 hear right, 2 nothing.

The GIF shows the two doors, where the tiger is (which the agent does not
know), the belief as a bar, what the agent did and heard, and the sum of the rewards.

Usage: python tiger_gif.py tiger.csv --out tiger.gif [--steps 30]

Needs imageio and Pillow.
"""
import argparse
import csv

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw

WIDTH, HEIGHT = 520, 260
ACTIONS = ["listens", "opens the left door", "opens the right door"]
HEARD = ["hears the tiger left", "hears the tiger right", ""]


def draw(row, total):
    image = Image.new("RGB", (WIDTH, HEIGHT), "white")
    d = ImageDraw.Draw(image)
    tiger = int(row["tiger"])
    action = int(row["action"])
    reward = float(row["reward"])

    # the doors; the one opened is drawn open, with what was behind it
    for door, x in ((0, 90), (1, 300)):
        opened = action == door + 1
        box = [x, 40, x + 130, 150]
        d.rectangle(box, fill="#ffffff" if opened else "#8c6d46", outline="#333333", width=3)
        d.text((x + 40, 155), "left door" if door == 0 else "right door", fill="black")
        behind = "tiger" if tiger == door else "treasure"
        colour = "#d62728" if behind == "tiger" else "#c9a227"
        if opened:
            d.text((x + 45, 88), behind, fill=colour)
        else:
            d.text((x + 45, 88), behind, fill="#b39874")  # faint: the agent does not see it

    # the belief: the tiger is left with probability b
    b = float(row["belief_left"])
    left, right, top = 90, 430, 185
    d.rectangle([left, top, right, top + 14], outline="#333333")
    d.rectangle([left, top, left + b * (right - left), top + 14], fill="#ff7f0e")
    d.text((left, top + 18), f"belief the tiger is left: {b:.3f}", fill="black")

    d.text((10, 8), f"t = {int(row['t'])}: the agent {ACTIONS[action]}", fill="black")
    heard = HEARD[int(row["observation"])]
    if heard:
        d.text((10, 22), f"and {heard}", fill="#555555")
    d.text((330, 8), f"reward {reward:+.0f}   total {total:+.0f}",
           fill="#2ca02c" if reward > 0 else ("#d62728" if reward < -1 else "black"))
    return np.asarray(image)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv")
    parser.add_argument("--out", default="tiger.gif")
    parser.add_argument("--steps", type=int, default=30)
    parser.add_argument("--duration", type=float, default=0.7, help="seconds a frame")
    args = parser.parse_args()
    with open(args.csv) as f:
        rows = list(csv.DictReader(f))[: args.steps]
    frames = []
    total = 0.0
    for row in rows:
        total += float(row["reward"])
        frames.append(draw(row, total))
    imageio.mimsave(args.out, frames, duration=args.duration, loop=0)
    print(f"{args.out}: {len(frames)} frames")


if __name__ == "__main__":
    main()
