"""Animate a MiniRobi CSV log: wheel as a circle, body as a pole.

usage: python3 viz/animate.py <log.csv> [--speed 0.25] [--fixed]
                              [--save out.gif]
"""
import argparse

import matplotlib

import numpy as np


def read_log(path):
    params = {}
    n_header = 0
    with open(path) as f:
        for line in f:
            if not line.startswith("#"):
                break
            key, value = line[1:].split("=")
            params[key.strip()] = float(value)
            n_header += 1
    data = np.genfromtxt(path, delimiter=",", names=True, skip_header=n_header)
    return params, data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--save", help="write a .gif instead of opening a window")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument(
        "--speed",
        type=float,
        default=1.0,
        help="playback speed, 0.25 = 4x slow motion",
    )
    ap.add_argument(
        "--fixed",
        action="store_true",
        help="fixed camera instead of following the robot",
    )
    args = ap.parse_args()
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    params, d = read_log(args.log)
    r = params["wheel_radius"]
    l = params["body_com_height"]
    pole_len = 2.0 * l  # drawn as a uniform rod; the CoM sits at its middle
    t, x, th = d["t"], d["x"], d["theta"]

    step = max(1, round(1.0 / (args.fps * (t[1] - t[0]))))
    frames = range(0, len(t), step)

    fig, ax = plt.subplots(figsize=(7, 4))
    margin = pole_len + r
    ax.set_xlim(x.min() - margin, x.max() + margin)
    if not args.fixed:
        ax.set_xlim(-2 * margin, 2 * margin)
    ax.set_ylim(-0.02, 2 * r + pole_len + 0.02)
    ax.set_aspect("equal")
    ax.axhline(0.0, color="k", lw=1)
    ax.set_xlabel("x [m]")

    wheel = plt.Circle((0, r), r, fill=False, lw=2)
    ax.add_patch(wheel)
    spoke, = ax.plot([], [], lw=2)
    pole, = ax.plot([], [], lw=4, color="C1", solid_capstyle="round")
    com, = ax.plot([], [], "o", color="C3")
    label = ax.text(0.02, 0.92, "", transform=ax.transAxes)

    def draw(i):
        phi = x[i] / r  # rolling without slipping
        axle = np.array([x[i], r])
        wheel.center = axle
        # Rolling forward turns the wheel clockwise: a spoke that starts
        # pointing down swings backwards (towards -x).
        spoke.set_data(
            [axle[0], axle[0] - r * np.sin(phi)],
            [axle[1], axle[1] - r * np.cos(phi)],
        )
        direction = np.array([np.sin(th[i]), np.cos(th[i])])
        tip = axle + pole_len * direction
        pole.set_data([axle[0], tip[0]], [axle[1], tip[1]])
        c = axle + l * direction
        com.set_data([c[0]], [c[1]])
        if not args.fixed:
            ax.set_xlim(x[i] - 2 * margin, x[i] + 2 * margin)
        label.set_text(
            f"t = {t[i]:.2f} s   theta = {np.degrees(th[i]):.1f} deg"
            f"   v = {d['x_dot'][i]:.2f} m/s"
        )
        return wheel, spoke, pole, com, label

    anim = FuncAnimation(
        fig,
        draw,
        frames=frames,
        interval=1000 / (args.fps * args.speed),
        blit=False,
        repeat=False,
    )
    if args.save:
        anim.save(args.save, writer=PillowWriter(fps=args.fps * args.speed))
        print(f"saved {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
