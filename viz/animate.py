"""Animate a MiniRobi CSV log: wheel as a circle, body as a pole.

usage: python3 viz/animate.py <log.csv> [--speed 0.25] [--fixed]
                              [--save out.gif] [--no-plots]
       python3 viz/animate.py <log.csv> --plot-only --save-plots out.png
"""
import argparse

import matplotlib

import numpy as np

from plots import (
    SIGNALS, plot_signals, populate_signals, read_log, save_figure,
)


def create_animation(params, d, fps=30, speed=1.0, fixed=False,
                     show_plots=True):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    r = params["wheel_radius"]
    l = params["body_com_height"]
    pole_len = 2.0 * l  # drawn as a uniform rod; the CoM sits at its middle
    t, x, th = d["t"], d["x"], d["theta"]

    targets = np.arange(t[0], t[-1], speed / fps)
    # Repeated samples preserve slow playback below the logged sample rate.
    frames = np.searchsorted(t, targets).tolist()
    if not frames or frames[-1] != len(t) - 1:
        frames.append(len(t) - 1)

    time_axes = []
    if show_plots:
        fig = plt.figure(figsize=(13, 9), constrained_layout=True)
        grid = fig.add_gridspec(5, 2, width_ratios=(1.1, 1.8))
        ax = fig.add_subplot(grid[:, 0])
        for row in range(5):
            shared = time_axes[0] if time_axes else None
            time_axes.append(fig.add_subplot(grid[row, 1], sharex=shared))
        populate_signals(time_axes, [("Simulation", params, d)])
        for time_ax in time_axes[:-1]:
            time_ax.tick_params(labelbottom=False)
    else:
        fig, ax = plt.subplots(figsize=(7, 4), constrained_layout=True)
    margin = pole_len + r
    view_half_width = margin if show_plots else 2 * margin
    ax.set_xlim(x.min() - margin, x.max() + margin)
    if not fixed:
        ax.set_xlim(-view_half_width, view_half_width)
    ax.set_ylim(-0.02, 2 * r + pole_len + 0.02)
    ax.set_aspect("equal")
    ax.axhline(0.0, color="k", lw=1)
    ax.set_xlabel("x [m]")
    ax.set_title("MiniRobi replay")

    wheel = plt.Circle((0, r), r, fill=False, lw=2)
    ax.add_patch(wheel)
    spoke, = ax.plot([], [], lw=2)
    pole, = ax.plot([], [], lw=4, color="C1", solid_capstyle="round")
    com, = ax.plot([], [], "o", color="C3")
    label = ax.text(
        0.02, 0.92, "", transform=ax.transAxes, fontsize=9, va="top",
    )
    cursors = [
        time_ax.axvline(t[0], color="k", lw=1)
        for time_ax in time_axes
    ]
    points = [time_ax.plot([], [], "o", color="C0", ms=5)[0]
              for time_ax in time_axes]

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
        if not fixed:
            ax.set_xlim(x[i] - view_half_width, x[i] + view_half_width)
        label.set_text(
            f"t = {t[i]:.2f} s   tilt = {np.degrees(th[i]):.1f} deg\n"
            f"v = {d['x_dot'][i]:.2f} m/s"
        )
        for cursor, point, field in zip(cursors, points, SIGNALS):
            cursor.set_xdata([t[i], t[i]])
            point.set_data([t[i]], [d[field][i]])
        return wheel, spoke, pole, com, label, *cursors, *points

    anim = FuncAnimation(
        fig, draw, frames=frames, interval=1000 / fps,
        blit=False, repeat=False,
    )
    return fig, anim


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--save", help="write a .gif instead of opening a window")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--no-plots", action="store_true",
                    help="show only the robot, without time-series plots")
    ap.add_argument("--plot-only", action="store_true",
                    help="show or save static time-series plots only")
    ap.add_argument("--save-plots", help="save static time-series plots (PNG)")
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
    if args.fps <= 0 or not np.isfinite(args.speed) or args.speed <= 0:
        ap.error("fps and speed must be positive and finite")
    if args.plot_only and args.save:
        ap.error("use --save-plots for static plots; --save writes a GIF")
    if args.save or (args.plot_only and args.save_plots):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import PillowWriter

    params, d = read_log(args.log)
    if args.plot_only or args.save_plots:
        fig, _ = plot_signals([("Simulation", params, d)])
        if args.save_plots:
            save_figure(fig, args.save_plots)
            print(f"saved {args.save_plots}")
        if args.plot_only:
            if not args.save_plots:
                plt.show()
            plt.close(fig)
            return
        plt.close(fig)

    fig, anim = create_animation(
        params, d, args.fps, args.speed, args.fixed, not args.no_plots,
    )
    if args.save:
        anim.save(args.save, writer=PillowWriter(fps=args.fps))
        print(f"saved {args.save}")
    else:
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    main()
