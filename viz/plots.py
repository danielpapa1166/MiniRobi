"""Shared CSV loading and time-series plots for replay and comparison."""

import pathlib

import numpy as np

SIGNALS = {
    "x": "Position [m]",
    "x_dot": "Velocity [m/s]",
    "theta": "Tilt [rad]",
    "theta_dot": "Pitch rate [rad/s]",
    "tau": "Torque [N m]",
}


def read_log(path):
    """Read the simulator's self-describing CSV, including one-row logs."""
    params = {}
    n_header = 0
    with open(path) as source:
        for line in source:
            if not line.startswith("#"):
                break
            key, value = line[1:].split("=", 1)
            params[key.strip()] = float(value)
            n_header += 1
    data = np.atleast_1d(np.genfromtxt(
        path, delimiter=",", names=True, skip_header=n_header,
    ))
    required = {"t", *SIGNALS}
    if not required.issubset(data.dtype.names or ()) or not data.size:
        raise ValueError(f"{path}: expected nonempty simulator CSV")
    for key in required | ({"v_cmd", "v_ref", "x_ref"} &
                           set(data.dtype.names)):
        if not np.all(np.isfinite(data[key])):
            raise ValueError(f"{path}: nonfinite {key} samples")
    if np.any(np.diff(data["t"]) <= 0):
        raise ValueError(f"{path}: timestamps must increase strictly")
    return params, data


def plot_signals(runs, fields=tuple(SIGNALS), columns=1, title=None):
    """Plot (label, params, samples) runs on shared, labelled time axes."""
    import matplotlib.pyplot as plt

    rows = (len(fields) + columns - 1) // columns
    fig, grid = plt.subplots(
        rows, columns, sharex=True, squeeze=False,
        figsize=(11, 7), constrained_layout=True,
    )
    axes = list(grid.flat)
    populate_signals(axes, runs, fields)
    for ax in axes[len(fields):]:
        ax.set_visible(False)
    for ax in grid[-1]:
        ax.set_xlabel("Time [s]")
    if title:
        fig.suptitle(title)
    return fig, axes[:len(fields)]


def populate_signals(axes, runs, fields=tuple(SIGNALS)):
    """Add traces, setpoints, push markers and the shared torque clamp."""
    for ax, field in zip(axes, fields):
        for index, (label, params, data) in enumerate(runs):
            style = "-" if index == 0 else "--"
            ax.plot(data["t"], data[field], style, label=label, lw=1.5)
            names = data.dtype.names
            if field == "x_dot" and "v_cmd" in names:
                ax.plot(data["t"], data["v_cmd"], ":", lw=1,
                        color=f"C{index}", alpha=0.6, label=f"{label} command")
            reference = "v_ref" if field == "x_dot" else "x_ref"
            if ((field == "x_dot" and "v_ref" in names) or
                (field == "x" and "x_ref" in names and
                 params.get("controller") == 3)):
                ax.plot(data["t"], data[reference], "-.", lw=1.1,
                        color=f"C{index}", label=f"{label} reference")
        params, data = runs[0][1:]
        ax.axhline(0, color="0.7", lw=0.7, zorder=0)
        push_keys = [key for key in params if key == "push_time" or
                     key.startswith("push_time_")]
        labelled_push = False
        for key in push_keys:
            suffix = key[len("push_time"):]
            push = params[key]
            if (params.get("push_theta_dot" + suffix, 0) != 0
                    and data["t"][0] <= push <= data["t"][-1]):
                ax.axvline(push, color="0.4", ls=":", lw=1,
                           label=None if labelled_push else "Push")
                labelled_push = True
        if field == "tau" and params.get("torque_limit", 0) > 0:
            limit = params["torque_limit"]
            for sign in (-1, 1):
                ax.axhline(
                    sign * limit, color="C3", ls=":", lw=1,
                    label="Torque clamp" if sign == 1 else None,
                )
        if (field == "x_dot" and params.get("controller") == 2
                and params.get("velocity_ref", 0) != 0
                and "v_ref" not in data.dtype.names):
            reference = np.where(
                data["t"] >= params.get("velocity_ref_time", 0),
                params["velocity_ref"], 0,
            )
            ax.plot(
                data["t"], reference, "k:", label="Velocity reference",
            )
        ax.set_ylabel(SIGNALS[field])
        ax.grid(True, alpha=0.25)
        ax.legend(loc="upper right", fontsize="small")
    axes[-1].set_xlabel("Time [s]")


def save_figure(fig, path):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=160)
