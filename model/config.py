"""Shared numeric robot.cfg reader for the offline model tools."""

import pathlib

PARAM_KEYS = (
    "wheel_mass",
    "wheel_radius",
    "wheel_inertia",
    "body_mass",
    "body_com_height",
    "body_inertia",
    "gravity",
)


def read_config(path):
    """Read key = number lines, # comments and last-value-wins overrides."""
    values = {}
    for number, line in enumerate(
        pathlib.Path(path).read_text().splitlines(), start=1
    ):
        line = line.split("#", 1)[0]
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        if not key:
            raise ValueError(f"{path}:{number}: empty config key")
        try:
            values[key] = float(value)
        except ValueError as exc:
            raise ValueError(
                f"{path}:{number}: invalid numeric value for {key}"
            ) from exc
    return values
