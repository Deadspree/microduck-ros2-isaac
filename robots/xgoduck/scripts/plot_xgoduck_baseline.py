#!/usr/bin/env python3
"""Plot the recorded physics trajectory and yaw response from nominal trials."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise ValueError("Choose a new plot path")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), layout="constrained")
    colors = dict(stand="#737373", walk="#1976d2", stop="#388e3c", turn="#c62828", arc="#7b1fa2")
    for scenario, color in colors.items():
        trace = json.loads((args.directory / f"nominal-{scenario}.json").read_text())["trace"]
        xyz = np.array([s["xyz_m"] for s in trace])
        axes[0].plot(xyz[:, 0], xyz[:, 1], label=scenario, color=color, linewidth=2)
        axes[0].scatter(*xyz[-1, :2], color=color, s=22)
        if scenario in ("turn", "arc"):
            time = np.array([s["time_s"] for s in trace])
            yaw = np.rad2deg([s["yaw_rad"] for s in trace])
            # Align at the last stationary sample to show commanded turn response.
            origin = next(i for i, s in enumerate(trace) if any(s["command"])) - 1
            axes[1].plot(time, yaw-yaw[origin], label=scenario, color=color, linewidth=2)
            if scenario == "turn":
                requested = np.rad2deg(np.cumsum([s["command"][2]*.02 for s in trace]))
                axes[1].plot(time, requested, "--", color="#333333", label="requested yaw")
    axes[0].set(title="Measured paths", xlabel="World X (m)", ylabel="World Y (m)", aspect="equal")
    axes[1].set(title="Turn response: in place versus walking", xlabel="Simulation time (s)", ylabel="Yaw change (degrees)")
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(frameon=False)
    fig.suptitle("XGO Duck — CPU MuJoCo baseline (ideal sensors)", fontsize=14)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=160)
    plt.close(fig)
    print(args.output)


if __name__ == "__main__":
    main()
