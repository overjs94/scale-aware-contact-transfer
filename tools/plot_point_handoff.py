"""Compare two IPOPT panel handoffs from raw contact force exports or the archived window."""

import argparse
from pathlib import Path

import numpy as np


def export(knot, tracking, path):
    def window(csv):
        data = np.genfromtxt(csv, names=True, delimiter=",")
        t = data["time_s"]
        keep = (t >= 21.74) & (t <= 22.06)
        return np.column_stack(
            [data[f][keep] for f in ("time_s", "edge_grip_normal_N", "environment_vertical_N")]
        )

    a, b = window(knot), window(tracking)
    if (
        a.shape != (321, 3)
        or not np.array_equal(a[:, 0], b[:, 0])
        or not np.allclose(np.diff(a[:, 0]), 0.001)
    ):
        raise ValueError("Expected the same 1 ms clock around the transfer")
    np.savetxt(
        path,
        np.column_stack((a, b[:, 1:])),
        delimiter=",",
        fmt="%.12g",
        comments="",
        header="time_s,knot_edge_N,knot_support_N,tracking_edge_N,tracking_support_N",
    )


def plot(path):
    import matplotlib.pyplot as plt

    data = np.loadtxt(path, delimiter=",", skiprows=1)
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(9.6, 5.5))
    ink = "#17334a"
    colors = ["#00756a", "#b94518"]
    fig.subplots_adjust(left=0.11, right=0.965, bottom=0.13, top=0.78, hspace=0.27)
    fig.text(0.046, 0.918, "Panel load transfer to the jig", fontsize=18, fontweight="bold", color=ink)
    fig.text(
        0.047,
        0.863,
        "IPOPT   /   Source margin ON   /   Local −Z pulse   /   1 ms MuJoCo samples",
        color=ink,
        fontsize=10,
    )
    for i, (ax, name) in enumerate(
        zip(axes, ["Edge tool normal (N)", "Jig vertical force (N)"], strict=True)
    ):
        ax.grid(axis="y", color="#d9e1e6", lw=0.65)
        ax.set_axisbelow(True)
        ax.spines[["top", "left", "right"]].set_visible(False)
        ax.spines["bottom"].set_color("#d9e1e6")
        ax.set_ylabel(name, color=ink, fontsize=10, labelpad=9)
        ax.tick_params(length=0, pad=6, colors=ink, labelsize=9)
        for j, label in enumerate(["Knot", "Tracking"]):
            ax.plot(data[:, 0], data[:, 1 + i + 2 * j], lw=1.6, label=label, color=colors[j])
        ax.set_ylim(bottom=-1)
        ax.set_xlim(21.74, 22.06)
        ax.set_xticks(np.arange(21.75, 22.051, 0.05))
    axes[0].axhline(40, color=ink, lw=1, ls="--")
    axes[0].set_ylim(-1, 51)
    axes[0].text(22.053, 41.8, "40 N limit", ha="right", color=ink, fontsize=9)
    idx = data[:, 3].argmax()
    axes[0].scatter(data[idx, 0], data[idx, 3], color=colors[1], s=22, zorder=4)
    axes[0].text(
        data[idx, 0] + 0.006,
        data[idx, 3] + 1,
        f"{data[idx, 3]:.2f} N at {data[idx, 0]:.3f} s",
        color=colors[1],
        fontsize=9,
        fontweight="bold",
    )
    axes[0].legend(
        loc="lower right", bbox_to_anchor=(1.0, 1.04), frameon=False, ncol=2, labelcolor=ink, fontsize=10
    )
    axes[1].set_xlabel("Simulation time (s)", color=ink, labelpad=8)
    fig.savefig(path.with_suffix(".png"), dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("path", type=Path)
    cli.add_argument("--forces", nargs=2, type=Path, metavar=("KNOT_CSV", "TRACKING_CSV"))
    args = cli.parse_args()
    if args.forces:
        export(*args.forces, args.path)
    plot(args.path)
