"""Plot the complete strength sweep and a raw common-load example."""

import argparse
import json
from pathlib import Path

import numpy as np


def plot(folder):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import ScalarFormatter

    table = json.loads((folder / "sweep.json").read_text())
    pairs = sorted(table["pairs"], key=lambda row: row["on"]["name"])
    values = np.genfromtxt(folder / "full/corner15/ipopt/dwell.csv", delimiter=",", names=True)
    if len(values) != 1801 or not np.allclose(
        values["time_s"], np.arange(2100, 3901) / 1000, atol=1e-9, rtol=0
    ):
        raise ValueError("Missing native measurements")
    ink = "#163347"
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.7), gridspec_kw={"width_ratios": [1.22, 1]})
    fig.subplots_adjust(left=0.079, right=0.974, top=0.72, bottom=0.18, wspace=0.235)
    fig.text(
        0.035,
        0.903,
        "Panel response within the shared wrench box",
        fontsize=17,
        fontweight="bold",
        color=ink,
    )
    fig.text(
        0.036,
        0.828,
        "3-Panda   /   IPOPT plan   /   1 ms MuJoCo steps   /   Six-axis disturbance at the first keyframe",
        fontsize=10,
        color=ink,
    )
    a.axvspan(2.75, 3.25, color="#e1eaf3")
    a.text(3.0, 19, "pulse", ha="center", fontsize=9, color=ink)
    a.axhline(8, ls="--", lw=1, color="#677c88")
    a.text(2.14, 9.6, "8 mm limit", fontsize=9, color=ink)
    b.axhline(99, ls="--", lw=1, color="#677c88")
    b.text(74.5, 98.72, "99% limit", fontsize=9, color=ink)
    for mode, color, marker in [("off", "#b6511b", "s"), ("on", "#00756a", "o")]:
        a.plot(
            values["time_s"],
            values[f"{mode}_mm"],
            color=color,
            lw=2,
            label="Source margin " + mode.upper(),
        )
        intensity = [int(p[mode]["name"].split("_")[-1]) / 10 for p in pairs]
        retention = np.array([p[mode]["minimum_retention"] for p in pairs]) * 100
        mask = retention > 96.0
        b.plot(np.asarray(intensity)[mask], retention[mask], lw=1.7, color=color, marker=marker, ms=5)
        for x, y in zip(np.asarray(intensity)[~mask], retention[~mask], strict=True):
            b.annotate(
                f"{y:.2f}%",
                (x, 96.15),
                (x - 3.1, 96.65),
                fontsize=9,
                color=color,
                arrowprops=dict(arrowstyle="->", color=color),
            )
    a.set_title(
        "Position error at 95%  (mm)", loc="left", pad=12, color=ink, fontweight="bold", fontsize=11
    )
    b.set_title(
        "Lowest tool contact retention  (%)",
        loc="left",
        pad=12,
        color=ink,
        fontweight="bold",
        fontsize=11,
    )
    a.set_yscale("log")
    a.set_ylim(0.1, 70)
    a.set_yticks([0.1, 0.3, 1, 3, 10, 30])
    a.yaxis.set_major_formatter(ScalarFormatter())
    a.set_xlim(2.1, 3.9)
    a.set_xlabel("Time (s)", color=ink)
    b.set_ylim(96, 100.2)
    b.set_xlim(73.5, 96.5)
    b.set_xlabel("Fraction of the smaller static radius (%)", color=ink)
    a.legend(loc="lower left", fontsize=8, frameon=False, ncol=2)
    for ax in [a, b]:
        ax.grid(axis="y", color="#dae3e9", lw=0.6)
        ax.set_axisbelow(True)
        ax.spines[["right", "top"]].set_visible(False)
        ax.tick_params(labelsize=9, colors=ink)
    fig.savefig(folder / "response.png", dpi=175, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    plot(**vars(parser.parse_args()))
