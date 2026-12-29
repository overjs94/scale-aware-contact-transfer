"""Extract the two measurement windows from verified executions and plot them."""

import argparse
from pathlib import Path

import numpy as np


def checked(folder, name):
    from report_sequences import digest, read_json

    row = read_json(folder / "audit.json")
    path = folder / name
    if digest(path) != row["execution_sha256"]:
        raise ValueError("Recorded time history changed")
    return row, path


def extract(work, rolling, folder):
    from measure_point_loads import force_on
    from report_sequences import digest

    from contact_transfer.execution import ExecutionTrace

    folder.mkdir(parents=True, exist_ok=True)
    a, b = [], []
    for name in ("off-0", "off-5"):
        row, path = checked(work / name, "native/execution.npz")
        trace = ExecutionTrace.load(path)
        names = np.unique(trace.contact_pair)
        panel = [x for x in names if x.startswith("object_")]
        jig = [x for x in names if x.startswith("jig_")]
        force = force_on(trace, panel, jig)[:, 2]
        if abs(max(force) - row["peak_support_N"]) > 1.0e-9:
            raise ValueError("Peak environment load did not come from the jig")
        take = (trace.time >= 21.84) & (trace.time <= 22.20)
        if not a:
            a.append(trace.time[take])
        a.append(force[take])
    np.savetxt(
        folder / "support.csv",
        np.stack(a, axis=1),
        delimiter=",",
        header="time_s,sync_N,lag5_N",
        comments="",
        fmt=["%.3f", "%.9f", "%.9f"],
    )
    with np.load(rolling / "execution.npz") as base:
        nominal = base["object_pose"][:, 0, :3]
        base_digest = digest(rolling / "execution.npz")
        for sign in (1, -1):
            row, path = checked(work / f"drive{sign}", "execution.npz")
            if row["reference_sha256"] != base_digest:
                raise ValueError("Different unforced run")
            with np.load(path) as raw:
                motion = (raw["object_pose"][:, 0, :3] - nominal) * 1.0e3
                time = raw["time"]
            if (
                abs(np.linalg.norm(motion, axis=1).max() - row["peak_panel_difference_m"] * 1.0e3)
                > 1.0e-9
            ):
                raise ValueError("Rolling response changed")
            take = (time >= 15.5) & (time <= 18.5)
            if not b:
                b.append(time[take])
            b.append(motion[take, 1])
    np.savetxt(
        folder / "lateral.csv",
        np.stack(b, axis=1),
        delimiter=",",
        header="time_s,positive_mm,negative_mm",
        comments="",
        fmt=["%.3f", "%.8f", "%.8f"],
    )


def plot(folder):
    from matplotlib import pyplot as plt

    x, y, z = np.loadtxt(folder / "support.csv", skiprows=1, delimiter=",").T
    t, p, m = np.loadtxt(folder / "lateral.csv", skiprows=1, delimiter=",").T
    ink = "#153347"
    green = "#006f6f"
    brick = "#b14b22"
    fig, (a, b) = plt.subplots(1, 2, figsize=(11.8, 4.6))
    fig.subplots_adjust(left=0.072, right=0.977, top=0.73, bottom=0.18, wspace=0.23)
    fig.text(0.038, 0.902, "Panel handoff and mobile transport", weight="bold", size=17, color=ink)
    fig.text(
        0.039,
        0.832,
        "MuJoCo   /   1 ms integration   /   Left and right panels show separate experiments",
        size=10,
        color=ink,
    )
    a.set_title(
        "A    3-Panda   ·   Vertical jig reaction (N)",
        loc="left",
        pad=12,
        color=ink,
        size=11,
        weight="bold",
    )
    a.plot(x, z, color=brick, lw=1.45, label="5 ms delay")
    a.plot(x, y, color=green, lw=1.5, label="Synchronous")
    a.axhline(19.62, color="#678090", ls="--", lw=1)
    a.text(22.188, 18.0, "Panel weight   19.62 N", va="top", ha="right", color="#415768", size=9)
    for values, color, offset in [(y, green, (15, 8)), (z, brick, (12, 0))]:
        i = np.argmax(values)
        a.scatter(x[i], values[i], s=18, color=color)
        a.annotate(
            f"{values[i]:.2f}",
            (x[i], values[i]),
            xytext=offset,
            textcoords="offset points",
            color=color,
            weight="bold",
            size=9,
        )
    a.set_ylim(-1, 41)
    a.set_xlim(x[0], x[-1])
    a.set_xticks(np.arange(21.85, 22.21, 0.05))
    a.legend(loc="lower right", frameon=False, fontsize=9)
    b.set_title(
        "B    RBY1   ·   Lateral shift from unforced run (mm)",
        loc="left",
        pad=12,
        color=ink,
        size=11,
        weight="bold",
    )
    b.axvspan(15.75, 16.25, color="#e5ecf2")
    b.text(16, 0.585, "Pulse", ha="center", va="center", size=9, color=ink)
    b.plot(t, p, color=green, lw=1.8, label="+1 N along Y")
    b.plot(t, m, color=brick, lw=1.8, label="−1 N along Y")
    b.set_xlim(t[0], t[-1])
    b.set_ylim(-0.65, 0.65)
    b.legend(loc="upper right", frameon=False, fontsize=9)
    for ax in (a, b):
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, labelsize=9, colors=ink, pad=6)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dbe4e8", lw=0.8)
        ax.set_xlabel("Time (s)", color=ink, labelpad=9, size=10)
    fig.savefig(folder / "measurements.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--work", type=Path)
    cli.add_argument("--rolling", type=Path)
    args = cli.parse_args()
    if args.work is not None and args.rolling is not None:
        extract(args.work, args.rolling, args.folder)
    plot(args.folder)
