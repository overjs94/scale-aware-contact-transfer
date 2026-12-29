"""Export pulse-relative pose traces and plot the matched panel experiment."""

import argparse
import json
from hashlib import sha256
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def sample(folder, report):
    trace = folder / "native/execution.npz"
    record = json.loads((report / "audit.json").read_text())
    if sha256(trace.read_bytes()).hexdigest() != record["execution_sha256"]:
        raise ValueError("Unmatched native execution")
    (pulse,) = record["dwell"]["pulses"]
    with np.load(trace) as data:
        meta = json.loads(str(data["metadata_json"]))
        if (
            meta["pose_convention"] != "world_xyz_xyzw"
            or meta["plan_id"] != record["plan_id"]
            or meta["external_disturbances"] != [pulse]
            or record["dwell"]["direction"] != [0, 0, -1]
        ):
            raise ValueError("Expected a matched panel pulse")
        body = meta["object_names"].index(pulse["body"])
        start = pulse["start"]
        times = data["time"] - start
        i = int(np.argmin(np.abs(times)))
        t = times[i : i + 1001]
        if len(t) != 1001 or not np.allclose(t, np.arange(1001) * 0.001, atol=1e-8, rtol=0):
            raise ValueError("Expected a complete one-second panel window")
        pose = data["object_pose"][i : i + 1001, body]
    distance = np.linalg.norm(pose[:, :3] - pose[0, :3], axis=1)
    rotation = Rotation.from_quat(pose[:, 3:])
    angle = (rotation[0].inv() * rotation).magnitude()
    return pulse, distance, angle


def export(root, report):
    baseline, x, y = sample(root / "panel/on/ipopt/rollout", report / "on")
    other, u, v = sample(root / "panel/off/ipopt/rollout", report / "off")
    if baseline != other or baseline["duration"] != 0.5:
        raise ValueError("Unmatched external load")
    np.savetxt(
        report / "poses.csv",
        np.column_stack([np.arange(len(x)), x, y, u, v]),
        fmt=["%d"] + ["%.12g"] * 4,
        delimiter=",",
        comments="",
        header="elapsed_ms,on_translation_m,on_rotation_rad,off_translation_m,off_rotation_rad",
    )


def plot(report):
    import matplotlib.pyplot as plt

    data = np.loadtxt(report / "poses.csv", delimiter=",", skiprows=1)
    controls = [
        json.loads((report / m / "result.json").read_text())["native"]["controller_configuration"]
        for m in ("on", "off")
    ]
    if controls[0] != controls[1]:
        raise ValueError("Expected matching control parameters")
    gain = controls[0]["force_k"]
    tau_ms = 1000 * controls[0]["point_force_filter_s"]
    ms = data[:, 0]
    ink = "#142f46"
    labels = ["Source margin ON", "Source margin OFF"]
    colors = ["#007d74", "#bf4a22"]
    fig, axes = plt.subplots(2, 1, figsize=(9, 5.7), sharex=True)
    fig.subplots_adjust(top=0.77, bottom=0.14, left=0.12, right=0.96, hspace=0.27)
    fig.text(0.048, 0.925, "Panel motion after a downward load", fontsize=18, color=ink, fontweight="bold")
    fig.text(
        0.049,
        0.87,
        f"Relative to the pose at pulse onset  ·  Local −Z  ·  0.8003 N peak  ·  {tau_ms:g} ms filter  ·  Proportional gain {gain:g}",
        color=ink,
        fontsize=10,
    )
    for index, (axis, unit, scale) in enumerate(
        zip(axes, ["Shift (mm)", "Rotation (deg)"], [1000.0, 180.0 / np.pi], strict=True)
    ):
        axis.axvspan(0, 500, color="#f8edcf", alpha=0.75, lw=0)
        axis.axvline(500, color="#b99750", lw=1, ls="--")
        axis.spines[["top", "right", "left"]].set_visible(False)
        axis.spines["bottom"].set_color("#c5d0d7")
        axis.tick_params(length=0, pad=7, colors=ink, labelsize=9)
        axis.set_xticks(np.arange(0, 1001, 100))
        axis.set_xlim(0, 1000)
        axis.set_ylabel(unit, color=ink, labelpad=10)
        axis.grid(axis="y", color="#dbe1e4", linewidth=0.65)
        for j in [1, 0]:
            axis.plot(ms, data[:, 1 + 2 * j + index] * scale, lw=2.1, color=colors[j], label=labels[j])
        axis.set_ylim(bottom=0)
    axes[0].text(
        0.01,
        1.06,
        "Applied force",
        color="#89601d",
        transform=axes[0].transAxes,
        fontsize=9,
        fontweight="bold",
    )
    axes[0].text(
        0.51, 1.06, "Recovery", color=ink, transform=axes[0].transAxes, fontsize=9, fontweight="bold"
    )
    axes[0].legend(loc="upper left", frameon=False, ncol=1, fontsize=9, labelcolor=ink)
    axes[-1].set_xlabel("Time from pulse onset (ms)", color=ink, labelpad=9)
    fig.savefig(report / "response.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("report", type=Path)
    cli.add_argument("--traces", type=Path, help="Refresh CSV from audited native replay folders")
    args = cli.parse_args()
    if args.traces:
        export(args.traces, args.report)
    plot(args.report)
