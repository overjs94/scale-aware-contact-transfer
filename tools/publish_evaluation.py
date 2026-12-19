"""Build the viewer evidence file from the deposited trials and replay reports."""

import hashlib
import json
from pathlib import Path

from evaluation_summary import summarize

ROOT = Path(__file__).resolve().parents[1]
VALIDATION = ROOT / "docs/validation"
SUITE = VALIDATION / "evaluation-suite"
REVIEW = VALIDATION / "solver-review"
SITE = ROOT / "web/src/evaluation"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def panel_trial(result, optimization=None, interval=None):
    report = read(result)
    metrics = report["task_metrics"]
    tracking = report["object_tracking"]["panel"]
    row = dict(
        duration=report["duration_s"],
        passed=report["execution_passed"],
        released=metrics["all_tools_released"],
        support_N=metrics["jig_support_final_N"][2],
        final_mm=tracking["final_position_error_m"] * 1000,
        peak_mm=tracking["maximum_position_error_m"] * 1000,
        report=str(result.relative_to(VALIDATION)),
    )
    if optimization:
        opt = read(optimization)
        if (
            digest(interval) != opt["interval_sha256"]
            or not opt["independent"]["passed"]
            or opt["task"] != "panel"
            or report["engine"] != "mujoco"
        ):
            raise ValueError("Replay requires a validated panel interval")
        passive = report["passive_objects"]
        if any(
            passive[k]
            for k in (
                "object_equality_constraints_used",
                "attachments",
                "object_actuators",
                "object_pose_prescribed",
            )
        ):
            raise ValueError("Replay moved the panel using a non-contact mechanism")
        row.update(
            seed=opt["seed"],
            index=opt["new_interval"],
            objective=opt["objective"],
            interval_sha256=opt["interval_sha256"],
            passive=passive,
        )
    return row


def gallery(site):
    result = {}
    for task in ("panel", "box", "assembly"):
        name = "research_full_" + task
        recording = ROOT / "web/data" / (name + ".json")
        data = read(recording)
        sha = digest(recording)
        frames = []
        for path in sorted((site / "stills").glob(name + "-*.json")):
            frame = read(path)
            i = frame["sample_index"]
            if (
                frame["recording_sha256"] != sha
                or frame["recording_id"] != name
                or frame["plan_id"] != data["provenance"]["plan_id"]
                or not 0 <= i < len(data["times"])
                or frame["time_s"] != data["times"][i]
                or not 0 <= frame["max_link_origin_error_m"] <= 1e-5
                or digest(path.with_suffix(".jpg")) != frame["sha256"]
            ):
                raise ValueError(f"Image or recording provenance mismatch: {path.name}")
            key = min(data["keyframes"], key=lambda k: abs(k["time"] - frame["time_s"]))
            frames.append(dict(file=path.stem, time=frame["time_s"], sample=i, phase=key["id"]))
        if len(frames) != 2 or len({f["sample"] for f in frames}) != 2:
            raise ValueError(f"Expected two distinct keyframe illustrations for {task}")
        result[task] = sorted(frames, key=lambda f: f["time"])
    return result


def compile_results():
    trials = []
    for path in [
        REVIEW / (f + ".json") for f in ("source", "box-source", "assembly-source", "target", "cito")
    ] + [SUITE / "panel-reorient.json"]:
        raw = read(path)
        summary = summarize(raw)
        summary["raw"] = str(path.relative_to(VALIDATION))
        summary["trials"] = [
            {
                key: r[key]
                for key in (
                    "round",
                    "profile",
                    "passed",
                    "seconds",
                    "process_seconds",
                    summary["metric"],
                    "residual",
                    "steps",
                    "contacts",
                )
                if key in r
            }
            for r in raw["trials"]
        ]
        trials.append(summary)
    panel = [
        panel_trial(REVIEW / "panel-baseline.json"),
        panel_trial(
            REVIEW / "panel-fddp.json",
            REVIEW / "panel-optimization.json",
            REVIEW / "panel-new-interval.npz",
        ),
    ]
    for case in ("min-accel-lift", "fddp-reorientation"):
        folder = SUITE / case
        panel.append(
            panel_trial(
                folder / "result.json", folder / "optimization.json", folder / "new-interval.npz"
            )
        )
    sources = {}
    for mode, report in read(SUITE / "source-validation.json").items():
        rows = report["rows"]
        n = sum(r["source_certificate"] is True for r in rows)
        if n != report["certified"] or len(rows) != report["total"]:
            raise ValueError(f"Inconsistent source certificate counts for {mode}")
        sources[mode] = [n, len(rows)]
    return dict(
        timings=trials,
        panel=panel,
        sources=sources,
        grasp=read(REVIEW / "grasp.json"),
        gallery=gallery(SITE),
    )


if __name__ == "__main__":
    (SITE / "evidence.json").write_text(json.dumps(compile_results(), indent=2, allow_nan=False) + "\n")
