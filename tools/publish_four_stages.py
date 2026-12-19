"""Build anonymous, traceable tables from the deposited runs and native rendering."""

from pathlib import Path
from hashlib import sha256
import json
import math

from evaluation_summary import summarize

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "docs/validation/research_2026-11-24"
EVIDENCE = ROOT / "docs/validation/four-stages"
WEB = ROOT / "web/src/evaluation/four-stages"


def load(path):
    return json.loads(path.read_text())


def selection(run, data):
    s = data["selection"]
    counts = [len(s[name]) for name in ("rejections", "pruned_candidates", "accepted_candidates")]
    if sum(counts) != s["candidate_count"] or not s["selection_executed"]:
        raise ValueError("Incomplete candidate accounting")
    if not math.isclose(min(r["objective"] for r in s["accepted_candidates"]), s["objective"]):
        raise ValueError("Inconsistent winning cost")
    if not any(
        r["objective"] == s["objective"]
        and r["types"] == s["selected_types"]
        and r["assignment"] == s["selected_assignment"]
        for r in s["accepted_candidates"]
    ):
        raise ValueError("Unreported winner")
    for c in s["accepted_candidates"]:
        if "keyframe_costs" in c and not math.isclose(
            sum(c["keyframe_costs"]) + sum(c["transition_costs"]), c["objective"]
        ):
            raise ValueError("Inconsistent cost decomposition")
    if data["object_pose_prescribed"] or data["object_equality_constraints_used"]:
        raise ValueError("Recording is not a free-body test")
    return dict(
        run=run,
        types="".join(s["selected_types"]),
        cost=s["objective"],
        assignment=s["selected_assignment"],
        count=s["candidate_count"],
        rejected=counts[0],
        pruned=counts[1],
        complete=counts[2],
        passed=data["execution_passed"],
        methods=s["interval_methods"],
        literal=s["manuscript_literal_equations_passed"],
        keyframe_margins=s["target_keyframe_margins"],
    )


def capacity(task):
    a, b = [load(EVIDENCE / solver / (task + ".json")) for solver in ("clarabel", "scs")]
    for field in ("E", "D", "selected_types", "common_evaluation_rho"):
        if a[field] != b[field]:
            raise ValueError("Mismatched conic reference")
    rows = []
    for r, s in zip(a["rows"], b["rows"], strict=True):
        for field in ("types", "assignment", "keyframe_index", "frozen_material_points_m"):
            if r[field] != s[field]:
                raise ValueError("Mismatched conic candidate")
        rows.append(
            dict(
                types="".join(r["types"]),
                key=r["keyframe_index"],
                selected=r["types"] == a["selected_types"],
                clarabel=r.get("rho"),
                scs=s.get("rho"),
                clarabel_passed=r["planning_passed"],
                scs_passed=s["planning_passed"],
            )
        )
    return rows


def compile_results():
    summaries = {}
    for name in (
        "source",
        "target",
        "box-target",
        "assembly-target",
        "lift",
        "csqp",
        "hinge",
        "insertion",
    ):
        run = load(EVIDENCE / (name + ".json"))
        report = summarize(run)
        if report != run["summary"] or any(
            r["attempted"] != run["rounds"] for r in report["profiles"].values()
        ):
            raise ValueError("Incomplete or inconsistent trial summary for " + name)
        summaries[name] = report
    original = {
        task: load(ARCHIVE / "plans" / task / "full/result.json")
        for task in ("panel", "box", "assembly")
    }
    box = load(EVIDENCE / "plans/box/full/result.json")
    panel = load(EVIDENCE / "plans/panel/full/result.json")
    replay = load(EVIDENCE / "panel-csqp/result.json")
    experiment = load(EVIDENCE / "native-ablation/comparison.json")
    search = load(EVIDENCE / "discrete.json")
    if not search["matched"] or search["timing_comparison_valid"]:
        raise ValueError("Discrete comparison must match and exclude warm timings")
    record = ROOT / "web/data/clamshell.json"
    data = load(record)
    if (
        data["report"]["execution_passed"] != box["execution_passed"]
        or data["report"]["task_metrics"] != box["task_metrics"]
    ):
        raise ValueError("Playback and native outcome disagree")
    frames = []
    for path in sorted(WEB.glob("clamshell-*.json")):
        meta = load(path)
        if (
            meta["recording_sha256"] != sha256(record.read_bytes()).hexdigest()
            or meta["sha256"] != sha256(path.with_suffix(".jpg").read_bytes()).hexdigest()
            or data["times"][meta["sample_index"]] != meta["time_s"]
        ):
            raise ValueError("Stale image " + path.name)
        frames.append(dict(file=path.stem, time=meta["time_s"]))
    if len(frames) != 2:
        raise ValueError("Expected two measured stills")
    return dict(
        schema=1,
        frames=sorted(frames, key=lambda row: row["time"]),
        runs=[selection(k, v) for k, v in original.items()]
        + [selection("clamshell", box), selection("panel_csqp", panel)],
        box=dict(
            angle=math.degrees(box["task_metrics"]["final_hinge_angle_rad"]),
            error=math.degrees(box["task_metrics"]["hinge_error_rad"]),
            duration=box["duration_s"],
            passed=box["execution_passed"],
            ablation=experiment,
        ),
        capacity={k: capacity(k) for k in original},
        solvers=summaries,
        search=search,
        replay=dict(
            passed=replay["execution_passed"],
            duration=replay["duration_s"],
            error_mm=1000 * replay["task_metrics"]["final_position_error_m"],
        ),
    )


if __name__ == "__main__":
    (WEB / "report.json").write_text(json.dumps(compile_results(), indent=2, allow_nan=False) + "\n")
