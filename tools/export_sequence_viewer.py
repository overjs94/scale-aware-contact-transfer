"""Publish measured viewer samples from the auditable sequence trials."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
from urllib.request import urlopen

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "web"
SITE = WEB / "src/evaluation/sequences"
EVIDENCE = ROOT / "docs/validation/sequence-cito"
STUDIES = {
    "panel": ("Panel placement", 13.0),
    "box": ("Hinged box", 14.0),
    "assembly": ("Table assembly", 22.0),
    "mix": ("RBY1 + RB5-850E", 4.0),
    "rby": ("RBY1 + Panda", 4.0),
}


def read(path):
    return json.loads(path.read_text())


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False,
                               separators=(",", ":")) + "\n")


def fetch_visuals():
    for url, spec in read(ROOT / "configs/sequence-visual-assets.json").items():
        path = ROOT / ".cache" / spec["component"] / spec["file"]
        if not path.exists():
            with urlopen(url, timeout=90) as resp:
                data = resp.read()
            if sha256(data).hexdigest() != spec["sha256"]:
                raise ValueError(f"Asset mismatch {url}")
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        if sha256(path.read_bytes()).hexdigest() != spec["sha256"]:
            raise ValueError(f"Unverified visual {path}")


def rb5_model():
    src = ROOT / "src/contact_transfer/scenarios/panel_fixture"
    dst = WEB / "models/sequence_rb5_point"
    dst.mkdir(exist_ok=True)
    for name in ("rb5_point.urdf", "LICENSE.authored", "LICENSE.rb5"):
        shutil.copyfile(src / name, dst / name)
    meta = read(src / "rb5_provenance.json")
    meta.update(id=dst.name, urdf="rb5_point.urdf", license_file="LICENSE.rb5",
                urdf_sha256=sha256((dst / "rb5_point.urdf").read_bytes()).hexdigest(),
                modifications="Fixed spherical support tool. See LICENSE.authored.")
    write(dst / "model.json", meta)


def layout(case):
    # Reuse the pinned scene definitions only. Every position is read from
    # execution.npz, including unactuated object roots and the hinge.
    mobile = case in ("mix", "rby")
    model = "mobile_panel" if mobile else "research_full_" + case
    ref = read(WEB / "data" / (model + ".json"))
    specs = ref["instances"][:3] if mobile else ref["instances"]
    keys = [k["id"] for k in ref["keyframes"]][:4 if mobile else None]
    if case == "mix":
        config = read(ROOT / "configs/transfer-lift.json")["rb5"]
        arm = specs[1]
        arm.update(id="rb5", manifest="./models/sequence_rb5_point/model.json",
                   dof=6, joint_names=["base","shoulder","elbow","wrist1","wrist2","wrist3"],
                   q_indices=list(range(37,43)),
                   base_pose=dict(position=config["base_position"],quaternion_xyzw=[0,0,0,1]))
        specs[2]["q_indices"] = list(range(43,50))
    return specs, ref.get("environment", []), keys


def trace_states(case, specs, meta, q, obj, idx):
    """Map measured joint and body arrays to the URDF order for both renderers."""
    mobile = case in ("mix", "rby")
    joints = [("panda" if s["id"] == "rb5" else s["id"]) + "_" + name
              for s in specs[:2 if mobile else 3] for name in s["joint_names"]]
    if joints != meta["joint_names"] or meta["attachments"] or meta["object_pose_prescribed"]:
        raise ValueError("The recorded joint layout or native contact model has changed")
    expected = {"panel":["object_urdf_panel"],"assembly":["tabletop_urdf_tabletop","leg_urdf_leg"],
                "box":["object_urdf_base","object_moving"]}
    if meta["object_names"] != expected.get(case, ["panel","rby_urdf_base"]):
        raise ValueError("Wrong native body ordering")
    if mobile:
        states = np.c_[obj[:,1], q, obj[:,0]]
    elif case == "box":
        states = np.c_[q, obj[:,0], np.asarray(meta["articulated_state"]["q"])[idx]]
    else:
        states = np.c_[q, obj.reshape(len(idx),-1)]
    if not np.isfinite(states).all() or [i for s in specs for i in s["q_indices"]] != list(range(states.shape[1])):
        raise ValueError("Incomplete display state")
    return states


def export_run(base, case, solver, mode, specs, env, keys):
    mobile = case in ("mix", "rby")
    trial = EVIDENCE / case / solver
    plan = read(trial / "planning.json")
    result = read(trial / (mode + ".json"))
    proof = result if mobile else result["native"]
    if mobile:
        control = "feedforward" if mode == "execution" else "admittance"
        if result["control"] != control or result["native_point_mu"] != (.8 if mode == "material" else .9):
            raise ValueError("Unexpected controller or native point material")
    elif proof["controller_configuration"]["mode"] != "hybrid_feedback":
        raise ValueError("Unexpected Panda controller")
    folder = base / (("" if mobile else "full-") + case + "-" + solver)
    folder = folder / ("replay" if mode == "execution" else mode)
    file = (folder if mobile else folder / "native") / "execution.npz"
    checksum = sha256(file.read_bytes()).hexdigest()
    if checksum != result["execution_sha256"] or plan["backend"] != solver:
        raise ValueError(f"Unverified trace {file}")
    with np.load(file, allow_pickle=False) as trace:
        meta = json.loads(str(trace["metadata_json"]))
        if any(meta[k] != proof[k] for k in ("case_id","plan_id","compiled_model_sha256")):
            raise ValueError(f"Unmatched experiment {file}")
        ts = trace["time"]
        key_times = np.cumsum([0. if mobile else 2.] + [i["duration_s"] for i in plan["intervals"]])
        if len(key_times) != len(keys) or abs(key_times[-1] + (0 if mobile else 1) - ts[-1]) > .002:
            raise ValueError("Wrong sequence clock")
        dt = meta["timestep"]
        idx = np.unique(np.r_[np.arange(0,len(ts),round(.05/dt)), len(ts)-1,
                              np.rint(key_times/dt).astype(int)])
        states = trace_states(case, specs, meta, trace["q"][idx], trace["object_pose"][idx], idx)
    uid = f"{case}-{solver}-{mode}"
    clip = dict(id=uid, native_sequence=True, instances=specs, environment=env,
                q=states.round(9).tolist(), times=ts[idx].tolist(), native_indices=idx.tolist(),
                keyframes=[dict(id=k,time=float(t)) for k,t in zip(keys,key_times)],
                provenance=dict(case_id=meta["case_id"],plan_id=meta["plan_id"],
                                execution_sha256=checksum,timestep=dt,engine=meta["engine_version"]))
    path = SITE / "data" / (uid + ".json")
    write(path, clip)
    metrics = result["keyframe_errors_m_rad"][-1] if mobile else result["task_metrics"]
    return dict(id=uid, solver=solver, mode=mode, passed=result["execution_passed"],
                motion=result.get("tracking_contact_passed",result["execution_passed"]),
                retention=min(result["loaded_contact_fractions"]) if mobile else None,
                point_mu=result.get("native_point_mu"),
                control=result.get("control") if mobile else proof["controller_configuration"]["mode"],
                loads=result.get("envelopes"), metrics=metrics, clip_sha256=sha256(path.read_bytes()).hexdigest(),
                duration=float(ts[-1]), plan_id=meta["plan_id"],
                intervals=[dict(method=r["structure"]["formulation"],cost=r["objective"],
                                seconds=r["duration_s"]) for r in plan["intervals"]])


def export(base):
    rb5_model()
    metrics = read(EVIDENCE / "summary.json")
    records = {}
    for case, (label, instant) in STUDIES.items():
        specs, env, keys = layout(case)
        modes = ("execution","admittance","material") if case in ("mix","rby") else ("execution",)
        poster = case + "-ci-ddp-" + ("material" if len(modes)>1 else "execution")
        runs = [export_run(base,case,s,m,specs,env,keys) for s in ("ci-ddp","ipopt") for m in modes]
        samples = read(SITE / "data" / (poster + ".json"))["times"]
        records[case] = dict(label=label, at=instant, poster=poster,
                             posterIndex=samples.index(instant), runs=runs,
                             summary=metrics[case])
        print(case, len(runs), flush=True)
    write(SITE / "trials.json", records)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, default=ROOT/"outputs/sequences")
    parser.add_argument("--fetch", action="store_true")
    args=parser.parse_args()
    if args.fetch:
        fetch_visuals()
    export(args.base)
