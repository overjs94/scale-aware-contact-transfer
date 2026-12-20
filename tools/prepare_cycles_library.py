"""Pack every published recording for Blender, sharing identical visual geometry."""
import argparse
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen
import numpy as np

from prepare_replay_render import pack, visual_catalog, digest

WEB = Path("web")


def sources():
    for entry in json.loads((WEB / "data/index.json").read_text())["models"]:
        yield WEB / "data" / (entry["id"] + ".json")
    root = WEB / "src/evaluation/sequences"
    for study in json.loads((root / "trials.json").read_text()).values():
        for run in study["runs"]:
            yield root / "data" / (run["id"] + ".json")


def fetch():
    for url, (path, expected) in visual_catalog(Path(".cache"), library=True).items():
        if not path.exists():
            if not url.startswith("https://raw.githubusercontent.com/"):
                raise ValueError("Pinned GitHub visual URL required")
            with urlopen(url, timeout=90) as response:
                body = response.read()
            if hashlib.sha256(body).hexdigest() != expected:
                raise ValueError("Invalid mesh " + url)
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_bytes(body)
        if digest(path) != expected:
            raise ValueError("Cache mismatch " + str(path))


def targets(d, mode, fps):
    times = np.asarray(d["times"])
    if mode == "motion":
        return np.unique(np.r_[np.arange(times[0],times[-1],1/fps),times[-1]])
    keys = [k["time"] for k in d.get("keyframes", [])]
    if mode == "keys":
        return np.clip([times[0], *keys, times[-1]], times[0], times[-1])
    # Representative views are presentation choices, independent of pass/fail.
    if d.get("external_disturbances"):
        pulse = d["external_disturbances"][0]
        t = pulse["start"] + pulse["duration"]/2
    elif d["id"].startswith(("mix-", "rby-")):
        t = 4
    elif "assembly" in d["id"] and len(keys) >= 8:
        t = keys[-5] if len(keys)==10 else keys[-3]
    elif "box" in d["id"] or d["id"] == "clamshell":
        t = keys[-2] if len(keys) > 3 else times[-1]*.72
    elif len(keys) >= 8:
        t = keys[3]
    else:
        t = times[-1]*.65
    return [np.clip(t,times[0],times[-1])]


def normalize(d):
    if d["id"] == "dual_cito":
        d["instances"] = []
    elif not d.get("instances"):
        d["instances"] = [dict(id="", manifest="./models/"+d["id"]+"/model.json",
                               q_indices=list(range(len(d["q"][0]))),
                               **{k:d[k] for k in ("joint_names","floating_base","base_pose","locked_joints")
                                  if k in d})]
    if d["id"] == "robotiq_2f85":
        d["_coordinates_only"] = True


def prepare(out, mode, fps, ids):
    out.mkdir(parents=True,exist_ok=True)
    groups, cache, errors = {}, {}, []
    for src in sources():
        if ids and src.stem not in ids:
            continue
        try:
            data = json.loads(src.read_text())
            if data["id"] != src.stem:
                raise ValueError("Unexpected recording ID")
            normalize(data)
            stage, arrays = pack(src, None, data=data, web_root=WEB, library=True,
                                 mesh_cache=cache, times=targets(data,mode,fps))
            info = stage["info"]
            if src.stem == "dual_cito":
                info["visual_source"] = "Recorded Cartesian sites and payload (schematic)"
                info["max_link_origin_error_m"] = None
            desc = [{k:v for k,v in item.items() if k != "world"} for item in stage["visuals"]]
            key = hashlib.sha256(json.dumps([desc, info["sources"]],sort_keys=True).encode()).hexdigest()
            if key not in groups:
                np.savez(out/(key+".npz"),**arrays)
                groups[key]=dict(visuals=desc, meshes=stage["meshes"], records=[])
            groups[key]["records"].append(dict(info=info, worlds=[x["world"] for x in stage["visuals"]]))
            print(src.stem, key[:7], len(info["indices"]), flush=True)
        except Exception as e:
            errors.append(src.stem)
            print("REJECT",src.stem,repr(e),flush=True)
    for key, group in groups.items():
        (out/(key+".json")).write_text(json.dumps(group,allow_nan=False))
    if errors:
        raise SystemExit(f"Rejected {len(errors)} inputs")
    if not groups:
        raise SystemExit("No matching recordings")


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output",type=Path)
    cli.add_argument("--mode",choices=("poster","keys","motion"),default="poster")
    cli.add_argument("--fps",type=float,default=24.)
    cli.add_argument("--ids",nargs="+")
    cli.add_argument("--fetch",action="store_true")
    args=cli.parse_args()
    if not 0 < args.fps <= 120:
        cli.error("Expected 0 < fps <= 120")
    if args.fetch:
        fetch()
    prepare(args.output,args.mode,args.fps,args.ids)
