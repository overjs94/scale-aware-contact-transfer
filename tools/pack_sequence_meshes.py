"""Convert licensed URDF visuals into shared, same-origin WebGL buffers."""
from collections import defaultdict
import gzip

import numpy as np

from prepare_replay_render import digest, read_mesh, visual_catalog
from export_sequence_viewer import ROOT, SITE, write

LICENSES = {
    "visual-panda": ["mobile_panda/LICENSE.upstream"],
    "visual-rby1_mobile": ["rby1_mobile/LICENSE.rby1", "rby1_mobile/NOTICE.rby1"],
    "visual-rb5": ["sequence_rb5_point/LICENSE.rb5"],
    "robotiq_2f85": ["robotiq_2f85/LICENSE.upstream"],
}


def pack_meshes():
    dst = SITE / "mesh"
    dst.mkdir(parents=True, exist_ok=True)
    groups = defaultdict(dict)
    cache = ROOT / ".cache"
    for url, (file, expected) in visual_catalog(cache).items():
        if file.suffix not in (".stl", ".dae"):
            continue
        if digest(file) != expected:
            raise ValueError(f"Mesh digest mismatch {file}")
        component = file.relative_to(cache).parts[0]
        groups[component][url] = (file, expected)
    if set(groups) != set(LICENSES):
        raise ValueError("Expected all licensed components")
    catalog = {}
    for component, files in groups.items():
        buf = bytearray()
        entries = {}
        def add(x, dtype):
            a = np.asarray(x, dtype=dtype)
            if not np.isfinite(a).all():
                raise ValueError("Nonfinite geometry")
            key = [len(buf), int(a.size)]
            buf.extend(a.tobytes(order="C"))
            return key
        for url, (file, expected) in sorted(files.items()):
            parts = []
            for xyz, tri, normals, rgb in read_mesh(file):
                # Preserve split normals by expanding the corner indices. Use
                # normalized signed bytes for normals and float32 metre positions.
                corners = np.asarray(xyz)[tri].reshape(-1,3)
                if normals is not None:
                    if normals.shape != corners.shape:
                        raise ValueError("Mismatched corner normals")
                    n=normals / np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-10)
                    attrs=add(np.rint(127*n), "i1")
                    buf.extend(bytes(-len(buf)%4))
                else:
                    attrs=None
                parts.append(dict(xyz=add(corners, "<f4"), normals=attrs, color=rgb))
            entries[url] = dict(sha256=expected, parts=parts)
        file = dst / (component + ".bin")
        file.write_bytes(gzip.compress(bytes(buf), compresslevel=6, mtime=0))
        catalog[component] = dict(assets=entries, bytes=len(buf), sha256=digest(file),
                                  licenses=LICENSES[component])
        print(component, len(buf), file.stat().st_size, flush=True)
    write(dst / "manifest.json", catalog)


if __name__ == "__main__":
    pack_meshes()
