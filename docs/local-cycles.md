# Local and headless rendering of measured contact transfer

For a handover with the shared 65 mm tools, pass `--shared-tool` to
`tools/run_sequence.py`. Keep the two prepared URDFs, native scene and execution
trace together. The [handover protocol](validation/transition-65/protocol.md)
includes an example. The left hand replacement changes the measured joint count.

Use Blender Cycles after recording an execution. The renderer does not run in the control callback, modify a plan or advance physics. Use the same commands on a workstation or on a headless compute node. These examples assume a checkout of this branch, the repository root as the working directory and a new output path for each job.

## Installation

Tested on Linux x86-64 with CPython 3.11 and Blender 4.5.4 LTS via the official bpy wheel. Use separate Python environments so Blender's native dependencies cannot change the optimization environment. Install FFmpeg with libx264 for movies. A still does not need FFmpeg. Neither a browser, an X server nor a running Blender GUI is required.

```sh
python3.11 -m venv .venv
.venv/bin/python -m pip install -e '.[full,rendering]'
python3.11 -m venv .venv-cycles
.venv-cycles/bin/python -m pip install 'bpy==4.5.4'
export CYCLES_PYTHON="$PWD/.venv-cycles/bin/python"
ffmpeg -version
.venv/bin/python tools/render_recording.py --fetch \
  --recording web/data/research_full_box.json --at 10 --output outputs/box-still
```

On PowerShell use `Scripts/python.exe` inside each environment and pass the Blender interpreter as `--cycles-python`. Use `--fetch` once to fill the SHA-256 checked .cache directory with upstream visual assets. For an isolated node, copy the checkout and the populated cache privately, preserving paths and upstream licenses. No uploads are performed. No access to a robot is required. CPU is the default. Select `--device OPTIX`, `CUDA`, `HIP`, `METAL` or `ONEAPI` only with a compatible Blender build, driver and hardware. The worker checks for a matching device. The GPU and Windows paths have not been validated here.

## Directly from a simulation

```sh
.venv/bin/python tools/run_sequence.py --task mix --backend ci-ddp \
  --mode material --output outputs/mix
.venv/bin/python tools/render_recording.py --trace outputs/mix/replay/execution.npz \
  --task mix --output outputs/mix-preview --width 640 --samples 3 --fps 2
.venv/bin/python tools/render_recording.py --trace outputs/mix/replay/execution.npz \
  --task mix --output outputs/mix-1080 --width 1920 --samples 64 --fps 24 --threads 8
```

| Task | Input relative to run_sequence.py output |
|---|---|
| panel, box, assembly | replay/native/execution.npz |
| mix, rby | replay/execution.npz |

The adapter reuses the sequence exporter's task layouts, joint order, mobile base poses and measured hinge state. It checks ExecutionTrace conventions, object ordering, attachments and prescribed poses. It reads q and object_pose. The displayed base/tool layout is the pinned layout for that task. A changed fixture, tool or calibration requires a matching manifest and scene layout. A saved trace may come from a failed trial. Rendering it never marks the run as a pass. The integrated check used the mix material variant with a docked RBY1, an RB5-850E, admittance and matched point friction. This is a separate sensitivity test from the nominal controller evaluation.

## Experiment logger interface

[examples/measured_box.json](../examples/measured_box.json) is a complete three-sample **simulation-derived format example**. Replace the timestamps, calibrated instance transforms, articulated coordinates and poses with synchronized measurements. Store raw logs separately. This interface is an offline consumer and has no robot command channel.

```sh
.venv/bin/python tools/render_recording.py --experiment examples/measured_box.json \
  --at 10.05 --output outputs/experiment-frame
```

For a movie omit `--at`. The format name is `measured-xyz-xyzw-v1`. Provide a unique ASCII id, a strictly increasing vector times in seconds and a finite matrix q of shape samples × coordinates. Each instance specifies a unique id, a model.json path relative to `--web-root` (default web), joint_names in measurement order, q_indices, floating_base, and optional base_pose and locked_joints. Every coordinate maps exactly once. Positions use metres, joint angles radians and free roots use world [x,y,z,qx,qy,qz,qw] before joint coordinates. Orientations are unit quaternions. For fixed arms, base_pose places the calibrated base in world coordinates. Free objects need tracking of their own. For an opening box log the base pose and hinge angle independently. Supply static box fixtures under environment. Mesh URLs must have checksums in the repository catalogs. New hardware requires corresponding visual URDF, model manifest, calibration and pinned assets.

The fixed-rate movie uses nearest recorded samples, with earlier ties. Every requested tick, including the terminal sample, maps to a source index. Repeated samples are rendered once and reused by FFmpeg. Very sparse logs will look stepped. Inspect the JSON beside replay.mp4 for actual sample times, image hashes, URDF and input hashes, camera, spherical tool dimensions and the complete movie index. Movie length includes the last frame's display interval. No synthetic state interpolation, physics correction, or simulated disturbance overlay is baked into the film. The web player draws arrows separately.

## Gallery production

```sh
.venv/bin/python tools/prepare_cycles_library.py outputs/packed --mode poster
"$CYCLES_PYTHON" tools/render_cycles_library.py outputs/packed outputs/stills
```

Use `--ids` for a subset. The [gallery](https://overjs94.github.io/Contact_contraction/evaluation/gallery/) uses one path-traced representative frame per recording. Playback and orbit are interactive WebGL using the Cycles lighting probe and baked studio textures. The web images are 720 × 405 denoised previews at 3 samples. Offline jobs default to 1920 × 1080 at 32 samples. Increase samples for publication and inspect fast motion, occlusion and contact details. The Cartesian site demonstration has no robot visual mesh. A visual without a second link-position stream reports a null FK cross-check.

## Spherical contact audit

Dimensions below are read from the mounted URDF collision sphere and fixed transforms, in millimetres. TCP is the leading sphere surface. The RBY1 local tool axis points toward negative mount Z.

| Published setup | Mount | Center distance | Radius | TCP distance |
|---|---|---:|---:|---:|
| Panel, box, assembly, current three-Panda P arm | panda_link8 | 40 | 25 | 65 |
| Archived three-Panda comparison | panda_link8 | 140 | 25 | 165 |
| Mobile study Panda support | panda_link8 | 40 | 25 | 65 |
| Mixed study RB5 support | tcp | 40 | 25 | 65 |
| RBY1 point arm | ee_left | 120 | 15 | 135 |

The [current tool](../src/contact_transfer/models/tools/spherical_tip.urdf) was used for the [65 mm experiments](validation/short-tip/README.md). The [historical tool](../src/contact_transfer/models/tools/spherical_tip_165.urdf) remains available for the published comparison. New native traces carry the assembled arm URDF digests. For the first 65 mm trials keep `native/scene.xml`, `full/result.json` and the adjacent planning directory with the trace. The renderer uses these to select the correct visual model. Standalone older traces without model identity fall back to the historical layout.
