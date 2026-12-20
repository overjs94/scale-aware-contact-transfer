# Replaying an interval solver and controller pair

[Viewer](https://overjs94.github.io/Contact_contraction/evaluation/sequences/) · [Evidence, timing protocol and controller equations](sequence-cito.md) · [CI-DDP reference and scope](direct-cito.md#ci-ddp-terminology-and-reference)

The public site loads 18 prerecorded MuJoCo runs. Changing the interval solver keeps the task, controller, material and playback clock. The comparison table uses CPU times from the serial repeat and objectives from the original solve. The load results come from the native simulation. Browser rendering time never enters the solver timings.

| Task ID | Setup | Available execution modes |
|---|---|---|
| `panel`, `box`, `assembly` | Three Panda arms with hybrid motion–force feedback | `execution` |
| `mix` | RBY1 plus a position-controlled RB5-850E | `execution`, `admittance`, `material` |
| `rby` | RBY1 plus a torque-controlled Panda | `execution`, `admittance`, `material` |

Each row supports `ipopt` and `ci-ddp`. Both solve the actual intervals from the same supplied keyframes. The task sets the contact candidates. Optional contacts trigger restricted CITO. Prescribed modes use fixed-mode TO. Endpoint similarity alone does not exclude an intermediate optional contact. The box in this study is the original free hinged box. The [two-tray box](https://overjs94.github.io/Contact_contraction/?model=clamshell) has separate evidence.

The mixed setups cover the eight-second docked lift and support withdrawal. RBY1 arm commands use position servos. The floating chassis remains under wheel control. The original load feedforward uses point friction 0.9. The second mode adds smoothed feedforward and bounded point admittance. The third keeps this controller and changes the simulated tip friction to 0.8. The same solver plan is used in all three cases. This material sensitivity changes the physics. The website shows unsuccessful trials and the lowest contact retention during loading. See [all thresholds](sequence-cito.md#physical-criteria-and-sensitivity).

## Run a new trial

Follow the [native asset setup](sequence-cito.md#reproduction) and work from the repository root. Use a new output directory each time.

```bash
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python tools/run_sequence.py --task panel --backend ipopt --mode execution --output outputs/panel-ipopt-execution
python tools/run_sequence.py --task mix --backend ci-ddp --mode material --output outputs/mix-ci-ddp-material
```

The wrapper calls the same planners and independent replay gates as the study. It leaves the upstream selected tools and keyframes fixed. A nonzero exit indicates a rejected plan, failed assessment or runtime error. Inspect `planning.json` and, after execution, `replay/result.json`. Do not pool new attempts into the published measurements. This entry point does not perform hardware control.

## Build the static player

The clips and converted visuals are versioned. A normal web build needs neither Blender nor the native trace archive.

```bash
npm --prefix web ci
npm --prefix web run build
```

For a data refresh, first reproduce and audit the [sequence archive](sequence-cito.md#reproduction). The clip exporter rejects traces whose hashes or identities differ from the audited evidence. It keeps every 50th 1 ms sample, the nearest physics sample to every keyframe and the final state. Mobile root poses and passive object coordinates come from the simulator. Link frames are recomputed from the recorded coordinates using URDF kinematics. The compact clips contain no independent link-origin ground truth.

```bash
python -c 'from contact_transfer.assets import fetch_native_assets; fetch_native_assets(components=["visual-panda","robotiq_2f85"])'
python tools/export_sequence_viewer.py --base outputs/sequences --fetch
python tools/pack_sequence_meshes.py
```

The [mesh manifest](../web/src/evaluation/sequences/mesh/manifest.json) records the URDF visual sources and hashes. The converted triangle buffers and license notices are served locally. The browser verifies each buffer and clip before use. Use HTTPS or loopback for Web Crypto. WebGL 2 and gzip decompression support are required for interactive playback.

## Recreate the Cycles stills

Use the Python environment with pycollada and trimesh for packing. Set `CYCLES_PYTHON` to the interpreter with Blender's `bpy` 4.5.4 installed. These cameras only affect presentation. Each image sidecar records the input sample, plan ID, trace hash, URDF and visual asset hashes.

```bash
mkdir -p outputs/frames
python tools/prepare_replay_render.py web/src/evaluation/sequences/data/panel-ci-ddp-execution.json outputs/frames/panel.npz --web-root web --times 13
"$CYCLES_PYTHON" tools/render_cycles.py outputs/frames/panel.npz web/src/evaluation/sequences/stills --threads 3 --width 1360 --samples 13 --azimuth -43 --elevation 26 --zoom 1.02
python tools/prepare_replay_render.py web/src/evaluation/sequences/data/box-ci-ddp-execution.json outputs/frames/box.npz --web-root web --times 14
"$CYCLES_PYTHON" tools/render_cycles.py outputs/frames/box.npz web/src/evaluation/sequences/stills --threads 3 --width 1360 --samples 13 --azimuth -56 --elevation 25 --zoom 1 --two-tone
python tools/prepare_replay_render.py web/src/evaluation/sequences/data/assembly-ci-ddp-execution.json outputs/frames/assembly.npz --web-root web --times 22
"$CYCLES_PYTHON" tools/render_cycles.py outputs/frames/assembly.npz web/src/evaluation/sequences/stills --threads 3 --width 1360 --samples 13 --azimuth -32 --elevation 23 --zoom 1.015
python tools/prepare_replay_render.py web/src/evaluation/sequences/data/mix-ci-ddp-material.json outputs/frames/mix.npz --web-root web --times 4
"$CYCLES_PYTHON" tools/render_cycles.py outputs/frames/mix.npz web/src/evaluation/sequences/stills --threads 3 --width 1360 --samples 13 --azimuth -58 --elevation 21 --focus .3 0 .85 --zoom 1.13
python tools/prepare_replay_render.py web/src/evaluation/sequences/data/rby-ci-ddp-material.json outputs/frames/rby.npz --web-root web --times 4
"$CYCLES_PYTHON" tools/render_cycles.py outputs/frames/rby.npz web/src/evaluation/sequences/stills --threads 3 --width 1360 --samples 13 --azimuth -56 --elevation 21 --focus .4 .15 .82 --zoom 1.07
npm --prefix web run build
```

The five reference stills come from CI-DDP with the primary controller on the Panda tasks and the matched-friction controller on the two lifts. Changing the replay switches the measured motion and physics report. The labeled reference image stays fixed for each task.
