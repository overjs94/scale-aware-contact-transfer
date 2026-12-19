# Reproducing the contact transfer evaluation

[Evaluation and six Cycles stills](https://overjs94.github.io/Contact_contraction/evaluation/) · [Interactive replays](https://overjs94.github.io/Contact_contraction/) · [Solver derivation and grasp controls](solver-review.md) · [Controller equations](controller-allocation-2026-11-24.md)

The study starts with supplied contracted contacts and fixed selected tool layouts. The three nominal recordings in the gallery come from the archived study. The timing runs and modified-plan replays below are separate experiments. The gallery does not substitute a rendering of an optimized reference for measured motion.

## What changed

- Source refinement in the full planner now enables CasADi SX expansion for IPOPT. Use `--no-source-expand` for the previous full-planner behavior. The selected backend and expansion flag enter source cache identity. The benchmark's `base` remains unexpanded MX. The target and trajectory stages retain their old defaults.
- `--interval-seed minimum_acceleration` uses the minimum-norm solution of the endpoint equations. `--interval-seed ddp` and `--interval-seed fddp` use Crocoddyl to initialize a scalar path's timing, then enforce the two endpoint conditions. The final articulated contact-implicit NLP still uses CasADi and IPOPT by default. These are offline seeds. A contact-differentiable CI-DDP implementation and closed-loop CI-MPC are future work.
- A rejected profile leaves a failed trial in the report. Further rounds rebuild its problem in a fresh directory and the process returns a nonzero status after comparison. The reporting code withholds speed ratios on incomplete, failed or unmatched trials. The result file includes process times and per-profile summaries. A native crash still requires process isolation with `qualify_solver.py`.
- The measured visual geometry is packed outside the Blender process. The renderer has no access to a running controller and adds no simulation constraints. Published image metadata includes recording and mesh digests, camera, sample index, timestamp, plan identifier and the largest link-origin mismatch in the pack.

## Numerical evidence

[Original raw runs](validation/solver-review/) · [Additional trials and execution reports](validation/evaluation-suite/) · [Viewer data](../web/src/evaluation/evidence.json)

All times below are wall-clock medians in seconds on a shared CPU. Repetitions rotate execution order and start from the same inputs. They measure repeatability, not an independent task success rate. A speed ratio requires all paired trials to pass, matching grid sizes and contact names for CITO, and matched objective or margin within relative tolerance $10^{-6}$ or absolute tolerance $10^{-8}$. This retrospective reporting rule does not affect mechanical feasibility checks. No significance or universal solver ranking is claimed.

| Stage | Task | Reference | Variant | Passing repeats per setting | Conclusion |
|---|---|---:|---:|---:|---|
| III-B | Panel K0 | 1.269 | SX 0.710 | 6/6 | 1.79× |
| III-B | Free box K0 | 14.104 | SX 3.468 | 4/4 | 4.07× |
| III-B | Assembly K0 | 23.248 | SX 5.685 | 4/4 | 4.09× |
| III-C | Panel K0 | 15.323 | SX 17.176 | 4/4 | Keep MX |
| IV | Panel lift K1 → K2 | 62.818 | FDDP 50.821 | 4/4 | 1.24× |
| IV | Panel turn K2 → K3 | 67.794 | Minimum acceleration 45.237, FDDP 43.268 | 3/3 | Different final objectives |

The turn objectives are 0.481760543, 0.481690525 and 0.481622672 respectively. Main-solve iterations were 39, 32 and 40. The largest primal residual among those nine accepted runs was $3.59\times10^{-7}$. This does not establish a faster equal-quality FDDP solve on the turn. Both intervals maintain one grasp and two point contacts. Transition timing with contact creation or loss still needs study. SQP with OSQP and DAQP failed the source qualification and moving-interval SQP with OSQP hit a 150 s external wall limit. See [qualification records](validation/solver-review/).

With the new source setting, [validation across all keyframes](validation/evaluation-suite/source-validation.json) certified 9/9 panel keyframes. Box and assembly achieved 8/8 and 10/10 with 19 sites grouped into three functional contacts. Three representative point contacts alone yielded 0/8 and 0/10. The latter two tasks therefore use the grouped-site extension. These counts include repeated poses and source cache hits. They do not count full replans.

## Physics and scope

Each modified replay substitutes **one** independently checked interval. All other intervals and endpoints come from the revalidated archive. The nominal panel trajectory is 30.581 s. Results include jig load, tool release and peak and terminal tracking errors. See the [lift with minimum acceleration](validation/evaluation-suite/min-accel-lift/result.json), [lift with FDDP](validation/solver-review/panel-fddp.json) and [turn with FDDP](validation/evaluation-suite/fddp-reorientation/result.json). The panel is a passive free body. Internal gripper constraints remain active. There is no object weld, commanded object pose or object actuator. In the [separate gripper control](validation/solver-review/grasp.json), disabling pad contact increased the 50 ms drop of a 100 g block from 0.033 to 12.385 mm.

The study does not test learned contact inference, grasp acquisition from an arbitrary open pose, exhaustive tool reassignment, continuous collision safety, hardware performance or a new full replan of every task. The verification engine is MuJoCo. CRISP is optional and was not used here.

## Run the checks

Use the repository root, the [pinned native assets](framework-deployment.md) and an empty output directory. The published environment used Pinocchio 4.1.0, CasADi 3.7.2, MuJoCo 4.0.0 and Crocoddyl 3.2.1.1. The [previous qualification commands](solver-review.md) reproduce the first five timing rows.

```bash
python -m pip install -e ".[dev,full,shooting,rendering]"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
python tools/fetch_panda_meshes.py
python tools/fetch_robotiq_assets.py
python tools/validate_research_sources.py --output outputs/check-sources
python tools/compare_solver_profiles.py --task panel --stage cito --index 2 \
  --profiles base minimum_acceleration fddp --rounds 3 --output outputs/turn.json
python tools/replay_reoptimized_interval.py --task panel --index 1 \
  --seed minimum_acceleration --output outputs/min-accel-lift
python tools/replay_reoptimized_interval.py --task panel --index 2 \
  --seed fddp --output outputs/fddp-reorientation
python -m pytest -q tests/test_evaluation_suite.py tests/test_solver_review.py
```

## Recreate the visual scenes

Use a separate Python 3.11 environment for Blender 4.5.4 LTS and its NumPy ABI. The packer used pycollada 0.9.3 and trimesh 4.12.2. It requires the archived full-task schema, one explicit base pose per fixed robot and pinned Panda / Robotiq visual packages. Other robots require corresponding package mappings, hashes and visual import tests. The recorded joint layout and URDF digest must match. The maximum link-origin error allowed is 10 μm. This checks origins only. Visual skin alignment is subject to the upstream meshes and their local visual transforms.

```bash
python3.11 -m venv outputs/cycles
outputs/cycles/bin/python -m pip install bpy==4.5.4
for t in panel box assembly; do
  python tools/prepare_replay_render.py web/data/research_full_${t}.json outputs/${t}.npz --fetch
done
render_frame() {
  local task="$1"
  shift
  outputs/cycles/bin/python tools/render_cycles.py "outputs/$task.npz" outputs/stills \
    --threads 3 --width 1600 "$@"
}
render_frame panel --samples 18 --frames 3 --azimuth -42 --elevation 27 --zoom 1.045
render_frame box --samples 18 --frames 6 --azimuth -56 --elevation 25 --zoom 1.0
render_frame assembly --samples 18 --frames 6 --azimuth -32 --elevation 21 --zoom 1.02
render_frame panel --samples 16 --frames 2 --azimuth 117 --elevation 10 --focus 0 0 .6 --zoom 1.75
render_frame box --samples 16 --frames 4 --azimuth -43 --elevation 21 --focus 0 0 .68 --zoom 1.46
render_frame assembly --samples 16 --frames 5 --azimuth 28 --elevation 21 --focus .12 .06 .77 --zoom 2.2
```

Frame numbers select zero-based entries in the packed keyframe list. The file suffix is the nearest measured sample index. Use `--times` during packing to select other times. Oak, powder coat, machined surface, edge finish and studio lighting are display materials. The assembly cradle consists of the recorded fixed pads only. No inferred support structure is included. Upstream visual assets retain their [licenses](../THIRD_PARTY_NOTICES.md). Public artifacts contain still images and metadata, without additional raw mesh distributions.

To refresh the gallery, replace the matching six JPEG and JSON pairs in `web/src/evaluation/stills/` together. Run `python tools/publish_evaluation.py` to validate and regenerate the evidence file from deposited results. Rendering can vary across Cycles builds and hardware. The evidence check verifies the deposited file hashes rather than promising bitwise rendering reproducibility. Use `npm --prefix web ci` and `npm --prefix web run build` to bundle the static pages. Browser tests require Chromium. Interactive playback remains real-time WebGL.
