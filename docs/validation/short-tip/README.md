# Three-Panda experiments with a 65 mm spherical tool

[Coauthor guide](../../README.md) · [Historical solver comparison](../../sequence-cito.md) · [Cycles setup](../../local-cycles.md)

Each point tool has a **65 mm flange-to-surface distance** along the local positive Z axis. The [URDF](../../../src/contact_transfer/models/tools/spherical_tip.urdf) places the sphere center 40 mm from `panda_link8` and uses a 25 mm radius. The stem radius is 8 mm. Scaling the old stem mass at constant density gives 14.286 g. The sphere remains 50 g. The same rigid transform, inertia, collision and visual model go to planning, native execution and rendering. This convention does not change the grippers or the independent mobile benchmarks.

| [Panel · 13 s](panel-trace.json) | [Box · 15 s](box-trace.json) | [Assembly · 22 s](assembly-trace.json) |
|---|---|---|
| ![Panel](panel-trace-13000.jpg) | ![Box](box-trace-15000.jpg) | ![Assembly](assembly-trace-22000.jpg) |

Blender Cycles frames use measured poses. The links give the plan ID, arm URDF hashes and 65 mm TCP on every point arm.

## Nominal runs

| Trial and independent audit | Tools | Keyframes / intervals | MuJoCo | Measured outcome | Lowest loaded contact retention |
|---|---|---:|---|---|---:|
| [Panel](plans/panel/audit.json) | P/P/P | 9 / 8 | [Pass](plans/panel/full/result.json) | 0.407 mm and 0.118° final error, all tools released, jig supports 19.62 N | 99.55% |
| [Box](plans/box/audit.json) | G/P/G | 8 / 7 | [Pass](plans/box/full/result.json) | 60.048° final angle, 0.048° error | 100% |
| [Assembly](plans/assembly/audit.json) | G/P/G | 10 / 9 | [Pass](plans/assembly/full/result.json) | 25.001 mm insertion depth, 0.319 mm lateral error, leg released | 100% |

**Driver saturation in assembly.** Both finger drivers of arm 2 reached their 2.5 N·m limit for 12 consecutive samples at 27.501–27.512 s. The seven-axis arm joints retained at least 8.83 N·m of headroom. This trial met the existing simulation criteria. The release command and driver limits need review before hardware use. See [assembly](plans/assembly/effort.json), [panel](plans/panel/effort.json) and [box](plans/box/effort.json) effort logs.

The input consists of supplied contracted contact groups. The runs start from the archived task configurations with new geometry, no keyframe or trajectory caches, and the original acceptance tests. The framework solves source refinement, target posture and force allocation, then searches hardware types and assignments with transition costs. IPOPT handles the source and target nonlinear programs. Clarabel verifies fixed-geometry wrench feasibility. The interval backend is the repository's constrained CI-DDP implementation. The type letters denote the selected group order. P is a spherical point and G is a parallel gripper.

The automatic policy uses fixed-mode trajectory optimization for prescribed modes, including stationary force optimization and released-arm retreat. It keeps complementarity where a contact decision is unresolved. The zero-based restricted CITO intervals were **panel 4** (seating) and **assembly 5** (insertion). The box had no unresolved cells. These are 24 optimized transitions, of which two used restricted CITO. Comparing moving versus stationary intervals or totals across tasks does not rank solvers.

The new trials use MuJoCo 4.0.0, 1 ms steps and hybrid feedback. The manipulated objects are passive, without prescribed pose, object actuators, attachment triggers or welds. The box has a floating base and a passive hinge. Each physical verdict is a single nominal trial. Hardware performance, perturbation robustness and repeated success rates were not measured here. Functional site groups, multi-body extensions and the contact-coordinate integration rule are distinguished from the literal single-body manuscript formulation. Geometry checks are sampled.

### Selection and numerical failures

- The panel's G/P/P candidate failed IPOPT's step computation at keyframe 2 under both the [baseline](comparison/panel-GPP-nominal-key2.json) and [simple-bound](comparison/panel-GPP-bounds-key2.json) profiles. The small primal residual in the baseline did not override solver rejection. The automatic search proceeded to P/P/P. A different accepted type does not establish a global optimum.
- The box [rejected P/P/G](comparison/box-PPG-key0.json) after an initial unintended penetration of about 13.3 mm. The selected G/P/G uses one spherical support.
- Assembly interval 6 transfers load after insertion. The 16-cell CI-DDP solve failed its line search, the 32-cell solve reached its iteration budget, and the 64-cell solution passed. The [attempts](plans/assembly/full/planning/GPG_012/interval6-mesh-attempts.json) include both failures.

The original `full/result.json` files retain a false stage-completion flag. Their manifests record the tool and code used during the runs. In these initial manifests the prior code attached an incorrect MIT label to the point-tool profile. The authored tool is covered by the [bundled Apache-2.0 license](../../../src/contact_transfer/models/tools/LICENSE). The current exporter uses that license for new tools. The old audit did not classify `fixed_mode_dwell` and `fixed_mode_retreat` as optimizations. The adjacent `audit.json` files recompute that classification with backend, iteration, mode, objective, residual and full-geometry checks. This change does not alter the simulator verdict, tolerances or the separate manuscript scope test. Each trace summary records the scene, plan and raw trace digests. The small archive includes the numerical plans, reports and trace summaries. Run the physical command below to regenerate raw traces.

## Solver measurements

All CPU values are process seconds. Each native library used one numerical thread. Jobs shared the host, so wall times are diagnostic. The solver screens are limited to the indicated problems.

| Box keyframe 0 | Profile | Runs | Median CPU s | Validated output |
|---|---|---:|---:|---|
| [Source](comparison/box-source0.json) | IPOPT MX | 4 | 11.49 | ρ = 14.25895 |
| Source | IPOPT expanded, existing default | 4 | 5.15 | ρ = 14.25895 |
| [Target](comparison/box-target0.json) | IPOPT MX | 2 | 30.14 | J = −18.708534 |
| Target | Simple bounds | 2 | 26.23 | J = −18.708534 |
| Target | Expanded with simple bounds | 2 | 14.28 | J = −18.708534 |

The target option `--target-profile expand-bounds` remains opt-in. This one-keyframe timing does not establish a full-sequence speedup. The matched objective does not prove that the robot postures are identical.

### Moving interval screen

Box interval 1 is a fixed-mode move with 16 cells, 2,171 variables and 3,363 constraints. Both completed trials used the same endpoint and initialization hashes. CPU time includes formulation, solution and independent mechanical checks. This screen has one trial per method and no separate end-to-end physical success rate.

| Backend | Solver CPU s | Total CPU s | J | Primal residual |
|---|---:|---:|---:|---:|
| [CI-DDP](comparison/box-motion-ci-ddp.json) | 83.61 | 107.22 | 0.19691227 | 1.33e−7 |
| [IPOPT](comparison/box-motion-ipopt.json) | 85.28 | 107.14 | 0.19688747 | 1.77e−7 |
| FATROP structured | timeout | — | — | — |
| CI-DDP expanded SX | timeout | — | — | — |

The FATROP and expanded SX workers reached the external 280 s wall limit (exit 124) before returning an accepted trajectory. This limit includes worker setup. It is distinct from the solver CPU budget. There is no evidence here for a faster default on moving intervals.

The [solver study plan](../../open-solver-plan.md) covers the literature and the [CI-DDP terminology](../../direct-cito.md#ci-ddp-terminology-and-reference). For the structured backend see [Vanroye et al., Fatrop](https://arxiv.org/abs/2303.16746).

The experimental [FATROP interface](../../../src/contact_transfer/fatrop_interval.py) uses CasADi's manual stage layout. It places a copy $w_k$ of the next state in the local controls, evaluates the original implicit equations and contact constraints using $w_k$, and imposes $x_{k+1}-w_k=0$. Eliminating $w_k$ recovers the original NLP. This increases the number of variables and constraints. A result must pass both the lifted and original residual checks. The alternative `ci-ddp-sx` expands the evaluation, derivative and Hessian graphs and may consume substantial memory. Both are explicitly selected options. Neither trial fell back to IPOPT.

### Compact stationary force optimization

The opt-in `--interval-policy compact` groups consecutive cells only when the posture is fixed, the step length is constant, the enabled contacts agree and the cost has no coupling between consecutive force choices. Moving cells, retreat and unresolved contact choices retain the original formulation. For a block of identical cells with local decisions $z_i$ (effort, impulses and friction witnesses), feasible set $C$ and per-cell objective $f$, the optimal value satisfies

$$
\\min_{z_1,\\ldots,z_m \\in C}\\sum_{i=1}^m f(z_i)
= m\\min_{z\\in C} f(z).
$$

The solver minimizes the weighted cost and expands the solution into the original per-cell impulses and efforts. Each original time step passes through the mechanical validator. Different local numerical solutions are possible. A future model with force-rate limits, time-varying loads or a changing pose would require separate treatment.

[Box stationary intervals](comparison/box-dwells.json) 0, 2 and 6 were solved twice per policy in alternating order with CI-DDP. Each dropped from 1,169 to 74 variables. The sum of six CPU measurements fell from 60.18 to 24.72 s (2.43×). All reconstructed intervals passed independent checks. The largest paired objective difference was 0.0000231. This speedup applies only to the stationary subset.

The first compact box dwell also provided a small matched solver problem. All three backends used 74 original decision variables and 103 original constraints with the same initial vector, endpoints and 16 output cells. The FATROP lift adds auxiliary variables internally.

| Backend | Solver CPU s | Total CPU s | J | Primal residual |
|---|---:|---:|---:|---:|
| [FATROP](comparison/box-compact-fatrop-ocp.json) | 0.398 | 1.486 | 0.217030258 | 1.45e−9 |
| [CI-DDP](comparison/box-compact-ci-ddp.json) | 0.468 | 1.722 | 0.217030258 | 3.43e−8 |
| [IPOPT](comparison/box-compact-ipopt.json) | 1.119 | 1.994 | 0.217028771 | 7.82e−8 |

Each entry is one run. The condensed solver times say little about changing contacts or full-sequence success. Reproduce them with the moving-interval command below using `--policy compact --indices 0` and a fresh output directory.

The [complete box replay](comparison/box-compact-mujoco.json) changed only the three dwell solutions. It retained the original case ID and scene hash with a new plan ID. All three contact groups were maintained. The passive hinge reached 60.045° at the end of the 20 s trial.

A separate [panel run with simple bounds](comparison/panel-bounds-mujoco.json) reoptimized the full sequence, selected P/P/P again and passed with 0.337 mm final error. The two complete selection objectives differed by less than 2e−7. Different host loads preclude comparing these wall times.

[Panel](comparison/panel-dwells.json) and [assembly](comparison/assembly-dwells.json) used one paired pass each. On the panel, interval 5 [failed the initial line search](comparison/panel-compact-initial-failure.json). On this numerical failure only, the compact solver can restart CI-DDP from the same initial vector and scale the entire objective by the ratio of block count to cell count (2/16 here). It keeps the original constraints, remaining CPU budget and original objective for reporting. Including the retry, the three panel dwells took 7.43 CPU s versus 5.74 s for the baseline. The option is not universally faster.

On assembly, the three stationary optimizations took 9.79 CPU s versus 79.58 s. Interval 6 retained the 63 loaded cells and final release cell as distinct blocks, using 141 variables instead of 5,225. A [separate planning pass](comparison/assembly-dwells-first.json) returned the same objective values with different CPU timings. These timings exclude the initial adaptive-mesh search and refer only to the final matched grids.

Both additional complete replays used the same scene and case hashes as their baselines and a different plan ID. The [panel replay](comparison/panel-compact-mujoco.json) passed with 0.421 mm final error and a full release. The [assembly replay](comparison/assembly-compact-mujoco.json) passed with 25.001 mm depth and 0.321 mm lateral error. Both jaw drivers again reached their limits for 12 ms. The moving intervals were reused in each of these comparisons so that only the stationary optimization changed.

The separate stationary robustness diagnostic now checks combined point IK branches against the mounted URDFs. Its first previously valid branch intersected the panel after shortening the tool. This change does not count as a new perturbation trial.

### Assembly backend comparison

Both full searches independently reproduced the same ten keyframe state vectors and interface positions and rotations. The insertion (interval 5) uses restricted CITO on the same 16-cell grid. Its CI-DDP objective was 0.48604018 after 63 iterations and the IPOPT objective was 0.48599496 after 195 iterations. Primal residuals were 1.06e−10 and 4.23e−8 respectively.

The full interval sums were 2.96729404 and 2.96696865. These adaptive trials used different final meshes on interval 6 (64 cells for CI-DDP and 16 for IPOPT), so their sums do not compare identical discretizations. The observed wall times for insertion were 130.87 s and 414.52 s under unequal concurrent loads. No speedup estimate is inferred from those times.

[Per-interval comparison](comparison/assembly-backends.json) · [IPOPT physical result](comparison/assembly-ipopt-mujoco.json) · [IPOPT actuator limits](comparison/assembly-ipopt-effort.json)

Both full assembly simulations passed with 25.001 mm insertion depth and a successful leg release. Final lateral error was 0.319 mm with CI-DDP and 0.332 mm with IPOPT. Both reached the same finger torque limit for 12 ms. Scene, compiled model, controller, simulation step and MuJoCo version were identical. This is one run per backend. For the panel and box this study reports full runs using CI-DDP and the compact variant. It does not claim a new full-sequence IPOPT comparison on those two tasks.

## Reproduction

Run from the repository root with the full dependencies installed. Each independent timing or simulation run needs a fresh output directory.

```sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
base=docs/validation/short-tip/plans
for task in panel box assembly
do
  python tools/audit_full_trial.py --root "$base" --task "$task" --output "outputs/audit-$task.json"
  python tools/run_full_scenarios.py --tasks "$task" --variants full \
    --configuration "$base/$task/full/resolved-task-configuration.json" \
    --steps 16 --max-steps 64 --solver-cpu-seconds 600 --selection-search best_bound \
    --interval-backend ci-ddp --output outputs/nominal-65
done
python tools/compare_solver_profiles.py --task box --stage source --profiles base expand \
  --rounds 4 --output outputs/box-source.json
python tools/compare_solver_profiles.py --task box --stage target --profiles base bounds expand-bounds \
  --rounds 2 --output outputs/box-target.json
python tools/compare_dwell.py --task box --rounds 2 --execute --output outputs/dwell-65
for task in panel assembly
do
  python tools/compare_dwell.py --task "$task" --rounds 1 --execute --output "outputs/dwell-65-$task"
done
python tools/run_full_scenarios.py --tasks assembly --variants full \
  --configuration "$base/assembly/full/resolved-task-configuration.json" \
  --steps 16 --max-steps 64 --solver-cpu-seconds 600 --selection-search best_bound \
  --interval-backend ipopt --output outputs/ipopt-65
```

For the moving-interval screen, run the command once per backend in a fresh worker. Keep an external limit for plugins without an internal time budget.

```sh
for backend in ci-ddp ipopt fatrop-ocp ci-ddp-sx
do
  timeout 280 python tools/benchmark_sequence.py --task box --backend "$backend" \
    --policy transcribe --indices 1 --budget 180 --output "outputs/move-65/$backend"
done
```

The [old tool](../../../src/contact_transfer/models/tools/spherical_tip_165.urdf) is selected for recorded plans by its exact digest. The historical 165 mm evidence is separate. Replaying a historical endpoint with the current mount would change both contact geometry and joint torques.
