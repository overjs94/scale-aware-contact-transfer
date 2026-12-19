# Four-stage evaluation of functional contact transfer

[Interactive report](https://overjs94.github.io/Contact_contraction/evaluation/four-stages/) · [Equal-depth box replay](https://overjs94.github.io/Contact_contraction/?model=clamshell) · [Deposited runs](validation/four-stages/) · [Previous evaluation](evaluation-suite.md)

## What the experiments establish

The two new runs start from supplied small-scale contacts. The planner solves source refinement, target realization, hardware selection and restricted transitions. A separate MuJoCo controller executes the selected path. The discrete decision encloses the continuous subproblems. Solving each step once in a pipeline would not compare the transition costs of different tools.

The primary single-body experiment remains the panel. The articulated box and two-body assembly use extensions. All full executions here use three fixed Panda bases. The common optimization interfaces also accept other URDF-based models, subject to the requirements of their adapters. The complete scenario adapter currently requires one arm per functional group and builds Panda torque-control specifications. These results do not establish hardware transfer, success on a mobile base, or a learned contraction model.

## Four decisions and their implementation

| Decision | Variables and constraints | Implementation |
|---|---|---|
| III-B, small-scale refinement | Local site positions, eligible normal variations, a shared margin and separate witnesses for the disturbance vertices. Patch, cone and force bounds apply at the source scale. | `source_transfer.py`, `grouped_source.py`, `refinement.py`, CasADi and IPOPT, with an independent conic witness check |
| III-C, target realization | Transfer the material points at the new scale. Solve for the allowed geometry, joint configuration, target margin and vertex reactions, with FK closure, joint bounds and effort limits. | `full_scenario.py`, `paper_keyframe.py`, IPOPT. Exact fixed-geometry reductions use `full_static.py` and Clarabel or SCS. |
| Tool type and assignment | One admissible P or G per functional contact and one distinct physical arm per group, held throughout the sequence. Compare the objective across candidate sequences. | `sequence.py` and `full_pipeline.py`, finite enumeration or conditional branch and bound in Python |
| IV, transitions | State, velocity, control and contact impulses. Motion cost, momentum, integration, contact restrictions, limits and sampled geometry. | `full_trajectory.py` and `trajectory.py`, CasADi and IPOPT. Static holds use conic allocation. Arm release can use a separate NLP with the object stationary. |

### Equilibrium and scale

In angular-first coordinates let $d_j$ denote a disturbance vertex and $E$ the fixed load basis. For the selected contact capabilities, each scale has its own equilibrium problem. With the wrench maps signed for the object, the constraints take the form

$$
\sum_i A_i(q,p_i)w_{ij}+b(q)+\rho E d_j=0,\qquad
w_{ij}\in\mathcal C_i,\qquad j=1,\ldots,N_v.
$$

Here $b$ is the applied nominal load in the same coordinates as the vertex load. Hinge generalized forces are included for the box. The target additionally limits the reactions transmitted into the robot joints. For static force-on-object wrenches with robot Jacobians expressed in the same frame, $\tau_{rj}=g_r+\sum_{i\mapsto r}J_{ri}^{T}w_{ij}$. The source geometry is transferred, and all forces are recomputed at target scale. The dimensionless $\rho$ scales a specified polytope. Comparing absolute values across tasks with different bases or load definitions can be misleading.

The source cost is $\lambda_s J_{\rm geom}-\rho_s$. In these configurations the geometry weight is zero. Geometry still obeys the patch and trust-region constraints. For the target the active terms have the form

$$
J_k=\sum_i \|p_i-\hat p_i\|^2/\ell^2
+\lambda_n\sum_i(1-n_i^\top\hat n_i)
+\lambda_q\|D_q^{-1}(q-q_{\rm ref})\|^2-\rho_k .
$$

$D_q$ contains the joint ranges. The study keeps surface normals and gripper features fixed, and holds the point material site after the first keyframe. The reference rule follows the task configuration. The sequential IK branch and a previous-solution seed have different roles. A repeated keyframe may reuse an identical solution after rechecking it. For fixed geometry, a posture-minimizing solution that realizes the torque-free margin bound can receive a separable certificate. Otherwise the joint NLP remains necessary. The motion solver receives the selected endpoint configurations.

A cancellation in the two-tray source model left a moment at floating-point roundoff. Dividing an equilibrium row by this remnant made the problem ill-conditioned. For $a_i=\max(|b_i|,\|(ED)_{i,:}\|_2)$, rows below $64\epsilon_{\rm mach}\max_i a_i$ now use the smallest resolved scale, or one when all rows vanish. Only the row scale changes. The original loads, physical bounds and independent residual tolerances remain intact. See [the numerical record](validation/four-stages/scaling.json).

### Discrete search

For a type vector $c$, an injective assignment $\pi$ and realized endpoints, minimize

$$
J(c,\pi)=\sum_{k=0}^{K-1}J_k+\sum_{k=0}^{K-2}L_k.
$$

After $m$ accepted intervals the bound is $\sum_k J_k+\sum_{k<m}L_k+(K-1-m)L_{\min}$. Here $L_{\min}=0$ because motion penalties are nonnegative. The planner skips a candidate only if this bound exceeds the incumbent by more than the comparison guard. A measured violation of the bound invalidates the search. Equal costs preserve the original enumeration order. A different IK branch may give another answer. A local solver failure cannot certify infeasibility of the underlying continuous problem.

- `exhaustive` evaluates all candidate sequences that survive screening. `bounded` visits them in input order. `best_bound` sorts the keyframe lower bounds before requesting transitions.
- The single-arm IK cache includes the complete model, base transform, tool, frame, target, normal and seed. Failed preflight never enters the accepted problem cache. Neither collision nor combined feasibility is inherited from a cached IK request.
- A configuration can restrict `allowed_contact_types` by group, within the physical interfaces already declared by the adapter. A forced layout identical to the selected layout is labeled an identity control. Its planning time cannot be used as an independent observation.
- The [three-way comparison](validation/four-stages/discrete.json) shares stage records and compares decisions and requested intervals. It cannot establish a cold-start wall-time improvement.

### Motion and execution

For each step, with signed contact Jacobians,

$$
M(q_l)(v_{l+1}-v_l)=h_l(Bu_l-b_l)+\sum_i J_{i,l}^\top P_{i,l},\qquad
0\le g_{i,l+1}\perp P_{i,n,l}\ge 0,\qquad
\|P_{i,t,l}\|\le\mu_i P_{i,n,l}.
$$

Point contacts in these runs are restricted to sticking when active. Grasp closure and the admissible gripper wrench set apply on the prescribed intervals. A constant tool type does not guarantee constant configuration or load. The static reduction is conditional on a stationary phase. The optimization uses a contact-coordinate midpoint update. The independent original integration check is reported separately in the equation contract. This study does not claim literal equality to all equations in the draft, continuous collision certification, unconstrained mode discovery or an optimal number of intermediate contacts.

The optional timing methods solve on normalized progress, with $\delta=1/N$,

$$
s_{i+1}=s_i+\delta v_i+\tfrac12\delta^2 u_i,\quad
v_{i+1}=v_i+\delta u_i,\quad
(s_0,v_0)=(0,0),\quad(s_N,v_N)=(1,0).
$$

Crocoddyl DDP and FDDP use a terminal cost followed by an endpoint correction. The mim-solvers CSQP option imposes hard endpoints and nonnegative speed. Its KKT residual, dynamics, monotonicity and endpoints are checked before lifting the seed to robot IK, contact velocity projection, force allocation and the full motion NLP. These reduced optimizers are useful initialization methods. The results do not benchmark full-order CI-DDP, [CI-MPC](https://arxiv.org/abs/2107.05616), [ROM-CIMPC](https://arxiv.org/abs/2502.15630) or ContactBench as end-to-end alternatives. CRISP was not used.

The new box is a free body with a passive hinge. Both 500 × 320 mm trays have 100 mm outer depth, and the base and lid walls are 16 and 8 mm thick. The masses are 1.75 kg and 0.75 kg. Each link uses a uniform-density composite inertia with handle and connector solids included where present. The opening-arm mount shifted 60 mm for reach. The original shallow-lid reference remains available. The grouped source model has 19 force sites in three functional groups. The simulated sequence begins in a grasp and ends with the box held open. Approach from a distance and release are outside this run.

The control policy uses reaction feedforward, measured contact feedback, joint impedance and physical jaw servos. No actuator or equality constraint drives the object. Six internal equalities couple the two grippers. The [initial support ablation](validation/four-stages/native-ablation/comparison.json) records all 200 motor command vectors during a fresh 0.2 s closed-loop replay. The recorded pose prefix agrees with the original. The second rollout applies these exact motor commands open loop with robot–object contact disabled. The base drops 0.418 mm with contact and 197.181 mm without contact. Feedback diverges if rerun on a falling object, which is why the control replays the commands. The test isolates initial support and makes no claim about acquisition or the rest of the motion.

## Results and interpretation

The [box](validation/four-stages/plans/box/full/result.json) reached 59.610° for a 60° target. Maximum base position error was 0.881 mm. All three contact retention fractions were 1.0. The 20.001 s rollout used 1 ms native steps. Among 24 layouts one reached the complete-plan gate. PPG on assignment 012 left the target material-point trust region at opening. This is a limitation of the fixed site and local solution. It does not rule out two point supports with another tool mount or a planned regrasp.

The [full panel run](validation/four-stages/plans/panel/full/result.json) used best-bound ordering with CSQP timing seeds. Its 30.581 s simulation passed. Final and peak position errors were 0.735 and 3.953 mm. The edge retention fraction was 0.999956 and both tip fractions were 1.0. The [lift-only change](validation/four-stages/panel-csqp/result.json) had 0.742 mm final position error. The latter revalidates the other seven intervals from the archive. Neither observation estimates a population success rate.

### What selected the gripper

The full panel search considered 12 layouts, including six permutations for each tool vector. Ten candidates failed the local reach screen. There were 25 distinct IK requests and 41 reused requests. The surviving layouts had the following costs after solving the alternative to completion.

| Panel tools | Keyframe sum | Transition sum | Total cost |
|---|---:|---:|---:|
| GPP | −67.035668 | 2.931931 | **−64.103738** |
| PPP | −33.510311 | 2.928865 | −30.581446 |

The keyframe terms, including robustness, drove the decision. The PPP motion term was 0.003065 lower. Both bounded methods requested 8 accepted intervals against 16 for enumeration, with the same GPP winner. The PPP lower bound of −33.510311 already exceeded the GPP cost. There was no extra benefit from sorting on this example. The fresh PPP comparison covers planning. The earlier [forced PPP simulation](validation/research_2026-11-24/types-v1/panel/PPP/result.json) reached the jig and passed tracking but failed contact retention. That execution uses the earlier trajectory.

### Independent cone checks

These pointwise comparisons use the **original reference scenarios** with the same object pose, material points, nominal load, disturbance basis and hardware assignment per task. Each hardware layout receives a compatible IK posture and native geometry check. This is separate from the complete sequence comparison. The numerical tolerance supplied to both solvers was $10^{-7}$. A dash denotes an unavailable tool interface. Rejected entries refer to the frozen system only.

| Reference task | PPP | PPG | GPP | GPG |
|---|---:|---:|---:|---:|
| Panel K3 | 3.024 | — | 8.250 | — |
| Original box K4 | rejected | 5.640 | 0.950 | 15.151 |
| Assembly K3 | rejected | rejected | rejected | 8.199 |

[Clarabel](validation/four-stages/clarabel/) and [SCS](validation/four-stages/scs/) agreed on the 6 accepted and 4 rejected cases. The maximum absolute margin difference on the accepted cases was $4.93\times10^{-6}$ or less. The original box PPG Clarabel status was `AlmostSolved` with a passing independent primal check. These margins are numerical estimates, not rigorous optimality certificates.

### Solver profiles

The [eight paired studies](validation/four-stages/) contain 65 successful stage trials. The stage-specific pass checks are distinct from end-to-end physical execution. Times below are medians in seconds. Each comparison uses the same baseline in the same group. Concurrent jobs shared four CPU cores. Both process and wall times are retained. The small number of repeats limits statistical conclusions.

| Task and stage | Rounds | Base | Alternative | Median | Same metric in all rounds |
|---|---:|---:|---|---:|---|
| Panel III-B K0 | 4 | 1.38 | SX expansion | 0.81 | Yes |
| Panel III-B K0 | 4 | 1.38 | SPRAL / SX + SPRAL | 1.69 / 1.06 | Yes |
| Panel III-C K0 | 3 | 27.20 | SPRAL / SX + SPRAL | 30.03 / 24.65 | Yes |
| Box III-C K0 | 2 | 30.81 | SX + SPRAL | 45.84 | Yes |
| Assembly III-C K0 | 2 | 37.49 | SX + SPRAL | 59.64 | Yes |
| Panel IV lift K1–2 | 4 | 50.29 | Minimum acceleration / DDP / FDDP | 49.31 / 52.57 / 47.10 | Yes |
| Panel IV lift K1–2, separate block | 2 | 75.27 | CSQP | 42.33 | No |
| Box IV opening K4–5 | 2 | 106.84 | FDDP / CSQP | 139.33 / 126.36 | No |
| Assembly IV insertion K5–6 | 2 | 152.35 | FDDP / CSQP | 190.98 / 308.46 | Yes |

The matching test uses the corresponding round's $\rho$ for the first two stages or motion objective for IV, relative tolerance $10^{-6}$ and absolute tolerance $10^{-8}$. IV also requires matching contacts and node count. A matched scalar metric does not prove identical postures, impulses or unique solutions. For example, the separate panel CSQP block produced 0.482058758 against 0.482044545. Its wall-time ratio is excluded. The ProxQP subproblem in CasADi SQP was rejected on the source. The other two ProxQP processes exceeded a 150 s wall limit, including setup. These three probes are recorded separately from the 65 trials.

Keep SX expansion on the source. The panel target benefited from SX + SPRAL while the other two targets slowed down. FDDP initialization saved about 6% on the panel lift and increased time on insertion. No alternative has demonstrated uniform superiority. Keep the base target and motion profiles as defaults. The next useful comparisons are matched contact-aware trajectory solvers on identical physical tasks, time budgets and contact models, followed by repeated native trials across seeds, disturbances and embodiments.

## Reproduction

Use a new output directory for each full run. Python 3.12, CasADi 3.7.2, Pinocchio 4.1.0, MuJoCo 4.0.0, Clarabel 0.11.1, SCS 3.3.2, Crocoddyl 3.2.1.1 and mim-solvers 0.3.0 were used. The visual assets retain their upstream licenses.

```bash
python -m pip install -e '.[dev,full,alternative-solvers,constrained-shooting,rendering]'
python tools/fetch_panda_meshes.py
python tools/fetch_robotiq_assets.py
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

python tools/build_clamshell.py --check
python tools/run_full_scenarios.py --tasks box --variants full \
  --configuration configs/clamshell.json --output outputs/box-study
python tools/ablate_native_contacts.py --root outputs/box-study \
  --task box --seconds .2 --output outputs/contact-off

python tools/run_full_scenarios.py --tasks panel --variants full \
  --configuration configs/panel-study.json --interval-seed csqp \
  --selection-search best_bound --max-steps 16 --solver-cpu-seconds 240 \
  --output outputs/panel-study
python tools/compare_contact_search.py --task panel --configuration configs/panel-study.json \
  --interval-seed csqp --output outputs/comparison
python tools/replay_reoptimized_interval.py --task panel --index 1 --seed csqp \
  --output outputs/lift-only

for b in clarabel scs
do
  python tools/compare_type_capacities.py --backend "$b" --tolerance 1e-7 \
    --output "outputs/poses-$b"
done
python tools/compare_solver_profiles.py --stage source --rounds 4 \
  --profiles base expand spral expand-spral --output outputs/source.json
python tools/compare_solver_profiles.py --stage target --rounds 3 \
  --profiles base spral expand-spral --output outputs/target.json
for task in box assembly
do
  python tools/compare_solver_profiles.py --stage target --task "$task" --cpu 180 \
    --rounds 2 --profiles base expand-spral --output "outputs/$task-target.json"
done
python tools/compare_solver_profiles.py --stage cito --index 1 --rounds 4 \
  --profiles base minimum_acceleration ddp fddp --output outputs/lift.json
python tools/compare_solver_profiles.py --stage cito --index 1 --rounds 2 \
  --profiles base csqp --output outputs/csqp.json
python tools/compare_solver_profiles.py --stage cito --task box --index 4 --cpu 180 \
  --rounds 2 --profiles base fddp csqp --output outputs/hinge.json
python tools/compare_solver_profiles.py --stage cito --task assembly --index 5 --cpu 180 \
  --rounds 2 --profiles base fddp csqp --output outputs/insertion.json
```

The profile tool uses [the original tasks](validation/research_2026-11-24/plans/) and checks fixed endpoint records before measuring a moving interval. For the discrete comparison the deposited panel planning directory was copied into the comparison output before the exhaustive run. That allowed reuse of 26 matching, revalidated stages. The other eight intervals were then solved. Starting without that directory is supported. The source tree, mechanical models, solver configuration and package versions are fingerprinted. The two-tray run started before the new search instrumentation and optional timing profiles were added. The full panel run used the instrumented planner before the additional III-C profile switch. Per-run manifests retain the actual solver options and code digests. Later changes intentionally invalidate automatic reuse.

To probe an experimental backend, isolate each stage. For example, `timeout 150s python tools/qualify_solver.py --stage target --backend sqp-proxqp --output outputs/probe.json` has a process wall limit, including setup. Record exit 124 as a timeout even if no JSON was written. A timeout says nothing about physical feasibility. See also [the earlier DAQP, OSQP and FDDP trials](solver-review.md).

To check a different III-C numerical profile in a new study, pass `--target-profile expand-spral` to `run_full_scenarios.py`. This leaves the CITO graph and its linear solver untouched. The archived complete runs use the base target profile.

### Rendering and evidence

```bash
python tools/export_full_recording.py --root outputs/box-study --task box --web web \
  --dataset-id clamshell --title 'Equal-depth box opening'
python tools/prepare_replay_render.py web/data/clamshell.json outputs/clamshell.npz --fetch
# Run the next command in the Blender Python environment described in evaluation-suite.md.
python tools/render_cycles.py outputs/clamshell.npz outputs/frames \
  --frames 1 6 --azimuth -53 --elevation 23 --two-tone --width 1600 --samples 12 --threads 2
```

The `export_full_recording` command updates the named web dataset. Use a staging copy of the viewer for a separate recording. Measured joint states, mesh asset digests, scene hashes and camera matrices are retained. `tools/publish_four_stages.py` rebuilds the public tables from the deposited study and checks accounting, measured frames and paired metrics. The public site ships a recorded replay, with no Python solver process or external tracking service.
