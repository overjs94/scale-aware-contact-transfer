# End-to-end interval evaluation

This paired benchmark used the historical 165 mm three-Panda tool. See the [65 mm study](validation/short-tip/README.md) for the current configuration. Use `--root docs/validation/research_2026-11-24/plans` with the sequence benchmark and replay commands to reproduce the historical data.

Both methods completed the 24 inter-keyframe optimizations in the auto policy. Each solver passed one full MuJoCo run for each of the three Panda tasks. Both also completed the six intervals for two mixed-robot handovers. All four handovers met the initial tracking and retention criteria. None met the stricter measured-wrench gate under the original controller and material. One nominal run per case does not estimate a probability of success.

[Machine-readable summary](validation/sequence-cito/summary.json) · [Per-case evidence](validation/sequence-cito) · [Full-coordinate pilot including failures](validation/sequence-cito/transcribe.json)

## Results

Each pair is **IPOPT / CI-DDP**. CPU times in the main table are from the separate, serial timing pass. They include transcription, initialization, solver calls, readout and independent interval checks. They exclude upstream optimization, model construction, physics, assessment and rendering. Lower objective is better within a row.

| Task | Intervals | CPU s | Objective sum | Relative change in J | Primary physical pass |
|---|---:|---:|---:|---:|---:|
| [Panel](validation/sequence-cito/panel) | 8 | 829.78 / 430.42 | 2.9319344 / 2.9318980 | -0.00124% | pass / pass |
| [Hinged box](validation/sequence-cito/box) | 7 | 925.59 / 472.75 | 1.9115186 / 1.9116897 | +0.00895% | pass / pass |
| [Table assembly](validation/sequence-cito/assembly) | 9 | 553.84 / 580.76 | 2.9650584 / 2.9653180 | +0.00876% | pass / pass |
| [RBY1 + RB5-850E](validation/sequence-cito/mix) | 3 | 23.91 / 58.55 | 0.9194062 / 0.9195458 | +0.01518% | fail / fail |
| [RBY1 + Panda](validation/sequence-cito/rby) | 3 | 20.78 / 56.40 | 0.8503457 / 0.8503482 | +0.00029% | fail / fail |

### Timing uncertainty

| Task | First pass CPU s | Serial solver-only CPU s | Serial interval wall s | Maximum change in saved arrays |
|---|---:|---:|---:|---:|
| Panel | 281.72 / 317.35 | 668.12 / 308.39 | 873.36 / 434.33 | 0 / 0 |
| Hinged box | 407.99 / 248.97 | 752.64 / 340.84 | 933.82 / 480.92 | 0 / 0 |
| Table assembly | 314.95 / 413.70 | 455.43 / 489.97 | 559.74 / 586.63 | 0 / 0 |
| RBY1 + RB5-850E | 30.81 / 87.43 | 20.03 / 54.72 | 24.12 / 59.24 | 0 / 0 |
| RBY1 + Panda | 23.96 / 65.66 | 16.68 / 51.09 | 21.00 / 56.95 | 0 / 0 |

The first passes ran under differing CPU contention. The repeat used a pinned CPU, one numerical thread, a 600 CPU second solver limit and 1,000 iterations. For the Panda tasks solver order alternated by interval. For the lifts the first method alternated by support arm. Other workers were active on the same virtual machine. The first-pass panel ranking reverses on the serial pass. The results support numerical and physical comparisons. The timing sample is too small and variable to choose a universal default. Repeat with randomized order on an idle target host before claiming a speedup. The extra timing runs do not increase the physical trial count.

The [full-coordinate pilot](validation/sequence-cito/transcribe.json) retained stationary degrees of freedom. CI-DDP completed 22/24 and IPOPT completed 21/24 on the first attempts. Panel interval 5 and assembly interval 6 failed in both methods. DDP rejected the curvature correction and line search, respectively. IPOPT exhausted its time limits. IPOPT also timed out on box interval 0. An isolated repeat of that dwell passed in 141.2 interval CPU seconds with a larger cap. The pilot used 180 CPU seconds for DDP and the IPOPT box, 600 for the other IPOPT cases. It is a failure diagnostic only. The auto runs always reduce the same 11 stationary or retreat intervals for both methods, including all the pilot rejections.

### Measured outcomes

| Metric | IPOPT | CI-DDP |
|---|---:|---:|
| Panel final position error (mm) | 0.7414 | 0.7085 |
| Box hinge error (deg) | 0.1403 | 0.1437 |
| Insertion depth (mm) | 25.0014 | 25.0014 |
| Insertion lateral error (mm) | 0.2969 | 0.2865 |
| RBY1 + RB5-850E final error (mm) | 6.7087 | 6.5669 |
| RBY1 + Panda final error (mm) | 7.1646 | 7.1506 |

### Handover diagnostics

Force and moment values are maximum **excesses** above the planner's envelopes. They are computed from native contact measurements, including the lever arms from the measured contact positions to the nominal contracted anchor. Changing the material changes the physical problem. The baseline, feedback and material rows have separate denominators.

| Support | Solver | Control and point friction | Motion and contacts | Force excess N | Moment excess N m | Strict pass |
|---|---|---|---|---:|---:|---|
| RB5-850E | IPOPT | Feedforward, 0.9 | pass | 0.7861 | 0.2194 | fail |
| RB5-850E | CI-DDP | Feedforward, 0.9 | pass | 0.4051 | 0.0000 | fail |
| Panda | IPOPT | Feedforward, 0.9 | pass | 0.3931 | 0.2866 | fail |
| Panda | CI-DDP | Feedforward, 0.9 | pass | 0.3900 | 0.2847 | fail |
| RB5-850E | IPOPT | Admittance, 0.9 | fail | 0.4013 | 0.0326 | fail |
| RB5-850E | CI-DDP | Admittance, 0.9 | pass | 0.4403 | 0.0000 | fail |
| Panda | IPOPT | Admittance, 0.9 | pass | 0.2667 | 0.0000 | fail |
| Panda | CI-DDP | Admittance, 0.9 | pass | 0.2653 | 0.0000 | fail |
| RB5-850E | IPOPT | Admittance, 0.8 | fail | 0.0000 | 0.0387 | fail |
| RB5-850E | CI-DDP | Admittance, 0.8 | pass | 0.0000 | 0.0000 | pass |
| Panda | IPOPT | Admittance, 0.8 | pass | 0.0000 | 0.0000 | pass |
| Panda | CI-DDP | Admittance, 0.8 | pass | 0.0000 | 0.0000 | pass |

The primary and feedback-only strict results are 0/2 for each solver. With the feedback controller and matched point friction the strict result is 1/2 for IPOPT and 2/2 for CI-DDP. The remaining IPOPT + RB5 case also fails the initial contact gate. No solver or gain was switched in response to an individual failure. The next controlled comparison should reserve force and moment headroom in planning, keep a fixed material and controller, and evaluate both solvers over the same distribution of starts and disturbance sequences.

## What changes with the solver

The [previous comparison](direct-cito.md) replaced one moving interval in each three-arm task. Here both solvers optimize **every interval**. A solve is a complete fixed-endpoint trajectory optimization over a pair of consecutive keyframes. It does not jointly move the keyframes or rerun the upstream choice of tools, contact groups and arm assignment. The upstream stages remain available through the framework CLI.

- [SolverSettings](../src/contact_transfer/optimization.py) separates the keyframe backend, trajectory initialization, interval backend and transcription policy. An explicit interval backend disables implicit reuse of rejected iterates. Accepted stage caches include the solver and policy. The benchmark uses clean directories.
- [solve_cito](../src/contact_transfer/trajectory.py) builds the same discrete dynamics, objective and constraints for each pair. IPOPT solves the sparse NLP. [ImplicitDDP](../src/contact_transfer/implicit_ddp.py) solves the implicit, constrained multiple-shooting problem with a stagewise backward pass, a forward Newton step and a line search. This is a local experimental implementation. There is no switch to IPOPT after a DDP rejection. A Crocoddyl timing seed is a separate option. No CI-MPC results are pooled here.
- The [factory](../src/contact_transfer/optimization.py) creates a new structured solver for every interval. NLP plugins use the same interval interface. Another solver that can consume this contract needs one adapter. A solver that requires a different contact or time-discretization model needs a separate equivalence study. Only IPOPT and CI-DDP are evaluated here.
- The [independent mechanical checks](../src/contact_transfer/full_validation.py) reconstruct the equations with URDF and Pinocchio. [MuJoCo](../src/contact_transfer/full_execution.py) receives controller references. The simulation evolves the object state through native contacts, gravity and joint dynamics. In the Panda experiments a gripper has internal linkage constraints. There is no equality constraint between the robot and a manipulated object.

### Which intervals require contact decisions?

Index $k$ denotes $K_k$ to $K_{k+1}$, starting at zero. The solver name is independent of the contact formulation. The scheduled modes, candidate set and available cells determine which complementarity rows exist. A known grasp uses its closure and admissible wrench constraints. A sticking point with exact no-slip constraints uses its compressive Coulomb disk. Both are fixed-mode trajectory optimization (TO). An optional point requires the unilateral law

$$
0\le p_n,\qquad 0\le g(q_{j+1}),\qquad p_n g(q_{j+1})\le\varepsilon_n,\qquad
\lVert p_t\rVert_2\le\mu p_n .
$$

When slip is unresolved, the dissipation residual $p_t^T v_t+\mu p_n\lVert v_t\rVert_2$ is also checked. The numerical smoothing, relaxation and step records are stored per interval. A stationary, closed support can have zero or positive reaction at zero gap and zero velocity. Eliminating those redundant products leaves its full force decision in the equilibrium equations.

| Three-Panda task | Fixed-mode object motion | Fixed object, including retreats | Restricted CITO |
|---|---|---|---|
| Panel to jig, G/P/P | 1, 2, 3 | 0, 5, 6, 7 | 4, jig |
| Free hinged box, G/P/G | 1, 3, 4, 5 | 0, 2, 6 | none |
| Table assembly, G/P/G | 1, 2, 3, 4 | 0, 6, 7, 8 | 5, insertion shoulder |

The 24 intervals include 22 fixed-mode intervals and two with unresolved candidates. The same tool labels at both endpoints do not rule out a new contact with a fixture or a second part. The [candidate generator](../src/contact_transfer/full_trajectory.py) still uses the task's contact schedule and support activation distance. It cannot discover an arbitrary unlisted contact partway through a distant free-flight interval. Physical collisions stay enabled throughout the replay.

With explicit backend selection, `auto` uses the [resting reduction](../src/contact_transfer/resting_trajectory.py) for configured stationary phases. Each cell keeps the object balance, actuator limits, contact impulses and grasp feasibility. The dwell grid is fixed. Released arms retain dynamics and variable step lengths during retreat. The constant gravity term is balanced by the actuators and contacts. With $J$ defined by tool velocity minus object velocity, the signed equations have the form

$$
M_j(v_{j+1}-v_j)+h_j(b_j-Bu_j)-\sum_i J_{ij}^{T}p_{ij}=0 .
$$

The motion cost includes time, normalized effort, velocity, pose tracking and the applicable contact regularizers. A sequence score is the sum of the interval objectives. The fixed dwell and unrestricted formulations have different feasible sets and costs. Scores are compared only within a task and a policy. The `transcribe` policy retains the full coordinates even on dwells. The legacy `inherit` default preserves the existing task configuration.

### Embodiments and low-level commands

The existing [robot catalog](models.md), RB5-850E servo example and [36-second mobile scenario](https://overjs94.github.io/Contact_contraction/?model=mobile_panel) cover different levels of validation. The catalog supplies mechanics, and the scene adapter supplies bases, tools, collision geometry, controllers and task checks. The existing full-task factory instantiates Panda arms. This study adds a [shared lift adapter](../src/contact_transfer/transfer_lift.py) and uses the same trajectory solver on both assemblies. Changing an interval backend needs no change to these models.

The RBY1 uses one edge gripper and one spherical support. The third support is a Panda or RB5-850E. Four endpoints at 0, 2, 6 and 8 s cover settling, a 60 mm lift and support withdrawal. The first two intervals have fixed contact modes. On the last interval the third support may still exert an impulse if its gap is zero. The grid is 4, 8, 6 cells. The 2 kg panel is passive. At the end it remains carried by the RBY1. This comparison stops at departure. It does not cover the 1.4 m drive, the remaining steps of the mobile example, a robot substitution in every box and assembly role or hardware.

For this docked phase the planner locks the base and torso and uses two arm subtrees. The tests compare the reduced mass matrices, biases and Jacobians with the common full model. The native scene uses one floating chassis with floor contacts, wheel torques, shared torso, fingers and arm position servos. The RB5 receives position commands. Given a planned world reaction expressed in the Jacobian's mixed frame, $\tau_{ff}=\operatorname{ID}(q,v,\ddot q_d)-J^T w$, the inner simulated servo uses

$$
q_{cmd}=\operatorname{clip}_{q}\left(q_d+K_p^{-1}(\tau_{ff}+K_d\dot q_d)\right),\quad
\tau=\operatorname{clip}_\tau\left(K_p(q_{cmd}-q)-K_d v\right).
$$

The RB5 effort range is the available URDF model's 10 N m per joint. Some runs reach this bound. This is not a manufacturer-certified torque envelope or evidence of a torque-command interface. The Panda uses torque commands with feedback and reaction feedforward. The common controller and the [handover replay](../tools/replay_lift.py) distinguish measured contact loads from planned loads.

A development trial exposed a 0.967 rad difference between the integrated dependent joints and the branch obtained by exact contact closure. The original IPOPT replay missed the pose target by about 56.7 mm. Both final lift solvers bound the dependent-coordinate reconstruction error by 0.02 rad at every step. An independent check recomputes the defect. This trust bound does not establish exact midpoint integration of every dependent joint. The development run is excluded from both final denominators.

### Physical criteria and sensitivity

Panda execution must pass the [full assessment](../src/contact_transfer/full_assessment.py), including tracking, handoff, task completion, native contact retention, actuator limits, geometry and sampled wrench capability. Sampled collision and force tests give no continuous-time certificate.

For the shared lift the initial motion/contact gate checks all endpoint errors below 15 mm and 0.08 rad, both pads and required tips present for more than 95% of their loaded windows, final support release, no unintended penetration deeper than 2 mm, effort limits and base tilt. A stricter audit also sums each native tool reaction about its contracted anchor every millisecond. It uses the same loaded periods and numerical allowances as the earlier mobile scenario. Point friction and normal-force excess must stay below 0.1 N and gripper moment excess below 0.01 N m. The stricter gate was added after the first replays. That distinction matters when reporting physical success.

The primary replay uses the original piecewise-constant reaction feedforward. A secondary controller interpolates reactions at cell centres and adds bounded translational point admittance to the joint reference via the damped tool Jacobian. For measured and planned reactions on the tool in world axes, it uses

$$
\delta x^+=\operatorname{clip}_{6\,\mathrm{mm}}\frac{\delta x+0.003\,\Delta t\,(f_m-f_d)}{1+\Delta t/0.4},\quad
\delta q=J_p^T(J_pJ_p^T+0.02^2 I)^{-1}\delta x^+ .
$$

The reference stops commanding a departing support at release. This variant changes interpolation and feedback together. A separate material sensitivity changes only the two point contacts in MuJoCo from $\mu=0.9$ to the planner's $\mu=0.8$, keeping pad friction, controller law, plan and scoring law fixed. Neither variant is a new solver trial. A tighter physical cone directly affects the measured friction test. The material sensitivity cannot establish solver superiority or replace a failed primary run.

The [65 mm follow-up](validation/transition-65/protocol.md#varying-point-admittance-at-fixed-plans) keeps 0.4 s as the default. Use `--admittance-time-constant-s` with the handover admittance or material profile to vary the decay and compliance on both points at once.

### Rendering

The [sequence viewer](https://overjs94.github.io/Contact_contraction/evaluation/sequences/)
includes URDF visual meshes for all five tasks. Each of the 18 combinations
replays a measured MuJoCo trace. Five separate Cycles stills identify the
particular CI-DDP run and sample used for each image. See the
[export and controller guide](sequence-viewer.md) and
[CI-DDP reference](direct-cito.md#ci-ddp-terminology-and-reference).

## Reproduction

Use the pinned Python environment from the repository and fetch the native assets. Create fresh directories. The paired timing jobs run sequentially within each task and alternate method order by interval. The native episodes in this audit used plans assembled from disjoint moving and stationary solves. The fresh paired runs independently reproduce the resulting interval arrays. For a clean rerun the standard auto path below directly generates all intervals.

```bash
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python tools/fetch_panda_meshes.py
python tools/fetch_robotiq_assets.py
python tools/fetch_rby1_assets.py
python tools/fetch_rb5_meshes.py
root=outputs/sequences
for task in panel box assembly; do
  python tools/benchmark_sequence.py --task "$task" --backend pair --policy auto --budget 600 --output "$root/timing/$task"
  for m in ipopt ci-ddp; do
    d="$root/full-$task-$m"
    python tools/benchmark_sequence.py --task "$task" --backend "$m" --policy auto --budget 600 --output "$d"
    python tools/replay_sequence.py --input "$d" --output "$d/replay"
  done
done
for task in mix rby; do
  support=rb5
  if [ "$task" = rby ]; then support=panda; fi
  for m in ipopt ci-ddp; do
    d="$root/$task-$m"
    python tools/benchmark_lift.py --support "$support" --backend "$m" --output "$d"
    python tools/benchmark_lift.py --support "$support" --backend "$m" --output "$root/timing/$task/$m"
    python tools/replay_lift.py --input "$d" --output "$d/replay"
    python tools/replay_lift.py --input "$d" --output "$d/admittance" --control admittance
    python tools/replay_lift.py --input "$d" --output "$d/material" --control admittance --match-point-mu
  done
done
python tools/report_sequences.py --root "$root" --output outputs/audit
```

A failed physical gate returns a nonzero exit code after saving the result. Run all comparisons and retain each failure. The report requires complete planning records, paired initial decision digests and dimensions, matched native scene and controller settings, the actual optimized trajectory arrays, plan identity and trace digests. The stress test uses `--policy transcribe`. Solver development and unsuccessful trials are never counted as additional successful physical repetitions.
