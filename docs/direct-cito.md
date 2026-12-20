# Direct optimization of a keyframe interval

The experiment replaces one moving interval in each archived three-arm plan and runs the resulting full episode in MuJoCo. The selected tools, assignments, conditioned keyframes and all other intervals are fixed. This isolates the trajectory stage. It gives no new measurements of learned contraction, refinement, tool selection, or physical hardware.

The [audit summary](validation/direct-cito/summary.json) links each initial solution to a recorded execution by identity and file digest. [Per-case evidence](validation/direct-cito/) includes decision arrays, iterations, timing records, replanned suffixes, failed updates and native assessments. The CI-DDP and CI-MPC labels below refer to implementations in this repository. The default solver remains IPOPT.

## CI-DDP terminology and reference

Gijeong Kim, Dongyun Kang, Joon-Ha Kim and Hae-Won Park,
[“Contact-Implicit Differential Dynamic Programming for Model Predictive Control with Relaxed Complementarity Constraints”](https://doi.org/10.1109/IROS47612.2022.9981476),
IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2022, pp. 11978–11985.
[BibTeX](../web/src/evaluation/sequences/kim2022.bib) · [Author listing](https://github.com/kdyun0118/kdyun0118.github.io/blob/ff115d482071b09d39512434fa5f18c82e372f24/_data/publications.yml#L215-L229)

The citation identifies related work on contact-implicit DDP for MPC. Our
[experimental solver](../src/contact_transfer/implicit_ddp.py) applies
primal-dual Newton iterations with a constrained Riccati recursion to the
same implicit multiple-shooting graph as IPOPT. It directly updates the
interval solution. We have not reproduced the paper's MPC implementation,
timings or hardware results. The [full sequence comparison](sequence-cito.md)
uses offline interval solves. Only the separate feedback study below
replans from measured states.

## Matched timing

Median CPU seconds over three fresh processes per case and configuration. Each row uses the same initial decision vector, verified by SHA-256, and the same constraints. The solver column includes solver setup, derivative construction and the IPOPT feasibility phase when used. The interval column also includes seeding, transcription, result extraction and native validation. Rendering, reference projection, MuJoCo and any feedback solves are excluded. The scripts save wall times separately. Each timed process used one fixed logical CPU, with the other replays restricted to different CPUs. Treat this as a small same-machine comparison.

| Movement | IPOPT solver | DDP solver | IPOPT interval | DDP interval | DDP interval, serial readout | IPOPT objective | DDP objective |
|---|---:|---:|---:|---:|---:|---:|---:|
| Panel | 31.14 | 16.85 | 38.14 | 21.11 | 31.63 | 0.482045 | 0.482067 |
| Box | 38.06 | 15.58 | 44.63 | 20.01 | 34.20 | 0.229930 | 0.229955 |
| Assembly | 67.80 | 41.44 | 73.57 | 45.92 | 96.49 | 0.485665 | 0.485711 |

The DDP columns use batched readout unless marked serial. This option builds a single multi-output CasADi function to extract trajectory fields, contact residuals and gripper witnesses from the converged point. It leaves the optimization steps unchanged. The benchmark checks all saved decision arrays against the trajectory issued for simulation. The comparison includes 27 timed initial optimizations. Timing repetitions do not count as independent physical trials.

The insertion illustrates why cost alone is insufficient. At the last cell IPOPT predicts approximately 3.12 N at shoulder 0. DDP assigns less than 0.001 N there. The first 15 cells carry less than 0.001 N at each shoulder in both plans. These are predicted normal impulses divided by step length. Different load distributions can have similar cost and satisfy the same inequalities. Neither value is a measured contact force.

The number of variables and constraints was 1,784 and 2,834 for the panel, 2,171 and 3,363 for the box, and 2,502 and 4,002 for assembly. Batched DDP reduced median interval CPU time by 44.7%, 55.2% and 37.6%, respectively. The objectives increased by 0.00465%, 0.01100% and 0.00954%. The DDP and IPOPT motion iterations were 35 vs 49, 18 vs 37 and 48 vs 101. Iterations have different computational costs. IPOPT's feasibility work on the panel and box is included in time and logged separately from motion iterations.

## Physical execution

All nine completed episodes passed the native checks. The first MPC variant hit the 180 CPU second budget at the first measured update in each task. Each timeout counts as an end-to-end failure. Its success rate conditional on finishing simulation is undefined. The improved variant passed all nine measured updates. Each row represents one attempt per task. This is a nominal comparison across three distinct tasks, with no random perturbations or independent repetitions of physics.

| Method | Initial solve | Full execution completed | End-to-end pass | Panel position error (mm) | Box hinge error (deg) | Insertion lateral error (mm) |
|---|---:|---:|---:|---:|---:|---:|
| IPOPT | 3/3 | 3/3 | 3/3 | 0.742 | 0.1399 | 0.295 |
| CI-DDP | 3/3 | 3/3 | 3/3 | 0.742 | 0.1403 | 0.286 |
| CI-MPC, reset barrier | 3/3 | 0/3 | 0/3 | — | — | — |
| CI-MPC, retained barrier and filter | 3/3 | 3/3 | 3/3 | 0.735 | 0.1404 | 0.333 |

All completed insertions reached 25.001 mm depth. The auditor checked the compiled MuJoCo model, scene, controller configuration, initial recorded robot and object poses and 1 ms simulation step across completed comparisons. MuJoCo 4.0.0 and CasADi 3.7.2 were used. The raw traces are hashed in the summary and can be regenerated with the commands below. Only compact evidence is tracked here.

### Additional MPC work

The initial DDP plans used by both MPC variants matched the corresponding open-loop decision arrays exactly. The table gives the **additional** times summed over three updates of the filtered variant. The solve column includes measurement, extraction and independent validation. The complete update includes reprojecting the episode and checking collisions. These are single in-simulation measurements under concurrent load. Use the timing table above for controlled initial comparisons. In the summary, initial_cpu_s and optimization_cpu_s describe individual replay jobs, separate from the medians.

| Task | Iterations at 4 / 8 / 12 | Solve CPU (s) | Complete update CPU (s) | Complete update wall (s) | Composite planned $J$ |
|---|---:|---:|---:|---:|---:|
| Panel | 3 / 2 / 2 | 20.10 | 161.26 | 362.16 | 0.484724 |
| Box | 3 / 3 / 3 | 24.45 | 195.78 | 245.01 | 0.230873 |
| Assembly | 13 / 11 / 13 | 25.94 | 94.14 | 116.05 | 0.486059 |

The independent audit matched every new suffix to the measured root, fixed clock and terminal keyframe. Each suffix changed future contact impulses relative to the preceding plan. The slowest part of replanning was rebuilding and checking the tracking reference. A performance follow-up should cache unaffected intervals and revalidate the splice and changed suffix. No real-time deployment was attempted.

The comparison includes the reset-barrier failures. Development trials with earlier code are excluded. In particular, a panel process encountered a readout version mismatch before applying its first update and an assembly process was stopped before the first update. Both filtered cases were rerun from the beginning in fresh processes.

## Protocol

| Case | Zero-based interval | Movement | Tools | Extra contact candidates |
|---|---|---|---|---|
| Panel | 1 → 2 | lift the panel 80 mm | GPP | none |
| Box | 4 → 5 | open the lid from 30° to about 53.8° | GPG | none |
| Assembly | 5 → 6 | lower the leg 70 mm into the socket | GPG | three leg–tabletop shoulder contacts |

G denotes a force-limited gripper and P a spherical point tool. The box is the original hinged task in the November archive. All cases use supplied robot contact modes. The insertion tests unilateral contact activation. The first two cases primarily test constrained dynamics with sustained contact. These three cases cannot establish general contact sequence discovery.

All methods use the same 16-cell CasADi MX transcription, smooth IK and nominal force seed, contact-coordinate midpoint chart, joint and effort bounds, gripper witness set, pose targets, friction law, relaxation parameters, and terminal conditions. Each time step varies between 90% and 110% of the nominal step. There is no fixed total-time equality. Quaternions use a three-coordinate terminal orientation residual and a sign test. A fresh output directory prevents failed iterates and dense reference caches from becoming a solver input.

The compared objective is the initial full-interval value from the shared graph. With $p$ normalized by characteristic length, rotation cost $\ell_R$, contact witnesses $w$ and optional tangent ratios $r$, it has the form

$$
J = \sum_{k=0}^{N-1} h_k
\left(\|\tau_k\|^2_{Q_\tau}+\|v_k\|^2_{Q_v}+0.1+
\sum_b [250\|e_{p,b,k}\|^2+50\,\ell_{R,b,k}]
+\sum_c\gamma_c\|r_{c,k}\|^2\right)
+\sum_{k,c}\frac{10^{-6}}{h_k}\|w_{c,k}\|^2 .
$$

The implemented contact terms depend on the selected capabilities and coordinates. The exact code is in [solve_interval](../src/contact_transfer/full_trajectory.py) and [solve_cito](../src/contact_transfer/trajectory.py). Angular components precede linear components in generalized body velocities. The momentum defect uses $M(q_k)(v_{k+1}-v_k)-h_k(B\tau_k-b_k)-\sum_c J_{c,k}^\top P_{c,k}$. The contact chart integrates the independent coordinates and solves closure for dependent joints. The checks also report the dependent joint midpoint reconstruction discrepancy.

### Compared methods

* **IPOPT** uses the existing adaptive barrier profile. Its zero-cost primal feasibility phase runs when the common seed fails validation and is included in the timing. The insertion seed passes the initial check.
* **CI-DDP** here means the repository's experimental implicit, equality-constrained multiple-shooting DDP implementation. It solves the entire trajectory with a nonlinear primal-dual iteration and stagewise Riccati elimination. It uses CasADi for differentiation and NumPy/SciPy for linear algebra. The path skips the IPOPT feasibility phase and never calls an NLP solver for the motion. It differs from the optional Crocoddyl timing seed.
* **CI-MPC** here means a shrinking-horizon policy using that same full DDP solve initially. The offline optimization is shared mathematically. Its additional work is measured at knots 4, 8 and 12. At each update, native robot and object configurations and velocities become the root boundary. The previous plan supplies the warm start. All remaining dynamics, contact variables, controls and states are solved through the original goal on the already issued time grid. The simulation pauses for optimization, independent checks, IK projection and geometry checks. Timing includes those pauses separately. This is a simulation experiment with perfect state sensing. It supplies no real-time guarantee.

These names describe local implementations. No upstream author's implementation or published performance figure is being benchmarked. In particular this MPC uses the same CITO transcription as the baseline throughout the remaining horizon. Its architecture differs from a specialized differentiable contact simulator with an online Newton policy.

### Backward and forward passes

Let $s_i=(q_i,v_i,a_i)$ include gripper apertures. Write $w_i=(\tau_i,h_i,P_i,\text{auxiliaries},s_{i+1})$ with only independent variables retained. The inequalities have the form $c(x)\le0$. For positive slacks $d$ and multipliers $z$, define $A=c'$, $r_p=c+d$, $r_c=d\odot z-\mu\mathbf1$. Eliminating slack and dual increments yields

$$
W=\nabla^2_{xx}\mathcal L + A^\top \mathrm{diag}(z/d)A,\qquad
g=\nabla_x\mathcal L+A^\top((z\odot r_p-r_c)/d).
$$

The exact Lagrangian Hessian includes dynamics and contact curvature. The backward recursion adds the next value function and its pending equalities. For each linearized constraint $E_w\delta w+E_s\delta s+b=0$, an SVD gives

$$
\delta w=-E_w^\dagger(b+E_s\delta s)+N u,\quad
U_0^\top(b+E_s\delta s)=0 ,
$$

where $N$ and $U_0$ span the right and left null spaces. The second equality is propagated to the previous stage. A Cholesky solve on the reduced quadratic gives a feedforward increment and a state feedback gain. The forward recursion recovers primal and dual increments. The nonlinear graph is re-evaluated during a fraction-to-boundary line search. Curvature regularization applies only to the direction. Very narrow two-sided bounds use separate fraction steps and a primal-based barrier schedule. The search may pass through infeasible iterates. Only the final validated solution can be issued.

This recursion is also a structured solution of a primal-dual Newton system. [Regression tests](../tests/test_implicit_ddp.py) compare both primal and dual increments against a monolithic KKT solve, exercise a dual-arm CITO while blocking the ordinary NLP entry point, reject nonlocal structure, and verify that a measurement changes future controls while preserving past controls. The approach assumes stage-local structure. A coupling across non-adjacent knots requires state augmentation.

### Validation and execution

Both paths target $10^{-6}$ optimality. The experimental solver also permits eight consecutive acceptable iterations under the scenario profile, with primal/slack residuals at most $10^{-6}$, dual and complementarity at most $10^{-4}$ and objective change at most $10^{-6}$. IPOPT uses its own scaling and acceptable-termination logic. Native independent residual and endpoint checks are common. Solver budgets use 1,000 iterations and 180 CPU seconds per solve. Solver-specific startup and stopping rules differ.

For feedback, the servo keeps its existing desired position and velocity at the splice to avoid a reference jump. Subsequent desired nodes and future reaction impulses come from the new solve. The measured initial state is used for checking the predicted horizon. The spliced tracking target is separately projected and checked for geometry. Native control computes torques from motion and reaction references. Planned torque is a dynamics decision, not a direct motor command. The existing passive-body checks, tracking, maintained contact, sampled force capability, unintended contact, placement and release checks remain active. No object weld, object actuator, prescribed object path, or external disturbance is enabled. Collision checks are sampled.

The feedback log's composite objective uses each executed block's planned variables and the measured boundary at each replan. It is a diagnostic across multiple initial conditions. The first full-horizon objective is the like-for-like comparison. A missed update or a failed new horizon fails the MPC trial. There is no silent replay of the previous solution.

The initial feedback implementation resets the barrier to $10^{-5}$. This can make dual residuals large on a step duration that has just been frozen close to its lower bound. The follow-up filter keeps the previous barrier scale. When primal infeasibility exceeds $10^{-6}$ it also accepts a step of length $\alpha$ if the new maximum violation falls below $(1-0.1\alpha)$ times its current value. All final acceptance gates remain in force. Report the two policies separately.

## Reproduction

Install the full extras and the same URDF assets as for the recorded plans. Use the project root and fresh output paths. The following commands execute one case of each method.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
for method in ipopt ci-ddp ci-mpc
do
  python tools/replay_reoptimized_interval.py \
    --task panel --index 1 --seed smooth --method "$method" \
    --output "outputs/direct/panel-$method"
done
```

Repeat with box/index 4 and assembly/index 5, changing the directory prefix too. For timing, use a fresh process per method and case. Alternate order across repetitions. The two initial optimizers have independent timing rows. Replanning cost is in the separate MPC log. For the additional MPC policy, repeat the following panel command with the other two task/index pairs as well.

```bash
python tools/replay_reoptimized_interval.py --task panel --index 1 --seed smooth \
  --method ci-mpc --feedback-filter --batch-readout --output outputs/direct/panel-ci-mpc-filtered
python tools/time_direct_interval.py --task panel --index 1 --method ci-ddp \
  --output outputs/timing-1/panel-ci-ddp
# Repeat for ipopt, the other cases and timing-2 and timing-3.
python tools/time_direct_interval.py --task panel --index 1 --method ci-ddp \
  --batch-readout --output outputs/batch-1/panel-ci-ddp
# Repeat batched DDP for the other cases and batch-2 and batch-3.
python tools/report_direct_intervals.py --root outputs/direct \
  --timing outputs/timing-1 --timing outputs/timing-2 --timing outputs/timing-3 \
  --filtered --batch outputs/batch-1 --batch outputs/batch-2 --batch outputs/batch-3 \
  --output outputs/report
```
