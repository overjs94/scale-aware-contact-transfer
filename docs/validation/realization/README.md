# Contact realization and execution with 65 mm tools

[Protocol and equations](protocol.md) · [Original transition and handover trials](../transition-65/README.md) · [Three-Panda baselines](../short-tip/README.md)

The inputs are synthetic contracted contact groups. The experiments separate target and tool selection, motion planning, and passive execution in MuJoCo. They provide evidence for the tested tools, workspaces, contact schedules and simulation parameters. No hardware or learned contact inference was used.

## 1. Handover with tracking reserves

A previous IPOPT plan for RBY1 with a fixed RB5-850E met the planning constraints and failed physical execution. For the new trials the optimizer keeps a 2 N normal force floor during maintained support and a 0.1 N·m gripper moment reserve. Both quantities are configurable. The departing point is free to unload. The physical thresholds, contact materials and controller time constant stay unchanged.

| External support | Interval solver | Objective | Loaded support, 2–6 s | Final error | Execution |
|---|---|---:|---:|---:|---|
| RB5-850E | [IPOPT](lift/mix-ipopt/replay/result.json) | 0.916538 | 97.800% | 7.889 mm | Pass |
| RB5-850E | [CI-DDP](lift/mix-ci-ddp/replay/result.json) | 0.916570 | 99.225% | 7.913 mm | Pass |
| RB5-850E | [PDIP-QDLDL](lift/mix-pdip-qdldl/replay/result.json) | 0.916570 | 99.250% | 7.898 mm | Pass |
| Panda | [IPOPT](lift/rby-ipopt/replay/result.json) | 0.847439 | 98.925% | 6.568 mm | Pass |
| Panda | [CI-DDP](lift/rby-ci-ddp/replay/result.json) | 0.847442 | 98.925% | 6.563 mm | Pass |
| Panda | [PDIP-QDLDL](lift/rby-pdip-qdldl/replay/result.json) | 0.847442 | 98.925% | 6.559 mm | Pass |

Each row is one 8 s deterministic execution of three freshly solved intervals. The [trace audit](handovers.json) verifies the compiled scene, starting state, commanded trajectory, controller, effort samples and contact envelopes. The listed percentages measure time in loaded contact. No statistical success probability is inferred.

In the critical 4.0–4.5 s cell, the RB5 IPOPT normal reference increased from 0.817 to 2.000 N. Measured retention rose from 63.0% to 92.2% within that cell and from 91.7% to 97.8% over the complete scoring window. Peak gripper moment excess fell from 0.0412 N·m to zero. The higher reserve costs about 0.023% in total objective. The same task motivated the settings and was used to evaluate them. Independent loads, materials and a factorial ablation would be needed to separate the two effects.

The RB5 elbow still saturated at the simulated 10 N·m bound during initial settling for 1,000–1,010 of 8,000 samples. None of the three runs saturated from 2 s onward. The URDF effort limit is unconfirmed for hardware. The external RB5 receives position commands.

### Solver recovery and timing

The [original QDLDL trial](lift/original-mix-pdip-qdldl/planning.json) rejected the third RB5 interval during line search. There is no execution for that failed trial. The [original Panda trial](lift/original-rby-pdip-qdldl/result.json) passed. The updated QDLDL solver can take a joint primal and dual step after a rejected merit search while preserving feasibility and checking stationarity and complementarity. All three intervals were recomputed for each arm. The table reports these updated executions. The backend uses QDLDL for factorization within the project's own nonlinear solver.

[Two-method serial repeats](two-method-repeats.json) used one pinned core and reversed order. Across two rounds the median total CPU seconds for IPOPT and CI-DDP were 52.45 and 51.95 with RB5, and 45.29 and 67.45 with Panda. The objectives differed by less than 0.004% within each pair. These timings exclude simulator execution. The shared host limits precision, particularly for small differences.

[Three-method serial repeats](three-method-repeats.json) include QDLDL. All 12 repeat optimizations reproduced the recorded decision arrays with zero maximum absolute difference. The entries give median solver CPU / total interval CPU in seconds over two trials on the same logical core, reversing order in round two.

| External support | IPOPT | CI-DDP | PDIP-QDLDL |
|---|---:|---:|---:|
| RB5-850E | 41.25 / 50.46 | 38.10 / 48.34 | 41.51 / 52.25 |
| Panda | 36.45 / 47.96 | 53.23 / 64.33 | 51.96 / 63.42 |

The fastest measured method depends on the embodiment. CPU variation is comparable to the observed advantage on the RB5. The project keeps solver choice explicit.

## 2. Re-evaluating panel tool selection

The [exhaustive search](rerank/panel/full/planning/selection.json) covered two tool combinations and six fixed arm permutations per combination. Two candidates passed the keyframe and transition gates. The [other ten](rerank/panel/full/planning/candidate-ledger.json) were rejected at keyframe evaluation. Local rejection does not establish global infeasibility. A previous run interrupted by a source change was discarded. A change in live planner inputs now stops the search instead of counting as a physical rejection.

| Tools and assignment | Keyframe cost | Motion cost | Total, minimized | Minimum keyframe margin |
|---|---:|---:|---:|---:|
| [G/P/P, 012](rerank/panel/full/planning/GPP_012) | −67.03566 | 2.92245 | **−64.11321** | 5.444 |
| [P/P/P, 012](rerank/panel/full/planning/PPP_012) | −33.51031 | 2.91926 | −30.59106 | 1.798 |

The target retry recovered the G/P/P branch previously lost to a numerical failure at key 2. Its transition cost was about 0.11% higher. The keyframe objective rewards feasible wrench margin and outweighed that difference. The reported margin scales the specified disturbance set. The scale is dimensionless. Dynamic disturbance tests require separate executions.

The [winning G/P/P execution](rerank/panel/full/result.json) placed the panel within 0.668 mm of the target. The jig took 19.62 N and all tools released. Both gripper drivers reached the 2.5 N·m bound for 12 ms at 25.001–25.012 s. The acceptance gate allows equality at the limit.

The [other accepted P/P/P plan](rerank/panel/PPP_012-execution.json) also passed and finished 0.407 mm from the target. This replay used the exact forces ranked in the search. The compact study below has different stationary forces. Both nominal executions succeeded. A larger [keyframe margin](rerank/trajectories.json) did not imply a smaller placement error.

**Paper scope.** The implemented restricted formulation executed all framework stages after supplied contraction. The separate manuscript check for post-step Eq. (17) failed on intervals 1, 2, 3, 4 and 7, indexed from zero. The optimized trajectories use midpoint integration, with contact coordinates on the loaded motion. The [equation audit](rerank/panel/full/planning/selection.json) retains the individual residuals and the negative literal-equivalence verdict. The experiments support the implemented discretization only.

## 3. Matched full sequences

The [original 65 mm endpoints](../short-tip/README.md) keep the tool combination fixed when comparing solvers. The panel therefore uses P/P/P here. The separate G/P/P search above answers the discrete selection question. All 24 intervals per method were solved afresh. Panel interval 4 and assembly interval 5 use restricted CITO. The remaining 22 intervals have resolved modes. The free box has a passive hinge and seven prescribed-mode transitions.

| Task | Solver | Solver CPU s | Total interval CPU s | Motion objective |
|---|---|---:|---:|---:|
| Panel | [IPOPT](matched/panel/ipopt/planning.json) | 460.09 | 541.21 | 2.919226 |
| Panel | [CI-DDP](matched/panel/ci-ddp/planning.json) | 233.33 | 295.14 | 2.919251 |
| Box | [IPOPT](matched/box/ipopt/planning.json) | 740.04 | 900.50 | 1.910921 |
| Box | [CI-DDP](matched/box/ci-ddp/planning.json) | 285.13 | 394.33 | 1.911027 |
| Assembly | [IPOPT](matched/assembly/ipopt/planning.json) | 287.47 | 327.80 | 2.966934 |
| Assembly | [CI-DDP](matched/assembly/ci-ddp/planning.json) | 236.54 | 281.72 | 2.967084 |

CI-DDP reduced the measured total interval CPU time by 45.5%, 56.2% and 14.1%, respectively. Its objective increased by less than 0.006% on each task. Each timing is one paired run, alternating order by interval. The benchmark compares a project-specific implicit DDP solver with IPOPT. The CI-DDP result applies specifically to this repository’s implementation. The box measures fixed-mode optimization exclusively.

### End-to-end physics

The [paired trace audit](matched/summary.json) passed for all three tasks. It reconstructs each plan identifier, checks the passive object flags, compares simulator and controller inputs, and requires all interval indices to be fresh. Each cell below represents one successful full execution.

| Measured quantity | IPOPT | CI-DDP |
|---|---:|---:|
| Panel placement error | [0.529 mm](matched/panel/ipopt/replay/result.json) | [0.421 mm](matched/panel/ci-ddp/replay/result.json) |
| Box opening angle error | [0.0431°](matched/box/ipopt/replay/result.json) | [0.0455°](matched/box/ci-ddp/replay/result.json) |
| Table leg depth and lateral error | [25.001 / 0.334 mm](matched/assembly/ipopt/replay/result.json) | [25.001 / 0.321 mm](matched/assembly/ci-ddp/replay/result.json) |

The two assembly runs each saturated both leg gripper drivers at 2.5 N·m for 12 ms during release. The compact panel and box runs had no actuator limit hits. These nominal checks support a timing comparison. Each method has only one execution per condition, so the trials do not establish a success rate under uncertainty.

## 4. Mobile carry beyond the fixed workspace

The [drive NLP](mobile/drive.json) couples longitudinal displacement, wheel rotation, torso and arm joints, panel reactions and ground loads across the 8–24 s carry. The panel path is fixed in planning. In physics the chassis and panel are free bodies. Initial support transfer and placement use the original planner.

IPOPT solved 5,200 variables with 15,096 constraint rows at 65 knots. The primal residual was 4.63 × 10⁻¹³. The Pinocchio reconstruction passed. The smallest planned ground normal was 250.94 N and the minimum planned actuator margin was 7.45 N·m. Relative to the original reference, the base moved by up to 24.2 mm, the torso by 0.077 rad and the arms by 0.111 rad. The [saved command](mobile/plan.npz) and [base and ground arrays](mobile/drive.npz) can be checked without rerunning the optimizer.

| 36 s execution | Peak gripper moment excess | Final panel error | Result |
|---|---:|---:|---|
| [Original drive and feedforward](mobile/seed.json) | 0.00454 N·m | 4.626 mm | Pass |
| [Coupled drive and feedforward](mobile/execution.json) | 0.02100 N·m | 5.815 mm | Fail |
| [Coupled drive and point admittance](mobile/feedback.json) | 0 N·m | 5.464 mm | Pass |

Before the matched runs an [exploratory execution](mobile/initial-mismatch.json) used the older scene's point friction coefficient of 0.9 against a planning limit of 0.8. After arrival, during lowering, it exceeded the planned friction limit by 0.470 N and gripper moment by 0.0211 N·m. Matching both coefficients at 0.8 removed the force exceedance. The moment still exceeded the 0.01 N·m acceptance band. We kept the failed execution in the table.

The [matched audit](mobile/summary.json) binds all three runs to the same initial state and compiled model. The last two use the same trajectory. Nodal reaction interpolation and measured point admittance together removed the moment exceedance. Over 1.4 m of travel the optimized feedback run tracked the longitudinal drive to 0.222 mm, kept both mobile tools in contact during carry, transferred 19.62 N to the jig and released all tools. The original drive achieved the smallest final position error. This comparison establishes feasibility for a straight, fixed-panel-path drive. It leaves route choice, steering, obstacle avoidance and hardware validation open.

The default command below enables feedback for this demonstration. A [fresh solve and replay](mobile/repeat.json) reproduced all saved numeric arrays and contact pairs exactly on the same host. Replay reports, plan arrays and trace fingerprints are archived here. The [protocol](protocol.md) regenerates the larger raw MuJoCo traces.

~~~bash
python tools/run_mobile_carry.py --output outputs/new-carry
~~~

## Follow-up checks

1. The [matched integration comparison](../integration-65/README.md) now reports post-step, midpoint and passive midpoint defects. The complete plans use a declared extension to Eq. (17).
2. Test release profiles that preserve the physical effort limits and remove the 12 ms driver saturation. Obtain actual RB5 joint effort limits before hardware tests.
3. Separate nodal interpolation from feedback, and normal preload from moment reserve. Repeat across held-out initial poses, material parameters and disturbances inside each certified set.
4. Benchmark additional embodiments and alternate drive paths with fixed compute budgets before choosing a default solver across tasks.
