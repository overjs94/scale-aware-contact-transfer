# Transfer and execution checks with a 65 mm spherical tool

[Follow-up experiments with maintained contact reserves and QDLDL recovery](../realization/README.md)

[Reproduction commands and equations](protocol.md) · [Three complete Panda tasks](../short-tip/README.md) · [Coauthor guide](../../README.md)

The study starts from supplied contracted contacts. It measures four distinct outcomes. A planner can find an admissible motion with a lower objective and still lose support in MuJoCo. The RB5 handover below is one such case. The records cover simulated execution with synthetic contact inputs. Learned contraction, hardware transfer and continuous collision certification remain open.

## 1. Restricted contact-implicit trajectory optimization

We kept the selected contacts and keyframes from the [65 mm archive](../short-tip/README.md). Each comparison fixes the endpoints, objective, smooth seed, contact candidates, 16-cell grid and independent acceptance criteria. Only unresolved cells require complementarity. The box task had prescribed modes throughout, so its [separate fixed-mode benchmark](../short-tip/comparison/box-dwells.json) remains the relevant result.

The tables report CPU seconds on one logical core with single-threaded BLAS. **Total** includes problem construction and validation inside the timed interval. Each row is one solve. See [panel inputs and residuals](panel/comparison.json) and [assembly inputs and residuals](assembly/comparison.json) for the exact inputs, independent checks and wall times. CPU time on this shared host should not be interpreted as controller latency.

| Panel, interval 4 | Solver CPU s | Total CPU s | Motion cost | Primal residual |
|---|---:|---:|---:|---:|
| IPOPT | 51.400 | 56.756 | 0.383985012 | 4.40e−15 |
| CI-DDP | 15.815 | 20.701 | 0.383990375 | 8.63e−7 |
| CI-DDP with Aligator Riccati | 15.878 | 20.511 | 0.383990374 | 5.90e−12 |
| SuperLU sparse KKT | 16.517 | 21.358 | 0.383990374 | 5.90e−12 |
| QDLDL with inertia correction | 17.224 | 22.899 | 0.383990374 | 2.58e−8 |
| FATROP OCP | 185.177 | 189.736 | 0.383990355 | 6.51e−9 |

CI-DDP used 36.5% of the IPOPT total CPU time (2.74× speedup) in the first panel pair. Its objective was higher by 0.00000536. A second pair in reverse order took 24.734 s for SuperLU and 24.044 s for CI-DDP. The variation exceeds the gap between the two fastest rows. We retain the current default. The Aligator experiment uses its ProxDDP Riccati kernel inside our solver. The QDLDL variant uses a CALIPSO-style inertia check. The experiment does not establish performance of the standalone nonlinear ProxDDP or Julia CALIPSO packages.

**Panel execution.** We substituted interval 4 in the archived eight-interval motion and ran the full 30.581 s in MuJoCo. The [physics audit](panel/physics.json) checks identical scene, controller, initial pose and time step. For CI-DDP and SuperLU the replayed solves and both timing repeats have exactly equal stored state, velocity, effort, duration and impulse arrays within each backend. All three runs placed the panel, unloaded all tools and left 19.62 N on the jig.

| Measured plan | Final position error | Result |
|---|---:|---|
| [IPOPT](panel/p1-ipopt/replay/result.json) | 0.410 mm | Pass |
| [CI-DDP](panel/ci-ddp/replay/result.json) | 0.407 mm | Pass |
| [SuperLU](panel/sparse-kkt/replay/result.json) | 0.407 mm | Pass |

| Assembly, interval 5 | Solver CPU s | Total CPU s | Motion cost | Primal residual |
|---|---:|---:|---:|---:|
| IPOPT | 136.116 | 142.953 | 0.485994955 | 4.23e−8 |
| CI-DDP | 59.894 | 67.540 | 0.486040180 | 1.06e−10 |
| QDLDL with inertia correction | 51.638 | 60.113 | 0.486039973 | 3.98e−13 |

QDLDL took 42.1% of the IPOPT CPU time for this interval and increased the objective by about 0.0093%. Only QDLDL received a fresh assembly replay in this comparison.

**Assembly execution.** The [30.381 s replay](assembly/a1-pdip-qdldl/replay/result.json) with one substituted transition passed. The two independent free bodies reached 25.001 mm insertion depth and 0.320 mm lateral error. The leg was released and the tabletop carried 3.924 N of its weight. Both finger drivers of arm 2 again reached their 2.5 N·m limits for 12 ms at 27.501–27.512 s. This repeats the [previous release limitation](../short-tip/plans/assembly/effort.json).

[Exploratory panel](panel/exploratory.json) and [assembly](assembly/exploratory.json) runs used heterogeneous CPU resources and include early linear solver revisions. An exploratory SuperLU assembly solve exhausted the solver CPU budget. These records are excluded from the timing tables. None of the single-interval substitutions measures whole-sequence planning speed or a statistical success rate.

## 2. Numerical rejection during contact type selection

The earlier panel search retained P/P/P after G/P/P failed at keyframe 2. On the [exact previous posture](targets/GPP_012/), baseline IPOPT, expansion alone and SPRAL alone returned `Error_In_Step_Computation`. Expansion with SPRAL, both simple-bound variants and both monotone variants passed. The earlier simple-bound failure came from a separate sequential optimization with a different predecessor. [Six profiles](targets/targets.json) · [Monotone profiles](targets/monotone.json)

The opt-in [retry](targets/retry.json) preserves the first failure, restarts the coupled target NLP once from the original seed and uses the remaining CPU budget with monotone barrier updates. It returned $\rho=8.081943$ against a frozen-posture Clarabel maximum of 8.081945. Independent equilibrium and capability residuals were $3.73\times10^{-9}$ and $2.95\times10^{-7}$. The [continuation](targets/chain.json) passed all seven keys from 2 through 8, including the fixed-geometry stages. G/P/P therefore remains a viable keyframe candidate. Its transitions, execution and final ranking against P/P/P are still untested.

## 3. Source robustness and applied loads

The [ON](loads/on.json) and [OFF](loads/off.json) plans differ in the source refinement disturbance vertices and margin term. Both retain nominal refinement, target optimization and the same control law. The outer anchors moved from $y=-35.0$ to $-62.15$ mm after transfer. The central anchor moved from $35.0$ to $43.43$ mm. The certified vertical bound at the reference pose increased from **3.014 to 4.783 N**. These are direction-specific force bounds with the moment arm included.

Each entry below is one 16 s trial. The force acts 180 mm off center. The error column gives the largest position error in the final second after unloading. [Protocol](loads/protocol.json) · [Six audited runs](holds.json)

| Upward force | Fraction of OFF / ON bounds | OFF / ON error | Outcome |
|---|---:|---:|---|
| 0 N | 0 / 0% | 0.027 / 0.030 mm | Both retained support |
| 1 N | 33.2 / 20.9% | 0.137 / 0.030 mm | Both retained support |
| 4 N | 132.7 / 83.6% | 506.271 / 0.775 mm | OFF lost support, ON recovered |

![External force, angle error, height and load-bearing contacts for the 4 N comparison](response.png)

The 4 N test is **inside ON only**. The independent nominal object equilibrium test also found the OFF direction infeasible. During the final second ON retained all three supports throughout, while OFF had no three-support samples. At 1 N, inside both bounds, the peak translation errors were 0.824 mm OFF and 0.467 mm ON. This is a finite-duration, stationary ablation. The static certificate alone does not guarantee recovery during motion.

## 4. RBY1 with an external RB5-850E or Panda

The optional `--shared-tool` adapter places the same 40 mm stem and 25 mm radius sphere on the RBY1 left flange and the external support. The RBY1 right gripper stays in place. This replaces the stock left hand and its extension. Earlier mobile models remain available for reproducibility.

All three intervals of each 8 s lift were optimized afresh, including two prescribed-mode intervals and one release with unresolved contact. All four plans passed the independent dynamics checks. Both point tools used measured-force admittance and the matched friction profile. The RB5 received position commands. The simulation integrated a free chassis and a passive panel at 1 ms.

| External arm and solver | Total CPU s | Cost | Loaded external contact | Final position error | Execution |
|---|---:|---:|---:|---:|---|
| [RB5 · CI-DDP](handover/mix-ci-ddp/replay/result.json) | 44.82 | 0.916470 | 98.875% | 7.940 mm | Pass |
| [RB5 · IPOPT](handover/mix-ipopt/replay/result.json) | 40.61 | 0.916330 | 91.700% | 8.110 mm | Fail |
| [Panda · CI-DDP](handover/rby-ci-ddp/replay/result.json) | 25.35 | 0.847316 | 99.000% | 6.499 mm | Pass |
| [Panda · IPOPT](handover/rby-ipopt/replay/result.json) | 33.12 | 0.847314 | 99.025% | 6.526 mm | Pass |

The [paired audit](handover/comparison.json) checks solver inputs, controller and physics identities. Host scheduling varied in the handover runs. The timing columns are descriptive. One trial per combination cannot estimate a success probability.

**Where the RB5 run failed.** During the 4.0–4.5 s cell the IPOPT plan requested 0.817 N of normal support and the measured contact was loaded for 63.0% of samples. CI-DDP requested 1.164 N and retained contact for 99.8%. The IPOPT gripper moment exceeded the model envelope by 0.0412 N·m at 4.227 s, above the 0.01 N·m acceptance band. Loaded retention across 2–6 s also fell below the required 95%. These events occur during fixed-mode support, before contact-implicit departure at 6 s. This identifies a tracking problem to investigate without establishing a unique cause.

**Effort limits.** Both RB5 runs reached the URDF's 10 N·m elbow limit during settling, for 926 and 941 of the 8,000 samples respectively. Neither reached it from 2 s onward. Passing the simulation permits equality at the limit. The limit and servo model require manufacturer validation before hardware use. The next controlled test should measure how force tracking changes with the available preload during the 3.5–4.5 s window and retain the existing physical acceptance criteria.

![Measured 4 s mixed handover rendered with Blender Cycles](handover/mix-trace-4000.jpg)

[Frame and mesh hashes](handover/mix-trace.json) · [Original rendering run](handover/mix-ci-ddp/render-source.json). The rendering uses measured states. The external arm has a fixed mount 80 mm above the floor. The mounting bracket is omitted. A repeated execution after the case metadata update reproduced the original state, torque and contact arrays exactly. The paired audit uses that repeat.

### Controller sensitivity at fixed plans

We replayed each of the four optimized motions with the same two point controllers and varied their shared admittance time constant. Each cell shows external support retention over 2–6 s, final position error and the complete execution verdict. All trials used the same contact, effort and moment checks. [Audit of 12 runs](handover/sensitivity.json) · [Control law and commands](protocol.md#varying-point-admittance-at-fixed-plans)

| External arm and solver | 0.2 s | 0.4 s default | 0.8 s |
|---|---|---|---|
| RB5 · CI-DDP | 99.375% · 7.280 mm · Pass | 98.875% · 7.940 mm · Pass | 94.625% · 9.469 mm · Fail |
| RB5 · IPOPT | 96.700% · 7.306 mm · Fail | 91.700% · 8.110 mm · Fail | 83.500% · 10.266 mm · Fail |
| Panda · CI-DDP | 99.175% · 6.081 mm · Pass | 99.000% · 6.499 mm · Pass | 99.100% · 7.106 mm · Pass |
| Panda · IPOPT | 99.150% · 6.106 mm · Pass | 99.025% · 6.526 mm · Pass | 99.125% · 7.133 mm · Pass |

With the CI-DDP RB5 plan, 0.2 s reduced final error from 7.940 to 7.280 mm and increased support retention from 98.875% to 99.375%. With the IPOPT RB5 plan it raised retention to 96.7% and passed the tracking check, but gripper moment excess rose to 0.0687 N·m. That trial still failed. The longer 0.8 s setting also caused the CI-DDP RB5 plan to fall below 95% retention. A shorter time constant changes both compliance and transient behavior. These exploratory replays provide no basis for changing the default across robots.

### Mobile carry beyond the fixed workspace

After a separate handover the RBY1 carried the panel beyond the reach of the stationary arms, seated it on the jig and released both tools. The [36 s, nine-keyframe trial](mobile/report.json) recorded **1.3992 m** of base travel, **4.630 mm** final error and **19.62 N** on the jig. Both wheels stayed in contact throughout the carrying window. At the same fixed torso posture the targets were 1.804 and 1.766 m from the arm bases, beyond the respective URDF chain bounds of 0.810 and 0.755 m.

This trial uses a supplied straight path, IK and optimized nominal reaction forces. MuJoCo determines the actual wheel motion and object trajectory without pose constraints or welds. Whole-body trajectory optimization of the drive segment remains open. The [model settings](mobile/case.json) and [plan](mobile/planning.json) document the assumptions. Wheel torque, simplified caster behavior, mounting and the grasp model have no hardware validation.
