# Validation records

[Configuration-driven workcell transfer](workcells/README.md) · [Station, tool and controller settings](../../configs/workcells/README.md) · [Checked replay](../../tools/replay_workcell.py)

[Point control timing, load transfer and rolling disturbances](pmi-cycle/README.md) · [Equations and reproduction](pmi-cycle/method.md) · [Timing records](pmi-cycle/paired.json)

[Matched robustness challenges and control timing](pmi-envelope/README.md) · [Protocol and equations](pmi-envelope/method.md) · [All 34 pairs](pmi-envelope/screen.json)

[Measured support and transfer across embodiments](pmi-handoff/README.md) · [Equations and reproduction](pmi-handoff/method.md) · [Solver timing](pmi-handoff/kernel.json) · [Serial callbacks](pmi-handoff/loop.json)

[Matched panel disturbance and load transfer](pmi-response/README.md) · [Online allocation and separation certificates](pmi-response/method.md) · [12 physical replays](pmi-response/summary.json)

[PMI insertion, contact retention and matched disturbances](pmi-continuity/README.md) · [Method and commands](pmi-continuity/method.md)

[Strict PMI transition recovery](pmi-recovery/README.md) · [Endpoint controls and reproduction](pmi-recovery/method.md)

[Joint target realization and rolling PMI](pmi-target/README.md) · [Equations and reproduction](pmi-target/method.md) · [Controller comparisons](pmi-target/summary.json)

[Frozen-controller tests and planning headroom](pmi-heldout/README.md) · [Method and commands](pmi-heldout/method.md) · [Matched lift runs](pmi-heldout/trials/outcomes.csv) · [Planning comparison](pmi-heldout/reserved/paired.json)

[Effort-aware handover and source wrench margin ablation](pmi-margin/README.md) · [Controller equations and evaluation](pmi-margin/method.md)

[Integrated PMI timing and RBY1–RB5 handover](pmi-integrated/README.md) · [Reproduction and margin equations](pmi-integrated/protocol.md)

[Independent IPOPT and CI-DDP insertion from the 65 mm archive](pmi-ipopt/README.md) · [Equations and reproduction](pmi-ipopt/method.md)

[Strict PMI convergence and dwell reduction on three tasks](pmi-strict/README.md) · [Protocol](pmi-strict/protocol.md) · [Experiment settings](pmi-strict/protocol.json)

[IJRR generalized-coordinate PMI, C++/Eigen timing and native replay](pmi-native/README.md) · [Equations](pmi-native/protocol.md)

[PMI planning and predictive torque control in MuJoCo](pmi-control/README.md) · [Equations and controlled replays](pmi-control/protocol.md)

[Panel integration and passive midpoint results](integration-65/README.md) · [Sec. IV equations and reproduction](integration-65/protocol.md) · [Independent audit](integration-65/audit.json)

[Contact realization, solver recovery and mobile execution](realization/README.md) · [Reproduction protocol and equations](realization/protocol.md)

[65 mm transition solvers, G/P/P recovery, disturbance tests and mobile handovers](transition-65/README.md) · [Reproduction protocol](transition-65/protocol.md)

[Current three-Panda runs with the 65 mm tool](short-tip/README.md) · The five-setup comparison below retains its original geometry.

[Coauthor guide](../README.md) · [PDF reports](../reports/README.md) · [Reproduction commands](../sequence-cito.md#reproduction)

## Full-sequence solver comparison

[Summary across five setups](sequence-cito/summary.json) · [Playback settings](../sequence-viewer.md) · [Measured outcomes](../sequence-cito.md#measured-outcomes)

| Task | IPOPT records | CI-DDP records | Recorded motion |
|---|---|---|---|
| Three Panda arms · panel | [panel](sequence-cito/panel/ipopt/) | [panel](sequence-cito/panel/ci-ddp/) | [Placement](https://overjs94.github.io/Contact_contraction/evaluation/sequences/?task=panel) |
| Three Panda arms · free hinged box | [box](sequence-cito/box/ipopt/) | [box](sequence-cito/box/ci-ddp/) | [Opening](https://overjs94.github.io/Contact_contraction/evaluation/sequences/?task=box) |
| Three Panda arms · table | [assembly](sequence-cito/assembly/ipopt/) | [assembly](sequence-cito/assembly/ci-ddp/) | [Insertion](https://overjs94.github.io/Contact_contraction/evaluation/sequences/?task=assembly) |
| RBY1 and RB5-850E | [mix](sequence-cito/mix/ipopt/) | [mix](sequence-cito/mix/ci-ddp/) | [Docked lift](https://overjs94.github.io/Contact_contraction/evaluation/sequences/?task=mix) |
| RBY1 and Panda | [rby](sequence-cito/rby/ipopt/) | [rby](sequence-cito/rby/ci-ddp/) | [Docked lift](https://overjs94.github.io/Contact_contraction/evaluation/sequences/?task=rby) |

In each folder, `planning.json` records the optimized intervals. The `interval*.npz` files hold numerical solutions. Use `timing.json` for the separate timing pass and `execution.json` for the nominal physics assessment. The RBY1 folders also contain `admittance.json` and `material.json` for changes to the controller and contact material. Check the execution verdict and measured limits even when the optimizer converged.

## Other studies

| Evidence | Research question |
|---|---|
| [Four-stage comparisons](four-stages/) · [method](../four-stage-evaluation.md) | How did refinement, tool choice and timing affect the solution? |
| [Source, ablation and disturbance results](research_2026-11-24/study-results.json) · [analysis](../research-study-results-2026-11-24.md) | Which trials passed or failed under external loads? |
| [Controller results](controller_2026-11-24/summary.json) · [equations](../controller-allocation-2026-11-24.md) | Did the measured contact forces stay within the planned limits? |
| [Direct intervals](direct-cito/summary.json) · [method](../direct-cito.md) | What changed when the solver optimized a single transition? |
| [Source and target profiles](solver-open/) · [mixed-arm comparison](solver-open/mix/comparison.json) · [analysis](../open-solver-plan.md) | Which numerical options improved time while preserving solution quality? |

Each study has its own initialization, geometry and acceptance checks. Compare runs within the same protocol. Keep rejected trials in the denominator when reporting execution outcomes.
