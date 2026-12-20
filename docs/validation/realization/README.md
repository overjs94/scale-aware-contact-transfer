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
