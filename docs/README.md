# Functional Contact Transfer · Coauthor guide

[Generalized-coordinate PMI and C++/Eigen timing](validation/pmi-native/README.md) · [Mass-root equations, controller and reproduction](validation/pmi-native/protocol.md).

[Panel integration study](validation/integration-65/README.md) · Seven discretizations, CI-DDP and IPOPT, [passive midpoint equations](validation/integration-65/protocol.md), work defects and native execution.

[65 mm contact realization and execution](validation/realization/README.md) · Tracking reserves, paired solvers and the [mobile carry formulation](validation/realization/protocol.md).

[Transition solvers and 65 mm mobile tools](validation/transition-65/README.md) · Matched solver inputs, target recovery, load ablation and measured handovers.

[65 mm spherical tool study](validation/short-tip/README.md) · New task plans, native physics checks and solver comparisons. Older reports and playback retain the tool used in each experiment.

[Framework](../README.md) · [PDF reports](reports/README.md) · [Validation records](validation/README.md) · [Interactive viewer](https://overjs94.github.io/Contact_contraction/)

Start with the [four optimization stages](four-stage-evaluation.md) to review the method. For the paper’s performance claims, see the [full-sequence comparison](sequence-cito.md) and its [measured replays](https://overjs94.github.io/Contact_contraction/evaluation/sequences/). The PDF reports capture individual studies. The linked Markdown files explain their scope and reproduction steps.

## What the experiments establish

The current trials take contracted contact groups as inputs. The panel is the primary single-body task. The free hinged box and tabletop assembly extend the model to articulated and multiple bodies. The evidence covers simulation. Learned contact inference and hardware transfer still require independent evaluation.

| Question for the paper | Where to check |
|---|---|
| Which variables and constraints are implemented in Sec. III-B–IV? | [Four stages](four-stage-evaluation.md#four-decisions-and-their-implementation) · [Manuscript audit](manuscript-equation-audit.md) · [Frame and wrench conventions](conventions.md) |
| How are contact points refined and transferred across scales? | [Small-scale inputs and target planning](panel-experiments-and-control.md) · [Source checks and ablations](research-validation-2026-11-24.md) |
| Is point/gripper selection optimized? | [Assignment search and counterfactuals](four-stage-evaluation.md#results-and-interpretation) · [Search ledger](validation/four-stages/discrete.json) |
| When does a transition require contact decisions? | [Fixed-mode TO and restricted CITO](sequence-cito.md#which-intervals-require-contact-decisions) · [Direct CI-DDP method and citation](direct-cito.md#ci-ddp-terminology-and-reference) |
| Which solver performed best under matched conditions? | [Whole sequences](sequence-cito.md#results) · [Single intervals](direct-cito.md) · [Recent NLP and CI-DDP comparisons](open-solver-plan.md) |
| How are planned forces applied and checked? | [Controller equations](controller-allocation-2026-11-24.md#equations-and-force-contract) · [Embodiment-specific commands](sequence-cito.md#embodiments-and-low-level-commands) · [Gripper contact physics](solver-review.md) |
| What happens under external loads? | [Disturbance study](research-study-results-2026-11-24.md) · [Synchronized ON/OFF replay](https://overjs94.github.io/Contact_contraction/robustness-comparison.html?study=current) |
| How do we reproduce the figures and videos? | [Measured frames](evaluation-suite.md) · [Blender workstation and server guide](local-cycles.md) · [Cycles gallery](https://overjs94.github.io/Contact_contraction/evaluation/gallery/) |

## Interpreting the comparison

In the [sequence study](sequence-cito.md), each solver completed 24 transitions across the three Panda tasks and passed one MuJoCo execution per task. The box used fixed-mode TO throughout. The two RBY1 setups exceeded measured load limits under nominal control. The [controller and material variants](sequence-cito.md#handover-diagnostics) are separate experiments. A passing replay is evidence for that trial. Success probabilities require repeated independent trials.

## Reproduction and collaboration

1. Start from [main](https://github.com/overjs94/scale-aware-contact-transfer/tree/main) and follow the [installation guide](framework-deployment.md#install-and-run-outside-the-repository). Record the exact commit with `git rev-parse HEAD`.
2. Use the [validation index](validation/README.md) to identify the task, solver, controller, material and evidence for a figure. Follow the [sequence reproduction commands](sequence-cito.md#reproduction) for new runs.
3. For a published replay, check the [deployment manifest](https://overjs94.github.io/Contact_contraction/recording-provenance.json) for the source commit and file hashes. Cite the frozen revision and relevant report in the manuscript.
4. Submit changes to the framework’s `main` branch. The [viewer repository](https://github.com/overjs94/Contact_contraction) contains generated static files and deployment checks.

These links identify the project. Keep the anonymous review submission separate.
