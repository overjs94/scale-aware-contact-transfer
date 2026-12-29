# Technical reports

[Coauthor guide](../README.md) · [Validation records](../validation/README.md) · [Solver and controller replays](https://overjs94.github.io/Contact_contraction/evaluation/sequences/)

The six PDFs below are study snapshots. Open a PDF for the meeting summary or follow its method and data links to audit a claim. GitHub’s **Download raw file** button saves the PDF for offline reading.

| Report | Language · pages | Method and scope | Evidence |
|---|---|---|---|
| [Generalized-coordinate PMI and three-arm torque control](../validation/pmi-native/report.pdf) | English · 2 | [Mass-root transformation, hybrid control and native timing](../validation/pmi-native/protocol.md) | [Matched replays and solver checks](../validation/pmi-native/README.md) |
| [Full-sequence IPOPT and CI-DDP comparison](contact-transfer-sequence-cito.pdf) | 한국어 · 3 | [All inter-keyframe transitions, measured loads and limits](../sequence-cito.md) | [Sequence results](../validation/sequence-cito/summary.json) |
| [Four-stage optimization and the equal-depth box](contact-transfer-four-stages.pdf) | 한국어 · 3 | [Refinement, scale transfer, tool assignment and trajectories](../four-stage-evaluation.md) | [Search and ablations](../validation/four-stages/) |
| [Direct contact-implicit interval optimization](contact-transfer-direct-cito.pdf) | 한국어 · 3 | [Solver formulation, interval timing and MPC scope](../direct-cito.md) | [Single-interval results](../validation/direct-cito/summary.json) |
| [Gripper contact physics and solver review](contact-transfer-review.pdf) | 한국어 · 2 | [Pad friction, grasp assumptions and solver initialization](../solver-review.md) | [Grasp checks](../validation/solver-review/grasp.json) |
| [Panel, box and assembly evaluation](contact-transfer-evaluation.pdf) | English · 5 | [Measured frames and validation protocol](../evaluation-suite.md) | [Interactive figures](https://overjs94.github.io/Contact_contraction/evaluation/) |

For the more recent profile tests, see the [open-source solver study](../open-solver-plan.md). Its RBY1 and RB5-850E experiment used admittance control and matched friction. Keep those results separate from the nominal trials in the full-sequence report.
