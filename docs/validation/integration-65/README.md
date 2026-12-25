# How the integration rule affects a three-arm panel placement

[Equations and reproduction](protocol.md) · [Native work and execution audit](audit.json) · [Input keyframes](../realization/rerank/panel/full/result.json) · [Code](https://github.com/overjs94/scale-aware-contact-transfer/commit/401200713d28f58d3fb3c3885953149f762fe9ee)

**Engineering choice.** Keep the current contact-coordinate midpoint as the panel default. The passive variant substantially reduces the discrete mechanical work mismatch at additional cost. This study gives no evidence of a placement or speed advantage from switching the default. Use PMI explicitly when the work accounting is the question of interest.

The same three Panda arms grasp the edge with one parallel gripper and support the panel with two 65 mm spherical tips. Every trial starts from the same nine optimized keyframes and synthetic contracted sites. Each of eight intervals has 16 cells. Seven intervals use fixed-mode trajectory optimization. Interval 4 leaves jig contacts unresolved and uses restricted CITO. The optimizer solves them all, including the arm retreat. No accepted sequence contains a substituted interval.

## Planning

The links give every interval, including failed attempts. CPU and wall time sum the interval calls, including transcription, derivatives, solve and independent checks. They exclude input archive loading, replay and report generation. Each solver has a 180 s internal CPU setting per interval. Derivative construction and setup can put the total above this value. Trials used single-threaded numerical libraries on a shared four-CPU allocation. One observation per combination and concurrent jobs limit timing comparisons.

| Solver | Integration | Accepted | CPU s | Wall s | Total cost | MuJoCo |
|---|---|---:|---:|---:|---:|---|
| CI-DDP | [Independent post-step](ci-ddp/independent_se3/planning.json) | 4/8 | 69.41 | 87.46 | — | No run |
| CI-DDP | [Independent kinematic midpoint](ci-ddp/independent_midpoint/planning.json) | 4/8 | 100.10 | 118.89 | — | No run |
| CI-DDP | [Independent full midpoint](ci-ddp/implicit_midpoint/planning.json) | 4/8 | 273.67 | 594.68 | — | No run |
| CI-DDP | [Chart post-step](ci-ddp/contact_coordinate_post_step/planning.json) | 7/8 | 435.50 | 982.55 | — | No run |
| CI-DDP | [Chart kinematic midpoint](ci-ddp/contact_coordinate_midpoint/planning.json) | 8/8 | 265.86 | 555.46 | 2.9224517 | Pass |
| CI-DDP | [Chart full midpoint](ci-ddp/contact_implicit_midpoint/planning.json) | 8/8 | 560.02 | 909.37 | 2.9223251 | Pass |
| CI-DDP | [Chart PMI](ci-ddp/contact_pmi/planning.json) | 8/8 | 628.45 | 883.99 | 2.9223236 | Pass |
| IPOPT | [Chart PMI](ipopt/contact_pmi/planning.json) | 8/8 | 674.50 | 866.49 | 2.9222918 | Pass |
| IPOPT | [Chart post-step](ipopt/contact_coordinate_post_step/planning.json) | 7/8 | 383.90 | 570.38 | — | No run |

A dash in the cost column indicates an incomplete sequence. Its time includes the failed attempts. Only complete plans enter simulation.

* **Independent coordinates.** All three variants failed on moving intervals 1–4 with an inconsistent linearized endpoint in the repository's CI-DDP solver. A separate [IPOPT check of interval 1](diagnostics/ipopt-independent-1/planning.json) returned `Infeasible_Problem_Detected`. [Changing only to a chart](diagnostics/ipopt-chart-1/planning.json) passed. At that interval both formulations have 1,784 decision variables. The chart formulation has 2,834 constraint rows versus 3,090 with independent updates. Independent finite-step integration plus exact site and velocity closure can overconstrain the discretization. These failures do not prove physical infeasibility.
* **Chart with post-step velocity.** Both solvers reached the internal time limit on interval 4. CI-DDP's last primal residual was $2.55\times10^{-4}$. A change of solver alone did not recover a full sequence at this budget.
* **PMI retreat.** The [initial CI-DDP run](diagnostics/pmi-first-attempt/planning.json) failed only on interval 7. Rewriting the off-constraint energy evaluation on the released-arm midpoint manifold preserved the equalities and tolerances. The [isolated retry](diagnostics/ci-ddp-revised-retreat/planning.json) and a fresh eight-interval run passed. IPOPT's full trial began before this change. Its [repeated retreat](diagnostics/ipopt-revised-retreat/planning.json) changed cost by $3.1\times10^{-10}$ and passed. The original IPOPT plan was executed unchanged. The early non-PMI centered runs used inline CasADi expressions. The final code shares an equivalent stage function. Small floating-point differences can change nonlinear solver iteration counts.
* **Same PMI problem.** CI-DDP used 6.8% less process CPU than IPOPT in these runs and took longer in wall time. Its objective was 0.0011% higher. Both methods returned feasible local solutions. A repeated, isolated timing experiment would be needed for a speed claim.

## Mechanical work and physical execution

The work columns use the same mean-velocity diagnostic for each completed method. The correction enforces per-tree work balance within solver error. The positive contact work column sums positive parts of net contact work over cells. See the [derivation and limitations](protocol.md).

| Method | Max body defect, J | Sum of absolute defects, J | Positive contact work, J | Peak tracking error, mm | Final error, mm | Final angle error, ° |
|---|---:|---:|---:|---:|---:|---:|
| [CI-DDP · Chart kinematic midpoint](ci-ddp/contact_coordinate_midpoint/replay/result.json) | 8.857e-3 | 2.667e-1 | 4.606e-5 | 3.300 | 0.668 | 0.0450 |
| [CI-DDP · Chart full midpoint](ci-ddp/contact_implicit_midpoint/replay/result.json) | 9.667e-4 | 2.140e-2 | 1.050e-3 | 3.295 | 0.661 | 0.0433 |
| [CI-DDP · Chart PMI](ci-ddp/contact_pmi/replay/result.json) | 2.836e-8 | 4.468e-7 | 1.049e-3 | 3.296 | 0.662 | 0.0433 |
| [IPOPT · Chart PMI](ipopt/contact_pmi/replay/result.json) | 4.464e-11 | 1.252e-10 | 1.040e-3 | 3.469 | 0.696 | 0.0341 |

All four complete plans passed one nominal MuJoCo trial each. Each supported the panel on the jig at 19.62 N and released all tools. In both PMI trials the measured contact fractions for all three arms were 100% during the required loaded windows. The two gripper drivers each reached the 2.5 N·m actuator limit for 12 ms during release in all four runs. The 18 N jaw preload and the measured jaw force peaks are distinct from this drive torque limit. None of these trials establishes a nonzero hardware torque reserve or a statistical success rate.

## Post-step Eq. (17) cross-check

These maxima cover accepted intervals only, including accepted parts of incomplete runs. The first three errors independently re-integrate the stored states with post-step velocity. They use milliradians and millimeters. The last column checks each method's own impulse balance with native mechanics, reporting the largest absolute generalized component in N·s or N·m·s.

| Method | Checked intervals | Joint, mrad | Root position, mm | Root rotation, mrad | Momentum |
|---|---:|---:|---:|---:|---:|
| CI-DDP · Independent post-step | 4 | 0.0000 | 0.0000 | 0.0000 | 5.64e-7 |
| CI-DDP · Independent kinematic midpoint | 4 | 10.6165 | 0.0000 | 0.0000 | 7.04e-7 |
| CI-DDP · Independent full midpoint | 4 | 10.6164 | 0.0000 | 0.0000 | 6.85e-7 |
| CI-DDP · Chart post-step | 7 | 0.8679 | 0.0000 | 0.0000 | 5.64e-7 |
| CI-DDP · Chart kinematic midpoint | 8 | 12.3714 | 1.3912 | 2.7156 | 7.04e-7 |
| CI-DDP · Chart full midpoint | 8 | 12.3666 | 1.3912 | 2.7156 | 6.85e-7 |
| CI-DDP · Chart PMI | 8 | 12.4695 | 1.3927 | 2.7125 | 6.87e-7 |
| IPOPT · Chart PMI | 8 | 12.4693 | 1.3936 | 2.7126 | 9.95e-7 |
| IPOPT · Chart post-step | 7 | 0.8679 | 0.0000 | 0.0000 | 9.95e-7 |

The three dwells are the only intervals in each completed plan that pass the independent post-step integration check at the $2\times10^{-5}$ tolerance. Intervals 1–4 and 7 use a different update. The manuscript needs to specify the integrated coordinates, the force evaluation point and the optional discrete work correction before the new plans can support an equation-level implementation claim.

## What to test next

1. Repeat the same endpoint and tool comparison over finer planning grids. Track work error, contact work, release saturation, controller tracking and solve time separately.
2. Compare schemes across held-out initial poses and friction parameters. Run multiple isolated repeats and report distributions before changing the default.
3. The per-tree mechanics tests include an articulated box and multiple free bodies. The matched execution data on this page cover only the G/P/P panel. A separate study is required for those other objects and for mobile embodiments.
