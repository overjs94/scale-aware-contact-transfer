# Recovering strict PMI transitions after target realization

[Results](README.md) · [Original 12 plans](../pmi-target/panda/summary.json) · [Source ablation](../pmi-target/method.md) · [Implementation](../../../tools/recover_source_transfer.py)

## Inputs and controls

The experimental unit is one complete plan for a task, a source refinement setting and a final solver. The tool assignment, geometry cost, material sites, target keys and terminal velocities are fixed **within** each recovery comparison. The original study supplies all 54 keyframes. The 65 mm point tool and the grasp model stay unchanged. Only III-B changes between ON and OFF. III-C still verifies each target. Contact type selection is held fixed.

Each motion starts from the same saved CI-DDP reference for that interval. The original initialization adds a smooth cubic interpolation of the two endpoint displacements to the joint positions and keeps the other fields. The hash labelled `initial_sha256` covers the resulting Opti primal vector **before** any recovery operation. It is checked against the rejected attempt. All trials use the same [grid and work formulation](../pmi-strict/protocol.json). Each attempt allows 240 iterations, with an IPOPT CPU limit of 420 s. The original attempt and every retry have separate budgets. The solver CPU limit excludes model preparation and is not a wall clock deadline.

The endpoint controls keep the old reference endpoints, contacts and seed in the same numerical profile. They are diagnostic solves only. They never supply a replacement interval. The comparison measures sensitivity to the transferred boundary data and the resulting seed. It cannot attribute failure to one particular joint or prove infeasibility. The staged profile also changes the barrier initialization and curvature model.

## Two independent recovery options

### Sparse curvature predictor

[IPOPT](../../../src/contact_transfer/pmi_ipopt.py) uses a positive diagonal approximation to objective curvature plus the Lagrangian contributions of inequality rows with at most three structural columns. The predictor is internal. The trial and corrector share the original objective, Jacobian, constraints and combined iteration budget. An iteration limit is accepted only as a predictor status. The exact-Hessian corrector must converge. For [CI-DDP merit](../../../src/contact_transfer/implicit_ddp.py), a signed Opti multiplier maps to the equality multiplier directly and to positive and negative faces for an inequality. Small positive interior pushes keep the slacks and face multipliers positive. A warm start never carries over to the next horizon.

A complete plan with an IPOPT predictor before CI-DDP is a **hybrid**. CI-DDP has to take a positive number of steps. A zero-step diagnostic is rejected even when the predictor already passed. This prevents a completed IPOPT solve from being counted as a CI-DDP result.

### Arm restoration

[Restoration](../../../src/contact_transfer/pmi_restore.py) is an optional initializer for bounded-work, fixed-base motions on a shared positive clock. A floating-base robot or a different object endpoint requires another initializer. The reference object may itself be free or articulated. With normalized cumulative time $s=t/T$, endpoint shifts $d_0,d_1$ and $b(s)=3s^2-2s^3$, the arm seed uses

$$
q^s=q^r+d_0+b(s)(d_1-d_0),\qquad
v^s=v^r+\frac{6s(1-s)}{T}(d_1-d_0).
$$

This preserves zero endpoint velocities. When a sticking point moves on the same link with unchanged basis, the moment to distribute among the attached Cartesian grasps is $(p^r-p^s)\times R P$, in link coordinates. Here $P$ is the linear contact impulse and $R$ maps contact to link coordinates. Each eligible grasp receives an equal share in its own coordinates. Changes below $10^{-9}$ m are treated as numerical noise. No correction is applied to a different link. The value is an initialization proposal only. The Clarabel witness check refits the eight finger forces to the proposed wrench with a small balanced preload using 0.001 of the available capacity. No object constraint or actuator is added in MuJoCo.

For each arm use the centered mass-root impulse $I$, power velocity $w$ and polar direction $d$ from the native dynamics. Set $a=(\Delta E-w^T I)/(w^T d)$ above the zero-power cutoff and zero otherwise. The bounded-work seed satisfies

$$
h\tau^s = I + d\,\operatorname{clip}(a,-0.1,0.1)-\sum_c J_c^T P_c .
$$

The final correction variables are still optimization variables. During initialization let $A$ be the equality Jacobian restricted to interior arm positions, velocities and torques. Denote the variable scales by $D$ and inverse row norms of $AD$ by $W$. A damped normal equation gives

$$
B=WAD,\qquad
\Delta x = D B^T(B B^T + \lambda I)^{-1} W (b-g).
$$

The implementation uses a sparse solve. It caps the scaled step at 0.1, omits zero rows from the direction solve and ranks iterates with the **full** maximum bound violation. If the first coupled step worsens feasibility, the algorithm can eliminate diagonal torque rows and back-substitute on the fixed clock. The lowest residual seed goes to the original NLP. Ten iterations are reserved for projection, leaving 230 for the solver. Projection never determines the final active set. The same code works with either final solver and requires no IPOPT iteration for CI-DDP.

## Acceptance and timing

Each recovered interval needs the backend's strict status, an unscaled primal bound and an independent CasADi reverse-mode check of primal feasibility, stationarity, dual signs and complementarity at $10^{-6}$. The unrelaxed contact gate remains $2\times10^{-6}$. The independent Pinocchio and NumPy checks use $2\times10^{-5}$ and include work balance. These are centered PMI checks. The archived `literal` field separately compares a post-step velocity update to the optimized midpoint chart. A mismatch with that separate equation is retained. No continuous collision or hardware certificate follows.

The collector checks seed, endpoint, grid, solver and formulation identity before replacing a failed interval. `accepted_times.total_cpu_s` sums the accepted interval runs, including derivative construction and any predictor or restoration. `total_cpu_s` also charges the original failures and the retries in that plan. Neither includes separate endpoint controls, exploratory profiles, keyframe generation or the MuJoCo rollout. Runs shared a CPU pool. Do not compare wall times as isolated machine benchmarks. These are retrospective recovery results, with profiles chosen after failure inspection.

The [replay](../../../tools/replay_sequence.py) rebuilds all keys and independently revalidates every motion before execution. The [audit](../../../tools/audit_source_transfer.py) rechecks native traces, plan identity, disturbance, contact fractions and torque samples. The archive contains the plans and audit summaries. Re-run locally to regenerate the large raw traces.

### Interior settings and evidence

Restoration preserves the iteration budget and accepts an optional local barrier profile. CI-DDP merit's `low` profile sets the initial barrier to $10^{-9}$ and the floor for narrow bands to $10^{-12}$. The two IPOPT diagnostics use $\mu_0=10^{-12}$. The `low` option sets the initial bound multiplier to $10^{-4}$ and disables the initial constraint multiplier fit. The `mu-based` option requests a barrier-based bound multiplier. These options leave all acceptance tolerances unchanged. The SPRAL diagnostic changed only IPOPT's linear solver. None of the three IPOPT diagnostics for insertion OFF qualified.

The [profile record](profiles.json) identifies the original OFF insertion pilot by file hash. Its plan predates the explicit `--barrier` flag. The [integrated rerun](diagnostics/off-k5-ci-ddp-merit-integrated.json) tagged `low` took 58 CI-DDP iterations and matched every numeric array in the replayed pilot. The test compares the arrays independently of their different metadata. The integrated rerun is a reproducibility check and contributes no extra execution or cost to the comparison.

At the first loaded dwell, let $r=\min(\rho_{\mathrm{ON}},\rho_{\mathrm{OFF}})$ and $u=(1,-2,1)^T/\sqrt{6}$. The [pulse generator](../../../tools/replay_sequence.py) applies $f_i^W=0.5 r\, w_i R_i \operatorname{diag}(s_f)u$ at each object root with a squared-sine envelope for 0.5 s. Here $s_f$ is the task force scale, $R_i$ the initial local-to-world rotation and $w_i$ the allocation. For assembly the tabletop receives 80% and the leg receives 20%. Their orientations differ, so the two magnitudes should be reported separately. Every paired trial checks all body-specific world vectors and times.

The gripper verifier accepts a force witness only after Clarabel reports a successful status and the residual check passes. At the friction cone boundary the existing second solve can search within half the requested tolerance in each wrench component. The original wrench and tolerance remain the final test. Infeasibility rays from rejected solves are excluded from force arithmetic. The native records were audited again after this safeguard.

## Reproduce

Run from the repository root with its simulation and optimization dependencies, a C++17 compiler and Eigen available. The Linux x86-64 environment used Python 3.12.14, CasADi 3.7.2, IPOPT 3.14.11 with MUMPS 5.4.1, Pinocchio 4.1.0, Clarabel 0.11.1, MuJoCo 4.0.0, NumPy 2.3.5, SciPy 1.17.0 and GCC 14.2.0. The recorded runs used one BLAS thread and compiled the generated dynamics C with `-O0` and the Eigen servo with `-O3`. The following example uses the two archived sets of box keyframes.

```bash
export PYTHONPATH="$PWD/src:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=$(mktemp -d)
printf '#!/bin/sh\nexec cc "$@" -O0\n' > "$root/cc-model"
chmod +x "$root/cc-model"
export CC="$root/cc-model"
for mode in on off; do
    mkdir -p "$root/box/$mode"
    cp -R "docs/validation/pmi-target/panda/box/$mode/keys" "$root/box/$mode/"
done
python tools/recover_source_transfer.py "$root" box on ipopt --endpoint-control 4
python tools/benchmark_source_transfer.py plan "$root" box on ipopt
python tools/recover_source_transfer.py "$root" box on ipopt --execute
```

Each plan needs a fresh output folder. Use both key sets for every paired replay. The initial plan command creates a final plan directly if all its intervals pass. Run recovery only on failed batches. To repeat the recorded profiles in other cases, use the corresponding task, source and backend with the following options. Interval numbering starts at zero.

| Task | Source | Final solver | Recovery flags |
|---|---|---|---|
| panel | OFF | IPOPT | `--caps 30` |
| box | ON or OFF | IPOPT | `--caps 30` |
| box | ON | CI-DDP merit | `--caps 30 --predictor 4 45` |
| box | OFF | CI-DDP merit | `--caps 30` |
| assembly | ON | IPOPT | `--caps 30 --restore 5` |
| assembly | OFF | IPOPT | `--caps 60 --restore 5` |
| assembly | ON | CI-DDP merit | `--restore 5` |
| assembly | OFF | CI-DDP merit | `--restore 5 --barrier low` |

The assembly OFF IPOPT command is expected to stop before replay if interval 5 is rejected. The collector refuses incomplete plans. Its cost in the table includes the initial nine attempts and the two selected retries. The candidate for interval 4 and both retry logs are kept separately. A failed plan has no sequence objective or physical result.

For a replay of an archived final plan, copy the corresponding `final` folder into `$root/$task/$mode/$backend/` with both key sets already in place. Run `python tools/recover_source_transfer.py "$root" "$task" "$mode" "$backend" --replay-only` to execute and audit that plan.

## Response during the pulse

Run `python tools/measure_pmi_pulse.py "$root/$task/$mode/$backend/rollout" "$root/response.json"` on each audited trace. The script verifies the recording hash and the plan and disturbance metadata. For each forced body the [table](pulse-response.json) stores the maximum and final distance and the shortest relative rotation in radians over the pulse, measured from onset. Samples include both endpoints. These quantities describe motion while loaded. They include drift and closed-loop tracking errors. An otherwise identical no-pulse replay would be needed to estimate the incremental displacement caused by the pulse.

For panel records add `--contact-gaps` with the complete study directory layout. The optional pass loads the matching keyframes, interval files and scene. It recreates the required and measured contact masks independently of the summary, then checks agreement with the reported counts and fractions. The missing windows are half-open time intervals in seconds. The force mask spans 500 time steps while pose excursions include the 501st state at the end of the last step.
