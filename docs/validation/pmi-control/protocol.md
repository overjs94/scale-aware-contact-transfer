# Generalized-coordinate work and predictive torque feedback in MuJoCo

**Scope update.** This experiment predates the symmetric mass-root formulation. See the [separate implementation of IJRR (36)–(40)](../pmi-native/protocol.md).

[Results](README.md) · [Planning code](../../../src/contact_transfer/discretization.py) · [Controller](../../../src/contact_transfer/hybrid_control.py) · [Native checks](../../../src/contact_transfer/full_validation.py)

## What the two switches change

The task uses three fixed-base Panda arms. A Robotiq gripper holds one edge. Two spherical tools with 65 mm offsets support the panel. The nine archived keyframes, contact sites, tool assignment and eligibility of jig contacts stay fixed. Seven intervals use fixed-mode trajectory optimization. The fifth interval includes restricted CITO for the jig. All eight intervals are reoptimized. Both plans use the same [in-tree constrained DDP implementation](../../../src/contact_transfer/implicit_ddp.py), with CasADi derivatives and NumPy/SciPy linear algebra. This isolates the transition and execution stages. It does not evaluate the learned network or reselect tools.

| Component | Baseline | Experiment |
|---|---|---|
| Sec. IV transcription | `contact_coordinate_midpoint` | `contact_pmi_secant` |
| Torque commands | `sampled` | `pmi` |
| Controller inputs | Reference, native state and filtered object-on-tool wrench | Same |
| Physical plant | MuJoCo, implicitfast, 1 ms | Same |
| Jaw | Robotiq native position transmission and existing virtual force admittance | Same |

The baseline already integrates independent coordinates at the average endpoint velocity. It uses left-endpoint force maps. The original `contact_pmi` option remains available with its previous meaning. The new options are opt-in. No alternative physics engine is required.

## 1. Planning equations

Write $h$ for an optimized cell duration and $\bar v=(v_0+v_1)/2$. Free roots advance with the body-frame exponential. Independent arm joints obey $q_1-q_0=h\bar v$. Each attached site determines the remaining joint coordinates by closure at the nodes. This constraint can yield a different displacement from integrating all joint velocities independently. A released arm returns to the ordinary midpoint update.

Use $w=(q_1-q_0)/h$ on scalar arm joints and $w=\bar v$ on the object and any floating root. Midpoint positions use arithmetic joint averages and the SE(3) half-step on roots. For each arm and each separate object tree, write

$$
H(q,v)=\tfrac12v^\top M(q)v+V(q),\quad
I_0=M_m(v_1-v_0)+h b(q_m,w),\quad s=w^\top M_m w.
$$

The mass-metric discrete work correction is

$$
I=I_0+M_m w\frac{H_1-H_0-w^\top I_0}{s},\qquad s>10^{-12}\ {\rm J}.
$$

Below or at that threshold we use $I_0$. Independent validation still checks the endpoint energy and the work of the supplied inputs. The work identity at nonzero speed is imposed by construction. The use of actual joint displacement gives $h w^\top B U=\Delta q_a^\top U$ for fixed-base actuated arm coordinates. The interval effort $U$ is an optimization variable. It is not added to the execution controller's inverse dynamics a second time.

For an attached chart or a sticking material site the relative Jacobian in contact coordinates uses Simpson quadrature. With a constant vector of local impulse components during the step,

$$
J_*=(J_0+4J_m+J_1)/6,\qquad
I=h(BU-d)+\sum_c J_{*,c}^{\top}P_c .
$$

Here $P_c$ denotes the contact impulse and $d$ collects any additional passive bias, zero in this panel experiment. Both reaction sides use the same relative map. Open, sliding and unresolved contacts use $J_m$ for the impulse map. Nonpenetration, gap complementarity and the endpoint slip/friction checks remain at the right knot. These decisions preserve the event convention at impact and release. Quadrature does not guarantee zero contact work. A native Pinocchio and NumPy implementation checks momentum, work, feasibility and contact geometry independently of the CasADi expressions.

For a common comparison we also recompute all plans with a single midpoint $J_m$ for every contact, including the held sites, and actual arm displacement. This diagnostic uses the same definition of $w$ for every trial. For each body $b$ the diagnostic is

$$
\epsilon_b=\left|\Delta H_b-w_b^\top
\left[h B U + \sum_c J_{m,c}^\top P_c\right]_b\right|.
$$

The test has no additional external loads or passive hinge. The separate `work` field uses each method's own quadrature. Neither quantity is the energy of the MuJoCo rollout.

Both planners are declared extensions. The separate [manuscript Eq. (17) check](../../../src/contact_transfer/equation_contract.py) reintegrates the coordinates independently using the final velocity. At the original tolerance of $2\times 10^{-5}$, only intervals 0, 5 and 6 pass that check in both plans. This distinction applies even when the optimized midpoint scheme and the physical run both pass.

## 2. Predictive midpoint controller

Write $h_c=0.001$ s for the controller period. Each call uses current measurements only. The prediction freezes the inertia, bias, Jacobians, null-space map and measured wrench over a step. Let $J$ map to mixed tool velocity, $H_c$ rotate into the contact basis, $J_c=H_c J$, and $S_f$ select the force-controlled components. Let $S_m=I-S_f$. The desired joint displacement uses a local constant-acceleration expansion. The linearized task errors use the angular-first convention.

$$
u=v_d+\tfrac12 h_c a_d,\quad
z=J_{c,d}u-J_c w,\quad
C_x=D_x+\tfrac{h_c}{2}K_x,\quad
C_q=D_q+\tfrac{h_c}{2}K_q.
$$

The measured reaction $\lambda_m$ and reference $\lambda_d$ act on the robot at the same tool origin. With $e_f=S_f H_c(\lambda_m-\lambda_d)$, form $i^+=\operatorname{clip}(i+h_c e_f)$, $i_m=(i+i^+)/2$. The torque equation is

$$
\begin{aligned}
F_m &=S_m(K_x e_x+C_x z),\\
F_f &=S_f\operatorname{clip}(K_f e_f+K_i i_m+D_f z),\\
\tau(w)&=\operatorname{clip}\left(\operatorname{ID}(q,v,a_d)-J^\top\lambda_d+
J_c^\top(F_m+F_f)+N^\top[K_q(q_d-q)+C_q(u-w)]\right).
\end{aligned}
$$

Here $N$ is the regularized dynamically consistent projector of the existing controller. Its torque action remains one-sided. The predictor solves for the actuated arm subset $A$ while holding the velocities of the separately controlled fingers fixed.

$$
2M_{AA}(w_A-v_A)=h_c[\tau(w)+J^\top\lambda_m-b(q,v)]_A .
$$

A piecewise affine Newton solve includes the feedback clamp and actuator limits. It accepts a maximum absolute impulse residual of $10^{-11}$ in joint impulse units and raises an error after 12 unsuccessful evaluations. The force integral is committed only once and held on actuator saturation. The reference and measurement enter on opposite sides of the force balance. The predicted velocity is compared with the two consecutive measured velocities on the next call. The last step has no next controller call and is excluded from that error.

The arm sends only the converged torque to MuJoCo. The engine computes physical reaction forces and advances the free panel independently. Position-controlled arms retain the existing virtual admittance path. The predictor does not model a manufacturer's internal servo. This experiment does not cover mobile whole-body torque control.

## 3. Scope of the energy relation

For a constant linear PD acting directly on joints, $e=r-q$ and consistent midpoint kinematics imply

$$
h_c w^\top\tau_{PD}+\Delta(\tfrac12e^\top K_q e)
=h_c u^\top\tau_{PD}-h_c(u-w)^\top D_q(u-w).
$$

Moving references supply work. Projection, clipping, PI memory, rotating frames and the difference between predicted and actual motion all require additional accounting. The discrete work check on the planner and convergence of the velocity predictor do not prove passivity of the coupled plant. This is a project-specific method inspired by the discrete mechanics of [Kim et al.](https://doi.org/10.1177/0278364917731821) and the general-coordinate discussion in [Lee et al., Sec. II](https://doi.org/10.1109/TRO.2022.3226149). Equation-level equivalence with the original IJRR integration algorithm remains unverified.

## 4. Reproduction

Follow the [dependency and model setup](../integration-65/protocol.md#reproduction) and use new output directories. The explicit override [secant-midpoint.json](../../../configs/secant-midpoint.json) selects the planner only. [pmi-hybrid.json](../../../configs/pmi-hybrid.json) enables both stages with measured force feedback in a new full framework run. The controlled experiment below uses the archived panel profile and varies the two switches independently.

~~~bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=docs/validation/realization/rerank
out=outputs/pmi-control
mkdir -p "$out"
for mode in contact_coordinate_midpoint contact_pmi_secant
do
  python tools/benchmark_sequence.py --root "$root" --task panel \
    --backend ci-ddp --policy auto --budget 180 --update "$mode" --output "$out/$mode"
done
~~~

A timeout makes the initial benchmark return a nonzero exit status. The following commands reproduce the retry used here if interval index 2 times out. Skip these if the plan is complete. Retain the initial failure report. A failed physical execution cannot trigger a planner retry.

~~~bash
mode=contact_pmi_secant
python tools/benchmark_sequence.py --root "$root" --task panel \
  --backend ci-ddp --policy auto --budget 420 --update "$mode" --indices 2 \
  --output "$out/timeout-retry"
python tools/retry_sequence.py --first "$out/$mode" --output "$out/verified-$mode" \
  "$out/timeout-retry"
~~~

We also repeated the baseline solve at index 2 with the same raised limit to match CPU settings. The repeat must produce a byte-identical interval archive before it can contribute to the matched timing comparison.

~~~bash
python tools/benchmark_sequence.py --root "$root" --task panel \
  --backend ci-ddp --policy auto --budget 420 --update contact_coordinate_midpoint \
  --indices 2 --output "$out/baseline-repeat"
~~~

The merge tool requires matching endpoints, initial decision hash, dimensions, seed, solver, policy and configuration. Every successful solve from the first pass is retained. The merged totals charge the failed attempt as well. The per-solve CPU timer is checked at iteration boundaries. Total CPU includes transcription, solver setup and validation.

~~~bash
base=$out/contact_coordinate_midpoint
pmi=$out/contact_pmi_secant
if test -d "$out/verified-contact_pmi_secant"
then
  pmi=$out/verified-contact_pmi_secant
fi
for dir in "$base" "$pmi"
do
  python tools/replay_sequence.py --root "$root" --input "$dir" \
    --torque-integration sampled --output "$dir/replay"
  python tools/replay_sequence.py --root "$root" --input "$dir" \
    --torque-integration pmi --output "$dir/replay_pmi"
done
python tools/audit_pmi_control.py --root "$root" --output "$out/audit.json" "$base" "$pmi"
~~~

When comparing a timeout retry with a matching baseline repeat, append `--baseline-repeat "$out/baseline-repeat"` to the audit command. A repeat with a changed trajectory requires separate execution and cannot reuse a prior trace.

The audit requires the plan, reference samples, time grid and initial state to match within each controller pair. Across planners it checks the initial decision vectors, grid sizes, task, model, physical contact parameters and controller settings. Optimized durations can differ. A failed execution remains a recorded failure when its raw trace is available.

## 5. Additional checks

The per-step torque cost is sensitive to the host. To separate it from geometry construction, sensing, physics, rendering and file I/O, run the optional paired timing benchmark. This reuses a single baseline trace as a source of inputs. The same inputs go to both controller variants. It reconstructs the filtered mixed wrench by inverting the logged contact-frame error transform. Joint velocities come from consecutive scalar joint positions under the native implicitfast update. The planned references are checked against the recorded joint references.

~~~bash
python tools/benchmark_pmi_servo.py --root "$root" --baseline "$base" --output "$out/servo.json"
~~~

Timing includes three torque calls per tick, including the predictor diagnostics when enabled. Each controller is warmed up for ten calls per arm. Four paired rounds alternate order. Each round uses three windows starting at 4, 14 and 22 s, each 80 samples long. The integrators and diagnostic state reset at each window. The median of the four mean CPU times describes the Python implementation on the current host. These calls have no influence on the original rollouts.

Joint RMSE covers all 21 actuated arm joints at each stored configuration, including the last sample. Torque RMS and the RMS of adjacent command changes use only the same joints. The normal force RMSE uses the last entry of the angular-first, contact-frame feedback error on each point tool. It includes the entire episode, including preparation, unloading and release. This measurement uses the controller's 10 ms low-pass filter. Raw contact retention, jaw forces and final support use the engine reaction forces.

A separate work diagnostic includes an additional freshly optimized implicit midpoint transcription and the previously published [contact_pmi archive](../integration-65/ci-ddp/contact_pmi/planning.json). The latter is included for mechanical comparison only. Its historical runtime is excluded from the paired performance comparison.

~~~bash
python tools/benchmark_sequence.py --root "$root" --task panel --backend ci-ddp \
  --policy auto --budget 180 --update contact_implicit_midpoint --output "$out/contact_implicit_midpoint"
python tools/audit_pmi_control.py --root "$root" --work-only --output "$out/planning-work.json" \
  "$base" "$out/contact_implicit_midpoint" docs/validation/integration-65/ci-ddp/contact_pmi "$pmi"
~~~
