# Frozen-controller validation and planning headroom

[Results in Korean](README.md) · [Control law and source objective](../pmi-margin/method.md) · [Frozen design](protocol.json) · [Optional reserve](reserve.json) · [Runner](../../../tools/benchmark_lift_holdout.py)

## What changes in each comparison

1. **Source refinement.** The four archived [RBY1 and RB5-850E plans](../pmi-margin/plans) use scale 4, synthetic contracted anchors and G/P/P. Refinement uses either the nominal wrench alone or a common 64-vertex wrench box with optimized radius. Both treatments preserve force balance and use the same target pipeline. The arm postures may differ across refinements. Each treatment keeps the same robot configuration and plan across its entire test grid. The panel and mobile base start in identical poses across treatments. Neither learned inference nor selection of the tool combination is tested here.
2. **Planning headroom.** Re-solve the three target intervals from their common geometric initialization. The only planning changes are the effort fraction and point-force floor. The existing 0.1 N·m planning allowance at the gripper is retained. Test the same unforced and forced schedules on the reference plant and the joint mass and friction perturbation. Only complete feasible plans are eligible. The requirement for a complete plan is also reported separately. The on-treatment reserve comparison reuses conditions from the first grid and is a paired diagnostic.
3. **Transfer checks.** Replan the wheel-driven portion of a full mobile task. Separately, inject a local disturbance during a stationary keyframe of three saved 3-Panda plans. These checks have different controllers and tasks. Keep them outside the paired success counts.

All three use native MuJoCo contact at 1 ms. The docked tests retain the previous 10 N external tip reference, 0.2 s admittance, 0.90 shaping threshold, 0.98 servo cap, 4 ms back-calculation and 1 s recovery. Wheels use torque and the other joints use position control in the docked test. The command governor uses the inner PD gains. A reference floor is distinct from measured normal load. No pose weld, scripted pickup, object actuator or prescribed free-body trajectory supplies the support. The simulated RB5 arm uses the repository's model limits. Hardware ratings and bandwidth still require verification.

## Physical grid

The [protocol](protocol.json) fixes two new oblique force pulses, one unforced reference and the Cartesian product of two densities and two friction settings. The nominal unforced case was used during development and serves as a repeat. Keep both 65 mm spherical tools and gripper pads unchanged. With $s\in\{1,1.1\}$, use $m'=s m$ and $I'_C=s I_C$ for the panel at the same center of mass. Set sliding friction on both sphere–panel pairs to $\mu\in\{0.8,0.68\}$. The planner and controller retain the nominal model. Recheck the measured friction cones at the actual coefficient.

For $t_0\le t\le t_0+0.5$ in seconds, apply a force at the panel root in world coordinates and zero moment there. The force is zero outside this window.

$$
F(t)=3.6\,\sigma\frac{[1,-2,1]^\top}{\sqrt{6}}
\sin^2\!\left(\pi\frac{t-t_0}{0.5}\right)\ {\rm N},
\qquad (t_0,\sigma)\in\{(2.7,+1),(5.2,-1)\}.
$$

Sign and timing vary together. Their effects cannot be identified separately. Each combination is a deterministic replay. The two solvers share the physical cases. Counts describe this finite grid and carry no independent-trial statistical interpretation.

## Torque, load and feasibility

The target solver uses a fixed-pose dwell, fixed-contact lift and restricted contact-implicit support departure. The existing centered PMI discretization, cost weights, $10^{-6}$ final tolerance and solver iteration budgets stay fixed. Retain the physical effort rating for objective normalization and replay. Constrain the planned efforts and maintained support impulses by

$$
|\tau_{j,k}|\le(1-\eta)\bar\tau_j,\qquad
h_k f_{\min}\le p_{n,k}\le h_k\bar f_n,\qquad
\|p_{t,k}\|_2\le\mu p_{n,k}.
$$

The original setting uses $(\eta,f_{\min})=(0,2\,{\rm N})$ and the reserve uses $(0.10,4\,{\rm N})$. A departing support has no minimum during its release interval. Gripper moments satisfy $|m_i|\le\bar m_i-0.1\,{\rm N\,m}$. The [SOCP sweep](preflight/static.json) tests discrete effort fractions at the same initial posture. For fixed anchors, continuous maintenance and zero motion, nominal equilibrium is a necessary condition. With $\rho=0$ all vertices coincide. The optional precheck retains just a pair of identical nominal constraints. Only a Clarabel PrimalInfeasible verdict stops planning. A feasible or inconclusive verdict continues to the original nonlinear solve. This screen cannot rule out other postures, contact choices or motions. It is disabled by default. The screen and the unscreened planning records are separate runs.

For the independent [capacity calculation](../../../tools/benchmark_pmi_handover.py), freeze the motion of each of the eight lift cells. Let $A_{ik}$ map local tool reaction to the opposite generalized panel load, $T_{ik}$ map it to the actuated generalized coordinates, $b_k$ be the nominal panel inverse dynamics and $d_k$ the arm inverse dynamics without tool reactions. At each vertex choose new admissible reactions $w_i^v$.

$$
\begin{aligned}
\max\ &\rho_k \\
\text{subject to}\quad
&\sum_i A_{ik}w_i^v=s b_k+\rho_k E_k D v,\qquad v\in\{-1,1\}^6,\\
&\left|d_k-\sum_i T_{ik}w_i^v\right|\le (1-\eta)\bar\tau,\qquad
w_i^v\in\mathcal W_i(\mu,f_{\min}).
\end{aligned}
$$

Uniform density scaling changes the entire panel inverse dynamics, including inertia and gravity. The robot terms are unchanged. All three peak force components are strictly below the smallest corresponding certified half-width over the loaded cells and all tested plants. The feasibility calculation permits different reactions at each vertex. Tracking dynamics, contact transients, structural compliance and servo delay can prevent that redistribution during execution. A positive bound gives no closed-loop stability guarantee.

## Native scoring

The [raw audit](../../../tools/benchmark_lift_margin.py) reopens each trace, checks ordering and initial conditions and recomputes force and moment envelopes at the transferred anchors. Both pads and both tips are required from 2 s until 6 s. Both pads and the mobile tip remain required through 8 s. Count simultaneous gaps only once per time sample. Compare the pre-pulse joint and free-body history against the same unforced run and compare the same 500 ticks in each pair.

- The original physical gate requires keyframe errors below 15 mm and 0.08 rad, base tilt below 0.08 rad, over 95% retention for every required contact, successful departure, no disallowed penetration, measured force and moment checks and zero saturated actuator samples throughout the run. The gripper limit is 1 N·m per component with a 0.01 N·m numerical allowance.
- The continuity gate additionally requires zero missing ticks. The sensitivity column applies the 1 N·m moment bound without its numerical allowance while keeping all other physical gates.
- The planning diagnostic measures external support below 2 and 4 N over 4,000 loaded samples per run. The count of shaped servo samples counts joint and time pairs above the shaping threshold. Requested effort includes the accumulated back-calculation offset immediately before the current shaping step. It does not predict an unguarded rollout.

For a geometric check of the external tip, [restore the native joint and free-body poses](../../../tools/lift_support_gap.py) without stepping the solver. With sphere center $c$ in the panel frame, half extents $a$ and tip radius $r$, evaluate $d=|c|-a$ and $g=\|\max(d,0)\|_2+\min(\max_j d_j,0)-r$. A positive $g$ is separation. A nonpositive $g$ can coexist with less than 1 mN of contact force. Match reconstructed distances to every reported sphere–panel contact within $10^{-9}$ m. Missing measurements at a different tool are tracked separately.

## Reproduction

Use MuJoCo 4.0.0 and the [mixed-arm assets and dependencies](../pmi-integrated/protocol.md). Run from the repository root. The [three-task setup](../pmi-strict/protocol.md) also requires the native PMI controller and build prerequisites. The archive retains compact JSON reports, input plans and trace hashes. Regenerate the raw traces for independent rescoring. Hardware, numerical libraries and concurrent execution affect timing.

~~~bash
export PYTHONPATH="$PWD/src:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
run=$(mktemp -d)
study=docs/validation/pmi-heldout
python tools/benchmark_lift_holdout.py --output "$run" --stage trials --workers 4
python tools/benchmark_lift_holdout.py --output "$run" --stage plan
python tools/benchmark_lift_holdout.py --output "$run" --stage screen
python tools/benchmark_lift_holdout.py --output "$run" --stage reserved
python tools/run_mobile_carry.py --output "$run/mobile" \
  --guard-protocol "$study/protocol.json" --reserve "$study/reserve.json"
python tools/audit_holdout_transfer.py --case mobile --run "$run/mobile"
for task in panel box assembly; do
  python tools/replay_sequence.py \
    --input "docs/validation/pmi-strict/data/$task/after/ci-ddp-merit" \
    --output "$run/$task" --torque-integration pmi_root_eigen \
    --release-duration .12 --dwell-direction 1 -2 1
  python tools/audit_holdout_transfer.py --case "$task" --run "$run/$task"
done
~~~

For an existing raw lift directory add the flag `--audit-only` to either replay stage. The paired protocol stops if the eligible set changes. To use the static precheck during regular lift planning set `precheck_dwell` to true in the strict PMI lift configuration.

## Transfer scope

The mobile carry uses a torque-controlled Panda and RBY1 position servos with torque-driven wheels. The optional controller guard acts only on position channels. The whole-body IPOPT solve budgets tracking headroom on the 8–24 s drive with optimized wheel and ground reactions. The approach and seating use the existing mobile keyframes and allocation. The drive uses its existing collocation model. Generalized-coordinate PMI for the moving base remains open.

The 3-Panda checks reuse all verified intervals, the original tool assignments and the Eigen PMI torque predictor. For a validated initial dwell of duration $T$, the pulse spans its central quarter. For body $i$ let $\alpha_i$ be its configured share, $R_i$ the initial rotation and $D_F$ the local force scales. The world force peak is $R_i \alpha_i (0.5\rho_0)D_F u$ where $u=[1,-2,1]^\top/\sqrt6$. The box receives a base force with zero applied hinge torque. Assembly uses the 80/20 tabletop and leg split. These keyframe loads are independent of the 3.6 N docked pulse. The keyframe bound applies to the first pose only. The whole episode is checked against the task's original success conditions, including at least 99% required loaded-contact retention.

Regenerate the comparison figure from the archived trial CSV with Matplotlib.

~~~bash
python docs/validation/pmi-heldout/plot.py
~~~
