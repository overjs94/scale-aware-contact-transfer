# Online point-force redistribution under a matched panel disturbance

[Results](README.md) · [Twelve executions](summary.json) · [Earlier planning protocol](../pmi-continuity/method.md)

## Controlled comparison

Each row uses one previously verified three-arm panel plan with the original time grid, contacts and feedforward commands. The source margin switch affects Sec. III-B. Both settings retain target feasibility checks. Each plan comes from the corresponding IPOPT or CI-DDP merit run. The offline objective, solver tolerances, 65 mm tools, contact settings and assessment remain fixed. No offline solver runs inside this experiment. The two IPOPT baselines use the earlier [matched records](../pmi-continuity/panel-minus-z-default). Ten full MuJoCo runs start from rest. Each uses a passive panel, three spherical point tools and 30.581 s of simulation. The original name `edge_grip` denotes one point tool.

The applied force is $0.5\min(\rho_{0,\rm ON},\rho_{0,\rm OFF})R_0(0,0,-1)^T\sin^2(\pi(t-2.75)/0.5)$ N for $2.75\leq t\leq3.25$ s. The task's translational scaling is one. The fixed world peak is $(-0.166399,0,-0.782844)$ N. This choice came from the previous directional sweep. The radius belongs to the first target key and gives a static feasibility test. It gives no dynamic guarantee at the end of travel.

For each paired plan check the archived interval hashes, plan identity, initial pose, MuJoCo model hashes, external pulse and effective native controller parameters. The case fingerprint includes execution settings and can change between profiles. The measured policy in `online_allocation.policy` contains task defaults. The effective torque integrator and release override are recorded in `native.controller_configuration`. All cases use 1 ms physics and the C++/Eigen mass-root PMI torque controller with the 10 ms point-force filter, normal gains 0.25 and 1, and normal damping 160. MuJoCo advances the physical state. The observation path requires simulator contact and object state measurements and has no physical robot validation.

## Observer and allocator

The [observer](../../../src/contact_transfer/full_execution.py) uses the angular-first body twist $v$ and all measured contact contributions $J_c^T w_c$ on the object. The update for step $h=0.001$ s and filter time constant $T=0.03$ s is

$$
\hat d_k=\hat d_{k-1}+\frac{h}{T+h}
\left(M_k\frac{v_k-v_{k-1}}{h}+b_k-\sum_c J_{c,k}^T w_{c,k}-\hat d_{k-1}\right).
$$

The observer uses a backward difference in body coordinates and a componentwise filter. It has no access to the external-force schedule. With reference motion expressed in the measured body frame, the [allocation problem](../../../src/contact_transfer/online_wrench.py) uses

$$
a^*=a_d+100e+20(v_d-v),\qquad
A\lambda=\hat d+w_{\rm env}-b-Ma^* .
$$

Here $e$ contains the body rotation log and local position error, $w_{\rm env}$ is the measured environmental contribution and $A\lambda$ maps reactions on the tools. The opposite wrench acts on the object. The column map $B$ converts cone variables $x$ to stacked contact wrenches $\lambda=Bx$. At 10 ms intervals the controller requests a Clarabel solution

$$
\min_x \| Bx-\lambda_{\rm plan}\|_W^2+10^{-5}\|x\|_2^2,\qquad
-\tau_{\max}\leq b_r-T_r Bx \leq \tau_{\max},
$$

subject to the balance above, inactive wrenches fixed to zero and each active point satisfying $m_i=0$, $0\leq f_{n,i}\leq40$ N and $\|f_{t,i}\|_2\leq\eta\mu f_{n,i}$ with $\mu=0.8$. The weight uses inverse squared characteristic length on moments and unit force weight. The solver request uses tolerance $10^{-8}$. Acceptance requires Solved or AlmostSolved and a recomputed maximum residual below $2\times10^{-5}$. A rejected solve holds the original plan reaction sampled at that update until the next update. Actual joint commands also include feedback, so torques are checked again on the physical trace. Rank-deficient modes can only enforce the controllable projection. The accepted commands counted here were checked for full six-dimensional balance.

- **Planned** keeps the original hybrid servo and the optimized reactions.
- **Knot** enables the existing observer and allocator with $\eta=1$. It uses the interval's initial velocity and finite-difference acceleration.
- **Tracking** uses $\eta=0.9$ for the requested point forces only. It also uses [analytic pose derivatives](../../../src/contact_transfer/allocation_reference.py), disables planned zero-normal point tools and returns all arms to the planned schedule whenever a non-arm impulse has force norm above 0.1 N after division by its interval duration. The decision uses the stored plan every control tick. The 10 ms status counter includes the final release. The threshold excludes small residual impulses and follows the loaded-contact convention. This global rule also suspends correction for other bodies if used with a multi-object plan. Only the single-body panel has been evaluated here.

For the last variant the same cubic Hermite curves as the pose reference supply $p$ and $z$, where $R=R_0\exp([z]_\times)$. With the SO(3) right Jacobian $J_r$,

$$
\omega_d=J_r(z)\dot z,\quad \dot\omega_d=J_r(z)\ddot z+\dot J_r(z)\dot z,\quad
u_d=R^T\dot p,\quad \dot u_d=R^T\ddot p-\omega_d\times u_d .
$$

The final transport to the measured frame is in `reference_tangent`. The tests use pose and velocity differences, including stationary rotations. Tracking changes several choices together. Isolating their individual effects requires separate ablations. Short development runs explored filtering and cone reserve on the same panel. An early tracking attempt could not serialize its flags and an early threshold reacted to numerical impulses. Neither provided a complete scored run. The final panel comparison is exploratory.

## Verification and timing

[Decision checks](../../../tools/audit_allocation.py) compare counts, schedule, fallback commands and solver status. For full-rank rigid point cases they independently form the sum of forces and moments at the planned contact positions and check the point constraints against the logged right-hand side. This does not independently reconstruct the observer estimate. The [native diagnostic](../../../tools/measure_point_loads.py) sums forces using both geometry orders and rotates them to actual object contact frames. It checks the physical cone with the original coefficient and load bound at **every** 1 ms holding sample from 2.1 s, then reproduces the historical 50 ms counts and peak residuals. A zero reaction can satisfy the cone. [Contact gaps](../../../tools/measure_pmi_pulse.py) count required loaded samples separately, with planned normal load above 0.1 N and measured force norm above 0.001 N for presence. Tool samples are summed, so overlapping gaps contribute separately.

The existing assessment requires maximum translation and rotation errors at most 8 mm and 0.06 rad, at least 99% retention per required interface, the original sampled wrench check, task completion, geometry and effort checks. The supplementary 1 ms checks do not change that score. This finite-step test does not prove continuous contact.

Allocation timers cover the Python allocator through conic solution and residual checks. They exclude the observer, dynamics construction and servo. Timings under concurrent CPU load include scheduling delays. The simulated cadence is not a hard real-time result. Native traces and decision logs are regenerable locally. The repository stores their hashes and reduced results.

## Infeasible requests

For each **rejected** full-rank rigid point request $b_*$, let $A_i$ map a local force to its object-frame wrench using the archived keyframe contact position $p_i$ and rotation $R_i$.

$$
A_i f_i = \begin{bmatrix}p_i\times(R_i f_i) \\ R_i f_i\end{bmatrix},\qquad
A_i^T y = R_i^T(y_v+y_\omega\times p_i)=u_i .
$$

If $u_{i,n}\geq\mu_i\Vert u_{i,t}\Vert_2$ for each active point, every unilateral Coulomb force satisfies $y^T A_i f_i\geq0$. Consequently $y^T b_* < -2\times10^{-5}\Vert y\Vert_1$ precludes even a balance residual of $2\times10^{-5}$ in the componentwise maximum norm. This test uses the original coefficient and omits effort and normal upper bounds. The proof applies to the fixed request and fixed contact geometry.

The [certificate tool](../../../tools/certify_point_requests.py) uses SciPy HiGHS with an inscribed 16-sided approximation of the dual cones to **find** a direction. It then evaluates the circular cone inequalities directly with strictly positive slack. Failure to find a direction would be inconclusive and is encoded as a zero vector. The [record tests](../../../tests/test_allocation_response_records.py) recover contact frames from the corresponding keyframes and recheck all 1,220 certificates without an optimizer. No rejected sample in this experiment lacked a certificate. Arrays contain the time, active mask, phase, original request, solver status, coefficients, separating direction and the associated log and plan hashes.

## Reproduction

Run from the repository root with the [earlier dependencies](../pmi-continuity/method.md), Eigen, Matplotlib and a C++17 compiler. The generated model compiler used the same optional `-O0` wrapper as in that study. The eigen controller uses its native build flags. These commands regenerate all 12 trials including the two historical baselines. A failed physical trial returns status 1. Keep it in the denominator when the audit exists.

~~~bash
set -eu
export PYTHONPATH="$PWD/src:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=$(mktemp -d)
printf '#!/bin/sh\nexec cc "$@" -O0\n' > "$root/cc-model"
chmod +x "$root/cc-model"
export CC="$root/cc-model"
base=docs/validation/pmi-target/panda
for profile in planned knot tracking; do
    trial="$root/$profile"
    options=()
    if [[ "$profile" != planned ]]; then options+=(--allocation .01 .03); fi
    if [[ "$profile" == tracking ]]; then options+=(--tracking-allocation .9); fi
    for mode in on off; do
        mkdir -p "$trial/panel/$mode"
        cp -R "$base/panel/$mode/keys" "$trial/panel/$mode/"
    done
    for mode in on off; do
        for solver in ipopt ci-ddp-merit; do
            rel="panel/$mode/$solver"
            dir="$trial/$rel"
            src="$base/$rel"
            if [[ -d "docs/validation/pmi-recovery/$rel/final" ]]; then
                src="docs/validation/pmi-recovery/$rel"
            fi
            mkdir -p "$dir"
            cp -R "$src/final" "$dir/"
            python tools/recover_source_transfer.py "$trial" panel "$mode" "$solver" \
                --replay-only --dwell-direction 0 0 -1 "${options[@]}" || test -f "$dir/rollout/audit.json"
            python tools/measure_pmi_pulse.py "$dir/rollout" "$dir/contact.json" --contact-gaps
            python tools/measure_point_loads.py "$dir/rollout" "$dir/point-loads.json" --csv "$dir/forces.csv"
            if [[ "$profile" == knot ]]; then
                python tools/certify_point_requests.py "$dir/rollout" "$dir/rejections.npz"
            fi
        done
    done
done
python tools/plot_point_handoff.py "$root/handoff.csv" --forces "$root/knot/panel/on/ipopt/forces.csv" "$root/tracking/panel/on/ipopt/forces.csv"
python -m pytest -q tests/test_allocation_response*.py
~~~
