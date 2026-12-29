# Measured support during wrench redistribution

[Study](README.md) · [Paired results](summary.json) · [Observer and earlier baseline](../pmi-response/method.md) · [Solver](../../../src/contact_transfer/online_wrench.py)

## What changes at the jig

The earlier panel study found 1,220 infeasible requests under fixed contact geometry. It supplied [separating directions](../pmi-response/method.md#infeasible-requests) for each rejected request. Running the same equality solver longer cannot make those fixed requests physically achievable. This experiment changes the online tracking objective in the presence of measured support. The stored contact plan, offline objective, trajectory solver tolerances, servo gains, effort limits and physical assessment stay fixed.

We use angular-first coordinates and tool reactions. For local wrench variables $x$, let $B$ map the contact parameterization to tool wrenches $w=Bx$, $G$ map $x$ to generalized reaction on the tools, and $T$ map $x$ to robot torques. With measured non-robot contact load $w_e$, estimated disturbance $\hat d$, object bias $b$ and requested acceleration $a^*$, define

$$
r=\hat d+w_e-b-Ma^*,\qquad Ma=\hat d+w_e-b-Gx .
$$

The [controller](../../../src/contact_transfer/full_execution.py) retains the previous body-state observer and the Knot trajectory reference. The control code reads measured state and contacts without reading the perturbation schedule. Each rigid root whose measured non-robot resultant force exceeds 0.1 N gets six adjustable balance components. Other roots and internal hinge coordinates stay in the hard set $H$. A pure couple does not trigger this rule. Non-robot contact can include another object or an unexpected collision. The physical assessment still checks unexpected contacts. The switch uses neither a task name nor a handoff time.

For each supported root the corresponding diagonal block of $D$ is $\mathrm{diag}(\ell^{-2}I_3,I_3)$, zero elsewhere. The task supplies characteristic length $\ell$. $W$ uses the same moment and force units per contact. Let $s=1$ if at least one root has measured support, otherwise zero. At each requested update solve

$$
\begin{aligned}
\min_x\quad & \|Bx-w_{\rm plan}\|_W^2+10^{-5}\|x\|_2^2
+s\|Bx-w_{\rm prev}\|_W^2+\|Gx-r\|_D^2 \\
\text{subject to}\quad & U_H^T (Gx-r)_H=0,\quad
-\tau_{\max}\le b_r-Tx\le\tau_{\max}, \\
& w_i\in\mathcal C_i,\quad w_i=0\ \text{for inactive tools}.
\end{aligned}
$$

Here $U_H$ spans the image of the active columns of $G_H$. If that image has full row rank the equation is imposed without projection. A rank loss on unsupported components is reported separately. The previous command is the most recently allocated tool-local reference, initialized from the plan. The change penalty acts on all tools during support. It is a smoothing cost with no hard rate bound. The feasible acceleration implied by a chosen wrench is

$$
a=a^*-M^{-1}(Gx-r).
$$

The controller sends the redistributed force reference to the existing low-level loop. It does not impose the above acceleration in MuJoCo. A solution with nonzero $D$ can have nonzero original-request error. We distinguish support updates from exact full-rank requests. A rejected solution triggers the original planned command at that update. The original hard tracking profile remains available.

The controller still enforces the conic contact constraints, commanded effort bounds and activity masks. The projected objective has no authority to change a unilateral cone, a jaw limit or the target margin from Sec. III-C. Simulator effort and contact checks remain necessary because the inner servo also applies feedback.

## Implementation and timing

For the quadratic convention $\tfrac12 x^TPx+q^Tx$ the additional terms give

$$
P=2\left[(1+s) B^TWB +10^{-5}I+G^TDG\right],\qquad
q=-2\left[B^TW(w_{\rm plan}+s w_{\rm prev})+G^TDr\right].
$$

The [condensation code](../../../src/contact_transfer/allocation_matrices.py) reuses immutable contact blocks per allocator. The optional [Eigen kernel](../../../src/contact_transfer/allocation.cpp) forms the wrench map, torque map, quadratic matrix and gradient. NumPy uses the same algebra. Python assembles constraints, checks the active subspace and verifies residuals. Clarabel solves the SOCP in all timed cases. The earlier sparse implementation supplies the hard-balance comparison. Each kernel is warmed up before timing. The native controller and optimizer kernel are separate components. An Eigen kernel needs a C++17 compiler and Eigen headers at build time.

The [paired benchmark](../../../tools/benchmark_allocation_kernel.py) takes every fifth request from a full IPOPT OFF panel replay for three rounds. It rotates evaluation order. Robot and object poses come from measured samples. Robot bias is gravity at the sampled pose, allowing the *same* inputs to be used without reconstructing unlogged velocities. This is a kernel benchmark. The full rollout uses inverse dynamics including acceleration and uses its own physical gates. Hard balance is benchmarked with all three implementations, then support-aware control with NumPy and Eigen. Timers include the allocator API, matrix assembly, conic solution and residual checks. They exclude compilation, sensors, FK and Jacobians, reference control and simulation. Thread CPU and wall time are reported separately. The full rollout timings in each result include scene setup, stepping, trace generation and logging. Neither timing establishes a hard real-time deadline.

The [callback benchmark](../../../tools/benchmark_support_loop.py) replays the first 3.75 s of the same OFF panel trajectory in MuJoCo. It requires identical joint positions, object poses, actuator torques and clock values throughout that prefix. The measurement window starts at 2 s. For each of 1,750 ticks the serial cost is the sum of the reference, observation and command callbacks. The command callback includes the allocation on 175 ticks and all three arm servos on every tick. The timer excludes the physics step, simulator-side trace capture and compilation. Internal controller logging is included. The test reports both wall time and thread CPU time. The first 2 s initialize the servo. The first online SOCP falls inside the timed window. It compares observed computation times to the nominal budget without sleeping or changing simulated time. This measures serial cost on the available cloud CPU, with no hardware or scheduling guarantees.

## Mixed position-controlled system

The [docked lift adapter](../../../src/contact_transfer/lift_allocation.py) uses the shared allocator for two RBY1 arms and one RB5-850E. The gripper uses the lift planner's bounded wrench model. The two point supports use Coulomb cones. The signed unknown load is estimated from the panel inertia, bias, measured velocity change and contact forces after transporting moments to the panel origin. This nominal model sees a 10% heavier simulated panel. The new request is the plan's resultant evaluated in the current contact bases plus the estimated load. For anchor $p_i$ and orientation $R_i$ the object-frame reaction is

$$
G_iw_i=
\begin{bmatrix}R_i m_i + p_i\times(R_i f_i) \\ R_i f_i\end{bmatrix}.
$$

The RBY1 torque map uses both arm subtrees of the floating model. The position controllers use inverse-dynamics feedforward converted to position offsets. The existing admittance, preload and servo reserve remain active. The force allocator runs after initial closure from 2 s to the end of the 8 s handoff, with the RB5 command disabled at its 6 s scheduled departure. The actual lift has no jig, so the external-support objective is not activated here. The base remains a simulated free chassis in a stationary handover. There is no demonstration of driving under perturbation, hardware torque accuracy, or direct RB5 torque control. The benchmark rechecks the logged local commands against the contracted anchor positions and compares pre-allocation effort histories.

## Protocol

- Four control trials replay the same −Z pulse used in the [preceding study](../pmi-response/README.md). Control and earlier Knot trials are matched by plan, initial pose, model, effective low-level controller and applied pulse. Jig and edge peaks in the published CSV span 21.740–25.300 s at 1 ms, including release.
- Six additional full-length IPOPT trials use $(2,-1,-3)/\sqrt{14}$ in the first keyframe's local coordinates. Both source settings use half the common first-key radius and the same task scales. The assembly pulse is distributed over two free roots. No parameters change between tasks. In the panel and box the load is on a single root. New directions were specified before these runs. This is one direction per plan and gives no statistical estimate.
- The position-controlled comparison uses the previous intermediate admittance settings, mass plant and a new 3.6 N pulse in the same normalized direction in world coordinates from 3.6 to 4.1 s. Each component lies within the frozen lift force limits computed for both source settings. Each pair shares the same plan, initial state, model, guard and pulse. No static radius is a continuous-time stability guarantee.
- All three Panda tasks retain the original execution checks. In addition, the [1 ms diagnostic](../../../tools/measure_point_loads.py) evaluates the point contacts. Finite grippers retain the original sampled wrench and native jaw checks. Do not interpret a zero point-force violation count as a 1 ms certificate for grippers. The mixed lift uses its own native per-step contact envelope.

## Reproduction

Start from the project root in the [same environment as the previous trial](../pmi-response/method.md#reproduction). The optional compiler build uses C++17, Eigen and the platform's shared library loader. Use a fresh destination. The tests use 1 ms MuJoCo steps, 10 ms updates and a 30 ms disturbance filter. The generated robot models use the prior development compiler wrapper. The native math kernels use optimization enabled. The commands below also regenerate the four earlier Knot controls for the force windows. Do not silently discard nonzero physical outcomes.

~~~bash
set -eu
export PYTHONPATH="$PWD/src:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=$(mktemp -d)
base=docs/validation/pmi-target/panda
printf '#!/bin/sh\nexec cc "$@" -O0\n' > "$root/cc-model"
chmod +x "$root/cc-model"
export CC="$root/cc-model"
for group in prior control novel; do
    output="$root/$group"
    tasks=(panel)
    solvers=(ipopt ci-ddp-merit)
    direction=(0 0 -1)
    options=(--allocation .01 .03)
    if [[ "$group" != prior ]]; then options+=(--compliant-allocation eigen); fi
    if [[ "$group" == novel ]]; then
        tasks=(panel box assembly)
        solvers=(ipopt)
        direction=(2 -1 -3)
    fi
    for task in "${tasks[@]}"; do
        for mode in on off; do
            mkdir -p "$output/$task/$mode"
            cp -R "$base/$task/$mode/keys" "$output/$task/$mode/"
        done
        for mode in on off; do
            for solver in "${solvers[@]}"; do
                rel="$task/$mode/$solver"
                dir="$output/$rel"
                for src in docs/validation/pmi-continuity docs/validation/pmi-recovery "$base"; do
                    if [[ -d "$src/$rel/final" ]]; then break; fi
                done
                mkdir -p "$dir"
                cp -R "$src/$rel/final" "$dir/"
                python tools/recover_source_transfer.py "$output" "$task" "$mode" "$solver" \
                    --replay-only --dwell-direction "${direction[@]}" "${options[@]}" || test -f "$dir/rollout/audit.json"
                python tools/measure_pmi_pulse.py "$dir/rollout" "$dir/contact.json" --contact-gaps
                python tools/measure_point_loads.py "$dir/rollout" "$dir/point-loads.json" --csv "$dir/forces.csv"
            done
        done
    done
done
for mode in on off; do
    for variant in original eigen; do
        python tools/benchmark_lift_allocation.py "$root/lift" "$mode" --run "$variant"
    done
    python tools/benchmark_lift_allocation.py "$root/lift" "$mode"
done
report="$root/report"
python tools/summarize_support.py "$root" "$root/prior" "$report"
python tools/plot_support.py "$report"
python tools/benchmark_allocation_kernel.py "$root/control/panel/off/ipopt/rollout" "$report/kernel.json"
python tools/benchmark_support_loop.py "$root/control" "$report/loop.json"
CT_TEST_EIGEN=1 python -m pytest -q tests/test_compliant_allocation*.py
~~~

For a NumPy replay use `--compliant-allocation numpy` in a separate tree. The legacy Knot profile remains accessible by omitting that switch and retaining `--allocation .01 .03`. Default scenario files are unchanged. The archived JSONs link the plan and raw trace hashes. Full solver logs, native traces and model builds can be retained in the local output tree.
