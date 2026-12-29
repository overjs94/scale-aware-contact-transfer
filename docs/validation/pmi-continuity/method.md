# Reproducing the PMI checks

[Results](README.md) · [Earlier recovery method](../pmi-recovery/method.md) · [Source and target protocol](../pmi-target/method.md)

## What changed

The [restoration code](../../../src/contact_transfer/pmi_restore.py) optionally changes IPOPT initialization, multiplier steps and MUMPS factorization settings for a failed motion. This preserves the original cost and bounds. The per-attempt iteration budget remains 240 with up to 10 steps reserved for restoring the arm and 230 for the solver. The IPOPT CPU limit is 420 s. The strict first-order test on the unscaled model uses the four residuals below, with signed bound multipliers $y$, lower bounds $l$, upper bounds $u$ and $g(x)$ including equality rows.

$$
r_p=\max\{0,\max_i(l_i-g_i),\max_i(g_i-u_i)\},\qquad
r_d=\|\nabla f+J_g^\top y\|_\infty.
$$

For non-equality rows, $r_s$ measures positive multipliers on missing upper bounds and negative multipliers on missing lower bounds. With $y^+=\max(y,0)$ and $y^-=\max(-y,0)$, take the maximum of $|y_i^+(u_i-g_i)|$ and $|y_i^-(g_i-l_i)|$ over finite, non-equality sides for $r_c$. The maximum of all four residuals must be at most $10^{-6}$. Strict termination and separate physical checks are still required. The unrelaxed contact threshold is $2\times10^{-6}$ and the independent dynamics threshold is $2\times10^{-5}$. This is a local numerical test on the discretization.

The regularized profile uses monotone initialization with $\mu_0=10^{-11}$, initial bound multiplier $10^{-3}$, zero constraint multiplier initialization, slack push $10^{-8}$ and fraction 0.1. The dual step minimizes dual infeasibility. The Jacobian regularization value, minimum Hessian perturbation and MUMPS pivot tolerance are $10^{-4}$, $10^{-7}$ and $10^{-4}$. These are numerical options. No penalty was added to the motion cost.

[Exploratory OFF solves](diagnostics/off-exploration.json) include repeated instrumentation, a fitted dual start, two configurations rejected at solver setup and the selected repeat. The fitted start solves a damped least-squares stationarity problem on row-normalized equalities. The pilot used manual options after the same restoration. The [integrated result](assembly/off/ipopt/final/planning.json) stores the profile name and the [pilot](diagnostics/off-pilot.json) uses its original metadata. Their [arrays](diagnostics/off-pilot.npz) agree exactly except for metadata. The 13 diagnostic records total 1458.70 CPU s, including the accepted repeat. This is a development cost and overlaps the reported execution path. Timers include instrumentation, derivative construction and independent checks as recorded by the benchmark. Wall times include concurrent workloads.

## Point reaction control

For the [measured wrench](../../../src/contact_transfer/paper_execution.py), first transport the previous moment to the current origin. In angular-first order, add $(p_{k-1}-p_k)\times \bar f_{k-1}$ to the moment. For sample duration $h$, filter the transported wrench $\bar w^-_k$ using

$$
\bar w_k=\bar w^-_k+\frac{h}{\tau+h}(w_k-\bar w^-_k),\qquad
e_k=S_f H_k(\bar w_k-w_k^d).
$$

Here $H_k$ denotes the frame transforms into the force coordinates, with the same reaction convention as the [servo](../../../src/contact_transfer/hybrid_control.py). The midpoint force feedback uses

$$
I_{k+1}=\operatorname{clip}(I_k+h e_k),\qquad
u_{PI}=K_p e_k+\tfrac12 K_i(I_k+I_{k+1}).
$$

The paired change is $(\tau,K_p)=(10\,\mathrm{ms},0.25)$ to $(2\,\mathrm{ms},2)$. The filter coefficient changes from $1/11$ to $1/3$ at 1 ms. Only P selects the normal channel. Gripper sensing retains the 10 ms filter. Integral gain 1, normal damping 160, torque limits, contact parameters, model and motion are unchanged. MuJoCo advances the scene. The Eigen PMI kernel predicts arm torque. No simulated step rate establishes a real-time deadline.

A loaded contact requires a holding phase and attachment in the reference schedule. A P sample also needs planned normal force above 0.1 N. Presence requires a matching raw MuJoCo contact pair with force norm above 0.001 N. A miss counts one tool for one 1 ms sample. Simultaneous misses count separately. Windows are half-open. The retention gate tolerates short interruptions. The geometric holding fraction, including unloading, is a different measurement. No simulated object is attached to a tool.

## Disturbance response

The [dwell benchmark](../../../tools/benchmark_dwell_response.py) verifies every interval and its endpoint hash, then starts a fresh controller and MuJoCo state for each trial. Every condition uses the primary controller. In each task the ON and OFF plans use the same target radius $r=\min(\rho_{0,\mathrm{ON}},\rho_{0,\mathrm{OFF}})$. For each free root $b$, first-key orientation $R_b$, fixed weight $a_b$, force scales $D_f$ and local direction $d$, the perturbation is

$$
F_b(t)=a_b R_b D_f\frac{d}{\|d\|_2}\frac{r}{2}
\sin^2\!\left(\pi\frac{t-2.75}{0.50}\right)
$$

on the 0.50 s pulse and zero elsewhere. It acts at the root origin with zero added couple. Axes are local to the first key, then held fixed in world coordinates. The normalized force has 1-norm at most $\sqrt{3}/2$ times $r$, inside the axial vertex hull in these three force coordinates. This does not certify a moving configuration or simultaneous arbitrary external moments.

For a zero-pulse run $0$ and a forced run $d$ of the same plan, compare simultaneous poses

$$
D_p(t)=\|p_d(t)-p_0(t)\|_2,\qquad D_R(t)=\|\log(R_0(t)^\top R_d(t))^\vee\|_2.
$$

Report peak and endpoint over the pulse and the following 0.50 s separately. Samples of object pose and joint position match through onset, and commanded torque matches before onset. Contact counts include the pulse and recovery. These short tests measure the initial loaded dwell only. The [mixed-arm comparison](../../../tools/measure_lift_response.py) applies the same pose metric to the earlier lift trials at their own pulse times and amplitudes, after matching all trace hashes. It uses a separate experiment.

## Commands

Run from the repository root with Eigen, a C++17 compiler and the project dependencies from the earlier study. Use a fresh output directory. The compiler wrapper affects generated model code only.

~~~bash
export PYTHONPATH="$PWD/src:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=$(mktemp -d)
printf '#!/bin/sh\nexec cc "$@" -O0\n' > "$root/cc-model"
chmod +x "$root/cc-model"
export CC="$root/cc-model"
base=docs/validation/pmi-target/panda
report=docs/validation/pmi-continuity
for task in panel box assembly; do
    for mode in on off; do
        mkdir -p "$root/$task/$mode"
        cp -R "$base/$task/$mode/keys" "$root/$task/$mode/"
    done
done
python tools/benchmark_source_transfer.py plan "$root" assembly off ipopt
python tools/recover_source_transfer.py "$root" assembly off ipopt --caps 60 --restore 5 --barrier regularized --execute
~~~

The last command expects the original batch outcome with failures on 4 and 5. It retains the accepted intervals, uses the previous 60-step predictor budget for 4 and restores 5. To replay archived plans without replanning, use a new root with both key sets as above. For the primary assembly run copy its final folder and omit the point override.

~~~bash
for mode in on off; do
    for solver in ci-ddp-merit ipopt; do
        dir="panel/$mode/$solver"
        src="$base/$dir"
        if [ -d "docs/validation/pmi-recovery/$dir/final" ]; then src="docs/validation/pmi-recovery/$dir"; fi
        mkdir -p "$root/$dir"
        cp -R "$src/final" "$root/$dir/"
        python tools/recover_source_transfer.py "$root" panel "$mode" "$solver" --replay-only --point-control .002 2
        python tools/measure_pmi_pulse.py "$root/$dir/rollout" "$root/$dir/contact.json" --contact-gaps
    done
done
for task in panel box assembly; do
    for mode in on off; do
        dir="$task/$mode/ipopt/final"
        for src in "$report" docs/validation/pmi-recovery "$base"; do
            if [ -f "$src/$dir/planning.json" ]; then break; fi
        done
        python tools/benchmark_dwell_response.py "$base" "$task" "$mode" "$src/$dir" "$root/$task-$mode.json"
    done
done
python -m pytest -q tests/test_pmi_continuity*.py
~~~

The mixed-arm analysis requires the original 16 native traces and their matching reports. Regenerated traces may have different hashes. Use the summaries generated with those traces as described in the [target protocol](../pmi-target/method.md).

~~~bash
python tools/measure_lift_response.py outputs/target outputs/target-checked outputs/paired-lift.json
~~~

The repository contains planning arrays, audit summaries, trace hashes and measured responses. It omits the large MuJoCo native traces.

For the additional panel dwell study, repeat the two panel commands above with a different output filename and append `--point-control .002 2`. Each condition gets its own no-pulse control. It uses the same disturbance definition and timing as the primary dwell study.

The exploratory full-length negative-Z check was selected after the dwell sweep. In a separate fresh output tree with both sets of panel keys and the corresponding final IPOPT plans, run the following commands for each mode. The replay command returns a nonzero exit code for a failed physical trial. Capture the result and audit before deciding whether the trial is available for scoring.

~~~bash
python tools/recover_source_transfer.py "$root" panel "$mode" ipopt --replay-only --point-control .002 2 --dwell-direction 0 0 -1
dir="$root/panel/$mode/ipopt"
python tools/measure_pmi_pulse.py "$dir/rollout" "$dir/contact.json" --contact-gaps
~~~

[Plotting utility](../../../tools/plot_panel_response.py) requires Matplotlib, NumPy and SciPy. With the published CSV, omit the traces option. With local native traces use a report directory containing their matching audit summaries. Translation and rotation in the figure are measured from the pose at 2.75 s. The table of paired responses uses a synchronized no-pulse reference.

~~~bash
python tools/plot_panel_response.py "$report/panel-minus-z"
~~~
