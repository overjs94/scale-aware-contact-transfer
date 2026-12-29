# Contact continuity and matched disturbances

[Results](README.md) · [Earlier allocation objective](../pmi-handoff/method.md) · [Screen](design.json) · [Follow-up intensities](refine.json)

## What is held constant

The independent variable is the Sec. III-B **source** robustness objective. Both conditions still have target feasibility checks. The four complete plans use the same three Panda models, 65 mm point tools, contact modes, controller gains and 1 ms MuJoCo implicitfast integration. For each arm, PMI is the predictive torque controller using the principal mass root. Both recorded trajectory methods use the original certified intervals. No offline optimizer, solver tolerance, simulated joint limit or contact material was changed here. The starting robot configurations and anchors can differ between the two realizations. Equality of the initial object pose and disturbance basis is checked.

The new work consists of controller computation, a support response and measured physical comparisons. No object poses are prescribed after reset. The ground-truth perturbation schedule belongs to the simulator, outside the controller.

## Computation and timing

The [robot adapter](../../../src/contact_transfer/robot.py) caches URDF joint indexing, including the layout for continuous coordinates and locked or mimicked joints. The fast scatter applies only to unit selections with no offset. The motion grid is constructed with the episode. Time-varying quantities are recomputed. World-aligned Jacobians do not need a second pose calculation. The [observer](../../../src/contact_transfer/full_execution.py) caches geom and joint indices per model. It reuses each link's origin transform and world-aligned Jacobian only within the current sample. A contact at displacement $r$ from the frame origin uses

$$
J_p = \begin{bmatrix} J_\omega \\ J_v - [r]_\times J_\omega \end{bmatrix},
\qquad Q_c=J_p^T\begin{bmatrix}m_p\\f\end{bmatrix}.
$$

Both sides of internal contacts are retained. A tool transform can be reused once for a command with identical measured joint state. The servo reuses contiguous argument buffers. [C++/Eigen](../../../src/contact_transfer/pmi_servo.cpp) scratch matrices are thread-local, resized and overwritten for each arm. There is no cross-sample reuse of inertia, controller solutions or observed reactions.

The [timing probe](../../../tools/benchmark_support_loop.py) requires an exact match to the original first 3.75 s for the OFF IPOPT panel under the local negative Z pulse. It measures synchronous reference, observer and command callbacks over 1,750 cycles. The 175 cycles with allocation include the conic solver. MuJoCo integration, external logging and compilation are outside the timer. This benchmark isolates the computation changes with the optional separating-speed correction disabled. It does not qualify a hardware loop.

## One-sided separating-speed response

[Implementation](../../../src/contact_transfer/separation.py) · [Matched replay](../../../tools/replay_separation.py)

A pilot used the previous OFF IPOPT handoff. In its 21.70–22.30 s window, the original edge tip lost four loaded samples. Changing absolute normal damping to 320, 640 or 1,000 N·s/m at support left 3, 2 or 1 missing samples. Adding a one-sided relative-speed term with gains 500, 1,500 and 3,000 N·s/m left 1, 0 and 0. We selected the smaller gain with no missed samples. This pilot informed the gain. That OFF case is a development case.

The added term is disabled by default. The experiment uses $d_s=1500$ N·s/m. The first constraint row of each active elliptic MuJoCo contact gives the scalar normal separation speed. For point tool $i$ let $v_i^+$ be the maximum positive speed over authorized tool–object contacts, zero if none. Let $n_i$ be the normal component of its current reaction reference. If the corresponding free root has a measured external support resultant above 0.1 N, and $n_i>0.1$ N, use

$$
\Delta n_i=\min\!\left(d_s v_i^+,\ 0.1\bar n_i,\ [\bar n_i-n_i]_+\right),\qquad
w_i^{\rm ref}=w_i^{\rm alloc}+e_6\Delta n_i .
$$

Otherwise the increment is zero. The input is object-on-tool in angular-first contact coordinates. The low-level controller applies feedforward with the opposite sign. The correction resists opening while the pair remains in contact. It cannot attach a separated tool. It does not change the stored SOCP witness. For fixed tangential force the additional compressive component preserves the Coulomb inequality. It is a servo adjustment after allocation, so the original balance and torque certificate do not automatically cover the final command. We check actual torque, point forces, contact presence and tracking separately. No closed-loop passivity proof follows from this rule.

The full handoff audit verifies identical initial traces up to the first correction, model digests and world pulse. The stricter continuity check counts each tool on every required 1 ms step. A point is required during attached holding with planned normal load above 0.1 N. Presence requires native force magnitude above 0.001 N. The original contact criterion remains at 99% per tool. Both outcomes are published.

## Finite grippers at every native step

The [auditor](../../../tools/measure_gripper_loads.py) reads the raw OFF and ON executions from the previous free hinged box and two-body assembly runs. It checks every recorded finger normal force against the two pad sensors and the hardware model. Controller samples cover intervals, while the contact trace includes a final observation. We store both the loaded interval count and a separate terminal flag. A held terminal observation receives the same wrench test. During planned attached holding after preparation plus 0.1 s, it also shifts every world contact wrench to the moving contracted interface point $p$ using the measured pose and rotates into the contact basis $R$.

$$
w=\sum_j s_j
\begin{bmatrix}
 R^T(m_j+(p_j-p)\times f_j) \\
 R^Tf_j
\end{bmatrix}.
$$

Here $s_j=+1$ for the tool as the second geom and $-1$ otherwise. A Clarabel SOCP at each step checks for a feasible decomposition into four sites per opposing patch, subject to individual friction cones and coupled per-finger bounds. Only the constant problem structure is reused. Each returned witness is independently evaluated at the original tolerance of $10^{-7}$. A failed or inaccurate witness triggers the existing boundary verifier at that same tolerance. Subsample counts and failures must match the previous 50 ms assessment. This verifies feasibility of the measured net wrench and actual pad normal loads. It does not recover the unique physical pressure distribution.

## Common static margin

The panel has the strongest relative increase among the three archived first-key target radii. We selected this task for the paired disturbance study. For the first stationary key with no jig support and the three measured contact locations, [screen_margin.py](../../../tools/screen_margin.py) checks all 64 signed vertices $u\in\{-1,1\}^6$ independently. It maximizes the scalar multiplier of each ray under the same equilibrium, friction, normal force and gravity-compensated actuator limits. The target radius used for testing is the smaller saved first-key radius $\rho_c=\min(\rho_{\rm on},\rho_{\rm off})$. The disturbance set is the **box** certified by the vertex constraints. Its scales are $D=\mathrm{diag}(0.15,0.15,0.15,1,1,1)$ for moment then force. A box corner is outside the Euclidean ball of the same radius.

For the same initial object orientation $R_0$, choose a fraction $\alpha$ and direction $u$ and apply a world wrench at the object origin.

$$
w_W(t)=\operatorname{diag}(R_0,R_0)\,\alpha\rho_c D u\,
\sin^2\!\left(\frac{\pi(t-t_0)}{T}\right),\qquad t_0\le t\le t_0+T .
$$

It is zero elsewhere. We compare the full recorded pulses across ON/OFF. At the measured orientation $R(t)$, every sample must also satisfy

$$
\eta(t)=\frac{\|D^{-1}(\operatorname{diag}(R^T,R^T)w_W(t)+
[r_{\rm com}\times R^T\Delta m g\,;\ R^T\Delta m g])\|_\infty}{\rho_c}\le 1 .
$$

The second term accounts for the changed weight in the mass tests. The simulator scales mass and inertia together. A weight check does not certify the changed inertial dynamics. No static radius guarantees recovery during motion, changes in actual contact geometry or actuator transients.

[The initial protocol](design.json) uses the four lowest OFF directional capacities and their opposites, six force axes, and five additional tests per weak direction. Nominal pulses start at 2.75 s and last 0.5 s. The slow and short pulses start at 2.4 and 2.9 s and last 1.0 and 0.2 s. All three peak together at 3.0 s. Start and duration therefore vary together. The mass tests use ±2% mass and a 70% pulse to leave room for the weight change. The follow-up sweep was chosen **after** observing corner 15. It is exploratory. The CI-DDP plans share initial targets with IPOPT. They are a transfer check, not independent statistical replicates.

[Each run](../../../tools/benchmark_margin_pairs.py) starts at rest and ends at 3.9 s inside the first stationary interval. A no-pulse control at the same mass must match the prefix exactly. Absolute errors are evaluated against the common key from 2.10 s. Response errors use the synchronous unforced trajectory from pulse onset. The dwell criterion requires absolute position at most 8 mm, angle at most 0.06 rad, at least 99% retention for each required tool over 1,800 samples, zero torque saturation and no native point-force violations at tolerance $2\times10^{-5}$. Full task acceptance uses the original whole-sequence assessment with a different retention denominator. We report the stricter zero-gap outcome separately.

## Reproduction

Use the repository root and the same conic and simulation environment as the [handoff study](../pmi-handoff/method.md#reproduction). The variable `root` below is the output of that protocol with its `control` and `novel` raw traces. The small JSON archive alone does not contain the 1 ms sensor streams. Use the compiler settings in that protocol. We used one BLAS thread, C++17 with Eigen optimization enabled and compiled generated C dynamics at `-O0` for both timing runs. Compilation is excluded. Absolute times depend on the machine. Avoid other compute jobs during timing.

~~~bash
set -eu
export PYTHONPATH="$PWD/tools:$PWD/src"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
: "${root:?set root to the reproduced pmi-handoff tree}"
out=$(mktemp -d)
mkdir -p "$out/before"
git archive 17fe336 src/contact_transfer | tar -x -C "$out/before"
PYTHONPATH="$PWD/tools:$out/before/src" python tools/benchmark_support_loop.py "$root/control" "$out/baseline.json"
python tools/benchmark_support_loop.py "$root/control" "$out/final-loop.json"
for mode in on off; do
    for method in ipopt ci-ddp-merit; do
        python tools/replay_separation.py "$root/control" "$mode" "$method" "$out/panel/$mode/$method"
    done
    for task in box assembly; do
        python tools/measure_gripper_loads.py "$root/novel/$task/$mode/ipopt/rollout" "$out/$task-$mode.json"
    done
done
python tools/screen_margin.py "$root/control" "$out/design.json"
for mode in on off; do
    for worker in 0 1; do
        python tools/benchmark_margin_pairs.py "$root/control" "$out/design.json" "$mode" ipopt \
          "$out/batch/$mode/$worker" --workers 2 --worker "$worker"
    done
done
python tools/refine_margin.py "$out/design.json" "$out/refine.json"
for method in ipopt ci-ddp-merit; do
    for mode in on off; do
        python tools/benchmark_margin_pairs.py "$root/control" "$out/refine.json" "$mode" "$method" \
          "$out/refined/$method/$mode"
        python tools/confirm_margin.py "$root/control" "$out/design.json" corner15 "$mode" "$method" \
          "$out/confirmations/corner15/$method/$mode"
    done
done
python tools/report_envelope.py "$out" "$out/report"
python tools/plot_envelope.py "$out/report"
CT_TEST_EIGEN=1 python -m pytest -q tests/test_separation*.py
~~~

The report verifies the 3,901 poses and 3,900 torque samples in the first 3.9 seconds of the full challenge against the separate dwell trial using SHA-256. It checks all scheduled pulses and the original task and stricter continuity gates, preserving failures. The final pytest command checks the versioned records. Plotting needs Matplotlib.
