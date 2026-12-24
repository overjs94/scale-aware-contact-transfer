# Joint effort and wrench robustness in a three-arm handover

[Results](README.md) · [Protocol](protocol.json) · [Runner and independent scoring](../../../tools/benchmark_lift_margin.py) · [Previous handover](../pmi-integrated/README.md)

## Reproduction

Use the [mixed-arm setup](../pmi-integrated/protocol.md) with the corresponding collision meshes. Run from the repository root with separate output directories. The archived source is a synthetic set of contracted contacts. The 65 mm spherical tips, gripper, panel, contact properties and inner servo gains stay fixed. The wheels remain driven and the base and panel each have a free joint. MuJoCo uses its native implicitfast integrator at 1 ms. Centered PMI is used in the planner. Wheel-driven travel begins after this eight-second window.

~~~bash
export PYTHONPATH="$PWD/src:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=$(mktemp -d)
python tools/benchmark_lift_margin.py --output "$root" --workers 4
python tools/benchmark_lift_margin.py --output "$root" --stage audit
~~~

The individual stages are `control`, `plan`, `ablation` and `audit`. The archive contains plans, per-run reports and hashes of the original execution traces. Repeating the physical audit requires regenerating the traces. Absolute CPU times and bitwise matching across machines are not expected. The reference validation used MuJoCo 4.0.0. Use the same numerical libraries for comparisons.

For a single plan and replay, the controller is opt-in. The two configuration keys below affect the planner. The guard and time constant affect execution.

~~~bash
python - "$root" <<'PY'
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
study = json.loads(Path('docs/validation/pmi-margin/protocol.json').read_text())
(root/'guard.json').write_text(json.dumps(study['control']['guard']))
cfg = json.loads(Path('configs/transfer-lift-reserve.json').read_text())
cfg.update(source_robustness=True, cito_small_barrier=True)
(root/'lift.json').write_text(json.dumps(cfg))
PY
python tools/run_sequence.py --task mix --backend ipopt --shared-tool --strict-pmi \
  --lift-config "$root/lift.json" --mode material --servo-guard "$root/guard.json" \
  --admittance-time-constant-s 0.2 --output "$root/single"
~~~

## Position reference and force feedback

Both comparisons use the same [position controller](../../../src/contact_transfer/mobile_panel.py) with inverse dynamics and planned reaction feedforward. Let $f_i$ be the measured object-on-tool force in world axes and $f_i^d$ the interpolated reaction. During planned support the last loaded value is held from the last cell center until the release boundary. This prevents interpolation toward the first unloaded value from removing support early. At the boundary the departing tip returns to the planned release reference, and its force feedback ends.

For the external support, $n$ is the outward panel normal in world axes. The panel has a constant nominal orientation during this lift. The admittance reference is

$$
f^a = n\max(8\,\mathrm N,n^\top f^d).
$$

Thus the external support regulates normal load and yields to tangential forces. The moving robot's point tool uses $f^a=f^d$. The 8 N value is a controller reference floor selected in pilot simulations. It does not replace the planner's 2 N maintenance bound or set a minimum measured force. The gripper, measured contacts and reference positions of the panel are never attached by equality.

With $h=0.001$ s, $T=0.2$ s, $c=0.003$ m/(N·s) and $P$ the projection onto a 6 mm ball, the implementation first applies the previous admittance and then the extra bounded correction

$$
x'=P\left(\frac{x_k+h c(f-f^d)}{1+h/T}\right),\qquad
x_{k+1}=P\left(x'+\frac{h c(f^d-f^a)}{1+h/T}\right).
$$

Force errors are gated off during the first 0.6 s and for the departing tool from 6 s. The Jacobian correction is $J_p^\top(J_pJ_p^\top+0.02^2 I)^{-1}x_{k+1}$. The nominal inverse dynamics feedforward still uses $f^d$. See [lift control](../../../src/contact_transfer/transfer_lift.py).

## Effort-aware reference update

The [servo reference update](../../../src/contact_transfer/servo_reserve.py) reads a direct unit-gear MuJoCo position servo's actual gain, damping and effort bounds. It applies only to the position channels. The wheel motors pass through. For each scalar servo let $r_k$ include the position, feedforward and admittance terms. A state $b_k$ retains previous reference corrections. Compute the instantaneous torque requested before the smooth reduction

$$
u_k=r_k+b_k,\quad
\hat\tau_k=k_p(u_k-q_k)-k_d\dot q_k,\quad
s=|\hat\tau_k|/L.
$$

Here $L$ is the magnitude of the corresponding signed actuator limit. With $a=0.90$ and $b=0.98$,

$$
g(s)=\begin{cases}
s & s\le a,\\
a+(b-a)\tanh((s-a)/(b-a)) & s>a .
\end{cases}
$$

The sent position $r_k^+$ and the correction state use

$$
\begin{aligned}
r_k^+ &= \Pi_{[r_{\min},r_{\max}]}\left(u_k+
\frac{\operatorname{sign}(\hat\tau_k)Lg(s)-\hat\tau_k}{k_p}\right),\\
b_{k+1} &= (1-h/T_r)b_k+(h/T_b)(r_k^+-u_k).
\end{aligned}
$$

$T_b=4$ ms, $T_r=1$ s and $b_0=0$. If the position limit makes the effort reserve infeasible, execution raises an error. This leaves the URDF effort limits and the actuator's physical saturation mechanism unchanged. The reference calculation is active even when no saturation occurs. The pre-reduction demand can exceed the URDF limit. The 1 ms simulation step is not a wall-clock control latency claim.

## Paired comparison

1. **Controller check.** Reload the previous two optimized plans. Match each plan ID, compiled model and initial state against the preceding 0.2 s experiment. The five conditions are nominal, world Y panel offsets of ±1 mm at reset and world Y pulses of ±3.03918 N from 3.75 to 4.25 s. Each perturbation is a separate execution. Controller development included the negative Y condition.
2. **Source refinement ablation.** Plan separately for each treatment and solver. The source geometry cost, contact patches, trust radius, nominal mass, friction and unilateral point model stay fixed. Let $C=1000\sum_i\|p_i-p_i^0\|^2$, and let $A_i(p_i)$ be the map from a reaction to the common object wrench. With the Sec. III-B margin enabled, solve

$$
\begin{aligned}
\min_{p,\rho,\{f_i^s\}}\quad & C-\rho \\
\text{subject to}\quad & \rho\ge0,\quad f_i^s\in\mathcal F_i,\\
&\sum_i A_i(p_i) f_i^s = w_0+\rho EDs,
\quad s\in\{-1,1\}^6 .
\end{aligned}
$$

With the margin disabled minimize $C$ under the same geometry and force bounds and a single nominal equilibrium. The independent fixed-geometry SOCP measures the resulting margin for both treatments, even when no margin was optimized. This is a source refinement ablation. The target contact types stay fixed at G/P/P and the target trajectory objective has no added margin term.

Only geometry transfers at scale 4. The resulting robot initial joint angles and contact points may differ across treatments. The initial free-body poses, model and perturbation remain identical. Each target plan solves a stationary interval, a fixed-contact lift and a restricted CITO release. The final KKT tolerance remains $10^{-6}$ with 240 iterations per interval. The [small initial barrier](../../../src/contact_transfer/strict_pmi.py) applies to IPOPT's unresolved contact interval for both treatments. It sets the initial barrier to $10^{-9}$, bound and slack pushes and fractions to $10^{-10}$, zero bound relaxation and no automatic NLP scaling. Both methods retain the [centered PMI work and contact checks](../pmi-integrated/protocol.md).

3. **Disturbance test.** After solving, [Clarabel checks](../../../tools/benchmark_pmi_handover.py) all 64 vertices at each of the eight loaded target cell midpoints for each of the four plans. Each vertex can redistribute reactions independently. The frozen dynamics, friction, grip and torque bounds are those of the same planning model. This is a capacity estimate under frozen motion. It is not a closed-loop guarantee. For each world force axis $j$ use the common bound $L_j=\min_{m,k}\rho_{m,k}D_{j+3,j+3}$, where $m$ ranges over all four method and treatment pairs. Apply one force per execution at the panel origin with zero moment

$$
F(t)=\pm0.75 L_j e_j\sin^2\left(\pi(t-4.0)/0.5\right)
\quad\text{for }4.0\le t\le4.5\text{ s}.
$$

The six signed axis cases per plan share that schedule. Each plan also has one unforced baseline. The directions, times and fraction were fixed before running this comparison.

## Scoring

The original [tracking, release, contact and measured wrench tests](../../../tools/replay_lift.py) apply. They include both gripper pads, each spherical tool, position under 15 mm, angular error under 0.08 rad, loaded and carried retention above 95%, tilt, penetration and final external-tool release. The original numerical allowances of 0.1 N and 0.01 N·m on measured wrench violations are unchanged. The position channels log MuJoCo actuator force after each step. The two direct-drive wheel channels log the applied torque command, with unit gear and gain, zero bias and verified control and force limits. The additional gate rejects even one actuator sample within $10^{-7}$ of the URDF effort magnitude or beyond it, including initialization. A separate continuous-contact score requires **zero** missing samples for all four required contacts over [2,6) s, then both pads and the retained point from 6 s through the final state at 8 s. A detected contact must have a force norm of at least 0.001 N. An intended release is excluded. One sample gap fails the continuous test. Samples do not prove continuous-time contact between steps.

The archived [contact timing breakdown](windows.json) is a diagnostic added after observing intermittent gaps on the unforced nominal-only plans. It counts each 1 ms sample with at least one missing required contact once, even if multiple contacts are absent. It reports [2,4), [4,4.5), [4.5,6) and [6,8] s. This subdivision does not change either success rule. To regenerate and compare the pose histories through pulse onset, run

~~~bash
python tools/lift_contact_windows.py --output "$root"
~~~

## Development records and limitations

The controller development set used the previous IPOPT plan, predominantly under the −Y pulse. The [pilot log](pilots.json) retains selected alternatives. The IDs s95, s97 and p95 tested smooth 95%, smooth 97% and hard 95% effort budgeting. The e95 trial also redistributed normal preload. The t5 and zt4 probes raised tangential admittance gain and failed the measured gripper moment test. The keep7 and keep8 probes used 7 and 8 N outer-loop floors with zero tangential force target. The direct8 variant retained the tangential target. The b2 trial used slower back-calculation. These probes guided the controller choice and are excluded from the comparison totals. The failed original IPOPT release and an exploratory barrier solve appear in the same file. The final protocol is independent of these pilot scripts.

[Controller figure data](controller.npz) are from the previous −Y IPOPT plan, before the new ablation. The three prefixes prior, static and guarded correspond to the previous controller, the new reference governor without memory, and the governor with back-calculation. Elbow samples cover [0,8) s, external normal samples cover [2,6) s and gripper moment samples cover [2,8] s. [Trial identities](controller.json) include the raw archive digests. The previous experiment included the same negative-Y load. The six axis pulses use new amplitudes and timing. There is one deterministic realization per condition and no independent draw of physical properties. The two optimizers solve the same tasks and should not be treated as independent statistical replicates.

## Follow-up after inspecting the positive Y pulse

The [second paired comparison](floor10/summary.json) changes only the support admittance reference floor to 10 N. After the initial 3 ms contact loss, we ran the two affected positive-Y trials with the higher reference. We retained both runs, then applied exactly that change to the other 26 combinations. The new comparison includes both source treatments and all unforced baselines. The 8 N comparison remains separate. Both use the original URDF effort limits. Reproduce on the same four optimized trajectories after the main commands.

~~~bash
python tools/benchmark_lift_margin.py --output "$root" --stage ablation --followup-floor-N 10 --workers 4
python tools/benchmark_lift_margin.py --output "$root" --stage audit --followup-floor-N 10
python tools/lift_contact_windows.py --output "$root/floor10"
~~~

The follow-up audit compares the compiled model, initial state and plan identities for every pair. The two window audits compare joint and free-body poses with the unforced baseline up to pulse onset. The [second CSV](floor10/outcomes.csv) and [time windows](floor10/windows.json) use the same conventions as the first comparison. This analysis is exploratory. Preload selection and evaluation share the same task and disturbance directions.

## Reading the execution tables

The [per-run CSV](outcomes.csv) also reports a sensitivity check on the gripper moment alone. The `moment_1Nm_passed` column requires a passing execution and a maximum absolute measured gripper moment component of at most 1 N·m. All other gates stay fixed. This extra check was added after seeing two different numerical decisions close to the original threshold. The original outcome remains in `execution_passed`. The `continuous_passed` column applies contact continuity to the original execution gate. The no-force row in each group provides the same timing windows without an applied load.

## Geometric separation of the external support

The [gap diagnostic](../../../tools/lift_support_gap.py) uses recorded joint positions and free-body poses over the loaded interval. It calls MuJoCo forward kinematics without stepping the simulation. Use the panel box frame, the sphere center $c$, panel half extents $b$ and tip radius $r$ from the actual model. Write $u=|c|-b$. The signed distance is

$$
d=\left\|\max(u,0)\right\|_2+\min(\max_i u_i,0)-r.
$$

A positive distance indicates separation. A nonpositive distance can still have insufficient force. The script checks every available sphere–panel contact distance against the logged MuJoCo value to within $10^{-9}$ m. It computes distances even on ticks without a contact record. The reconstruction uses the same geometry as the simulation. It provides a diagnostic for the load criterion and does not change any success rule. See the [8 N](gaps.json) and [10 N](floor10/gaps.json) records.

~~~bash
python tools/lift_support_gap.py --output "$root"
python tools/lift_support_gap.py --output "$root/floor10"
~~~
