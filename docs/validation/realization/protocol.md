# Reproducing the 65 mm execution checks

[Results](README.md) · [Earlier transition experiments](../transition-65/protocol.md)

Run from the repository root on a clean checkout. Use the project environment, MuJoCo, the alternative solver dependencies including QDLDL, and the pinned Panda, RBY1 and RB5 collision meshes. Give each command a fresh destination. Keep the source files fixed throughout a study. A changed model, configuration or package fingerprint invalidates an in-progress search.

~~~bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=outputs/realization
mkdir -p "$root"
~~~

## Maintained contact and release

For a point contact $i$ and cell $k$ with duration $h_k>0$, let $P_{n,ik}$ be normal impulse and $\mathcal M_i$ the supplied maintained cells. The planning constraints are

$$
 h_k f_{\min,i}\mathbf{1}_{k\in\mathcal M_i}
 \le P_{n,ik}\le h_k f_{\max,i},\qquad
 \lVert P_{t,ik}\rVert_2\le\mu_i P_{n,ik},\qquad
 |P^G_{\tau,ik}|\le h_k(\bar\tau_i-\Delta_\tau).
$$

The moment inequality is componentwise in the gripper frame. Inactive point cells have zero impulse. Unresolved cells keep unilateral contact and the original complementarity relaxation. A releasing contact may unload completely. Compact dwell blocks split when the active set or maintained force floor changes. The default margins are zero. The [reserve configuration](../../../configs/transfer-lift-reserve.json) uses 2 N and 0.1 N·m on both embodiments. These are engineering choices following a failure on the same task. The two changes are evaluated together. They do not constitute a disturbance certificate.

The external support has a position servo on the RB5 and a torque servo on the Panda. The point admittance time constant is 0.4 s. The physical gripper bounds, material, 1 ms timestep, 95% retention threshold and wrench tests stay fixed. The synthetic source and the 4, 8 and 6 cell grids match the [previous study](../transition-65/README.md). The first two intervals maintain all three tools. The third lets the fixed support depart.

~~~bash
for task in mix rby; do
  for method in ipopt ci-ddp pdip-qdldl; do
    python tools/run_sequence.py --task "$task" --backend "$method" \
      --mode material --shared-tool --lift-config configs/transfer-lift-reserve.json \
      --output "$root/reserve/$task-$method"
  done
done
PYTHONPATH=tools python docs/validation/transition-65/handover/audit.py \
  "$root/reserve" "$root/handovers.json" --extra pdip-qdldl
python tools/repeat_handovers.py --root "$root/reserve" --output "$root/repeat" --rounds 2
python tools/repeat_handovers.py --root "$root/reserve" --output "$root/repeat3" --rounds 2 --methods ipopt ci-ddp pdip-qdldl
~~~

Pin the repeat command to a single available core when comparing CPU time. The two rounds use reversed solver order. Each run builds a fresh problem, checks common seeds and objectives and compares every stored decision array with the executed reference. Only fresh MuJoCo runs count toward physical results.

The QDLDL option solves the sparse symmetric KKT system inside the project's barrier method. The [original inertia check](../transition-65/protocol.md) remains in force. If the merit search fails after reaching primal feasibility, the recovery search uses a common fraction-to-boundary step $\alpha$ for the primal and dual variables. It requires positive slack and multipliers, primal and slack defects within the original tolerance $\epsilon$, stationarity residual reduced by a factor at most $1-0.1\alpha$ and complementarity at most $\max(\epsilon,\lVert s\odot z\rVert_\infty)$. All original stopping and independent execution tests still apply. This is a custom search rule. No other optimizer supplies the missing interval.

## Panel contact selection

~~~bash
python tools/run_full_scenarios.py --tasks panel --variants full \
  --configuration docs/validation/short-tip/plans/panel/full/resolved-task-configuration.json \
  --steps 16 --max-steps 16 --solver-cpu-seconds 600 \
  --selection-search exhaustive --target-profile retry-monotone \
  --interval-backend ci-ddp --output "$root/rerank"
python tools/replay_candidate.py --root "$root/rerank" --task panel \
  --candidate PPP_012 --output "$root/alternative"
~~~

The retry changes the barrier strategy only after a numerical target failure. Use the candidate ledger to distinguish kinematic rejection, numerical failure and complete feasible candidates. The original reranking used a frozen copy of the package from commit [90d481e](https://github.com/overjs94/scale-aware-contact-transfer/tree/90d481ef8930b40794e7bfde27cf44357a6dbff3) while separate development continued. Cache identifiers vary with the package version.

The second command accepts only a unique, fully evaluated assignment in the search report. It checks the stored keyframe and interval costs, endpoint continuity, tool hashes and independent physical gates before building a fresh dense reference. To replay the released data, use `--root docs/validation/realization/rerank`. The alternative is kept separate from the winner and from the compact timing study, which can choose a different force split during stationary intervals.

## Full interval comparison

~~~bash
for task in panel box assembly; do
  python tools/benchmark_sequence.py --task "$task" --policy compact \
    --backend pair --budget 600 --output "$root/matched/$task"
  for method in ipopt ci-ddp; do
    d="$root/matched/$task/$method"
    python tools/replay_sequence.py --input "$d" --output "$d/replay"
  done
done
python tools/report_sequences.py --compact --cases panel box assembly \
  --root "$root/matched" --output "$root/pairs"
~~~

The [65 mm keyframes](../short-tip/plans) fix both endpoints and interfaces. The benchmark alternates solver order by interval and checks the seed, grid and dimensions. It can use prescribed modes for fully resolved contacts and restricted CITO for unresolved cells. A compact stationary interval shares decisions only among mathematically identical cells. No substitution is enabled. The audit reconstructs plan identifiers, verifies the physical model and controller, and checks that every interval was reoptimized. Per-interval CPU includes construction and checks inside the timed block. It excludes archive loading, source and target optimization, rendering and physics. The per-solver budget applies to the solve. Compare times within each task because the workers used different logical CPUs and shared a host.

## Coupled mobile carry

~~~bash
python tools/run_mobile_carry.py --no-point-admittance --output "$root/drive"
python tools/run_mobile_carry.py --seed-only --no-point-admittance --output "$root/seed"
python tools/run_mobile_carry.py --point-admittance --output "$root/feedback"
python tools/audit_mobile_carry.py --seed "$root/seed" --drive "$root/drive" \
  --feedback "$root/feedback" --output "$root/mobile.json"
~~~

The new carry runner enables point admittance by default. The existing mobile baseline API keeps its original defaults. All three runs use the planner's point friction coefficient of 0.8 in MuJoCo. The driving segment spans 8–24 s in a 36 s motion. The panel follows a prescribed reference in the optimizer. The base displacement $x$, torso and arm joints, their velocities and accelerations, two tool reactions and ground loads are simultaneous decisions. Pure rolling gives $q_w=-x/r$ for both wheels with this URDF axis convention. For each generalized coordinate $y$ the cubic segments satisfy

$$
 v_{k+1}=v_k+\tfrac{h}{2}(a_k+a_{k+1}),\qquad
 y_{k+1}=y_k+h v_k+\tfrac{h^2}{6}(2a_k+a_{k+1}).
$$

Control polygons bound joint position and speed between knots. Panel balance and tool pose constraints are imposed at the knots. With $w$ the world-frame wrench on the robot, $G$ the ground reaction map, $f$ the ground loads and $S$ the actuation selector, the robot balance is

$$ M(q)\dot v+b(q,v)-\sum_i J_i^\top w_i-G f=S^\top\tau. $$

The six base rows vanish. The remaining rows give actuator efforts subject to URDF and simulation limits. Two driven wheels have unilateral friction cones and two trailing chassis supports use forward sliding friction. This is a straight corridor model. The [weights](../../../configs/mobile-carry.json) penalize reference deviations, joint velocities, joint and base accelerations, normalized effort, tool loads and ground load deviation. Pinocchio reconstructs the balances separately from the symbolic NLP.

In MuJoCo, the base and panel are free bodies. Wheel commands combine optimized feedforward torques with speed feedback, saturated at the assumed 40 N·m limit. The RBY1 upper body tracks position targets with inverse-dynamics compensation. The initial handover and placement retain the mobile baseline planner. The driving model does not optimize steering, discrete grasp changes, obstacle avoidance or a free panel route. The reported node residuals give no continuous collision certificate.

The optional feedback controller interpolates **nodal** world-frame reactions using $3s^2-2s^3$ within each segment. The 8 s handover experiment instead interpolates cell averages. The carry feedback uses the measured force on each point tool, with no correction during initial closure. With timestep $h$, the position offset and damped inverse update are

$$
 e_{k+1}=\Pi_{\lVert e\rVert\le0.006}
 \left(\frac{e_k+0.003h(f_{\mathrm{meas}}-f_{\mathrm{ref}})}{1+h/0.4}\right),
 \qquad
 q_{\mathrm{cmd}}=q_{\mathrm{ref}}+J_v^\top(J_vJ_v^\top+0.02^2 I)^{-1}e_{k+1}.
$$

At the prescribed release of each point the respective correction and desired force are zeroed. The gripper remains on its original position servo. The controller comparison varies load interpolation and point feedback together. The trace audit requires the same compiled model, initial state and case across all three runs and the same plan identifier for both optimized runs.
