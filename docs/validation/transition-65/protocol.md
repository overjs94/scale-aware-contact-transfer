# Reproducing the 65 mm transition and transfer checks

Start with the [three-task archive](../short-tip/README.md) from
[175f01f](https://github.com/overjs94/scale-aware-contact-transfer/commit/175f01fdbd3aa4c21a1dcdc78bf3f0cfca7c00b6).
Use a clean output directory for each trial. Install the optional
`alternative-solvers` extra for QDLDL and follow the
[Aligator build instructions](../../../backends/aligator/README.md) for
`ci-ddp-aligator`. The benchmark worker prints the exit status in its log.
A single transition benchmark always has `planned=false` at the sequence level.
Check the interval's own `passed` flag.

## Restricted transitions

The task supplies contracted groups. The selected P/P/P panel plan and G/P/G
assembly plan supply fixed endpoints and candidate sets. Regenerate the
contact dynamics for the panel approaching the jig (zero-based interval 4)
and for insertion (assembly interval 5). The original box sequence has only
prescribed-mode transitions. Forcing it into this table would change the study.
Both problems use 16 cells, a smooth seed and the motion objective. The panel
has 1,623 original variables and 3,119 constraint rows. Assembly has 2,502 and
4,002 respectively. The stage-structured FATROP lift introduces auxiliary
variables. The counts in the comparison refer to the original transcription.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=outputs/verification65
for method in ci-ddp sparse-kkt ci-ddp-aligator ipopt fatrop-ocp pdip-qdldl
do
  taskset -c 4 python tools/benchmark_sequence.py \
    --task panel --backend "$method" --policy transcribe --indices 4 \
    --budget 300 --output "$root/p1-$method"
done
python tools/audit_restricted_trials.py "$root"/p1-*/ --output "$root/panel.json"
```

Use an available logical core in place of 4 on other hosts. Repeat the first
two methods in reverse order under a new prefix. For assembly, change the task
and interval together. The benchmark records solver time as well as total
interval time including transcription and independent checks. Loading and
validating the archive takes place before the interval timer starts. IPOPT
and the internal barrier solvers use their own CPU budget checks. FATROP uses
its iteration/tolerance settings and an external worker timeout. Budget values
are requests to the respective solvers and have different enforcement scopes.
The first exploratory workers shared heterogeneous CPU resources. They are
useful for finding failures, with substantial timing variability.

For explicit single-transition substitution use the following command. The
default replay path rejects incomplete plans. The substitution mode checks
the source report, candidate grid, optimizer, initialization, endpoints and
independent residuals, and rebuilds the dense reference. The other intervals
come from the revalidated archive. The execution report lists the actual
fresh interval indices. Re-run the audit on completed folders to check
physical model, controller and initial pose identities.

```bash
python tools/replay_sequence.py --input "$root/p1-ipopt" --substitute \
  --output "$root/p1-ipopt/replay"
```

The sparse and proximal directions solve a regularized linear system. With
$A$ the inequality Jacobian, $E$ the equality Jacobian, $s,z>0$ slack and
multipliers, $W=\nabla^2_{xx}L+A^\top\operatorname{diag}(z/s)A$ and $r_d$
the condensed dual defect, the direction satisfies

$$
\begin{bmatrix} W+\delta I & E^\top \\ E & -10^{-10} I\end{bmatrix}
\begin{bmatrix}\Delta x \\ \Delta y\end{bmatrix}
=-\begin{bmatrix}r_d \\ e\end{bmatrix}.
$$

The shift affects the direction only. The solver checks feasibility against
the original constraints. The independent mechanics gate also uses unshifted
equations. Measured restarts preserve the observed state and the already issued
clock exactly. `sparse-kkt` uses SciPy SuperLU. `pdip-qdldl` requests inertia
$(n_x,n_e,0)$ after condensation and increases primal regularization on
factorization or inertia failure. It checks the linear residual and refines
the step. This borrows the [inertia test](https://github.com/thowell/CALIPSO.jl/blob/main/src/solver/inertia.jl)
from [Howell et al.](https://arxiv.org/abs/2205.09255). The Julia CALIPSO
nonlinear solver was not run. `ci-ddp-aligator` uses the C++ ProxDDP Riccati
kernel with the project's barrier iteration. No standalone nonlinear ProxDDP
result is claimed.

## Target realization and discrete selection

```bash
python tools/compare_target_recovery.py \
  --candidate docs/validation/transition-65/targets/GPP_012 --index 2 \
  --profiles base expand spral expand-spral bounds expand-bounds monotone expand-monotone \
  --output "$root/compare"
python tools/compare_target_recovery.py \
  --candidate docs/validation/transition-65/targets/GPP_012 --index 2 --through 8 \
  --profiles retry-monotone --output "$root/chain"
```

The exact input is key 1 of the rejected G/P/P branch. The tool validates
that key against mechanics and scene geometry, rebuilds the source prior
under the archived source profile and optimizes the next coupled posture,
contact and wrench problem. The optional `--target-profile retry-monotone`
in the full planner applies only after IPOPT returns
`Error_In_Step_Computation` in the coupled target solve. One new solve starts
from the same seed with monotone barrier updates and the remaining CPU
budget. The original failure record is retained. A failed attempt never
enters the candidate objective. A valid keyframe still requires acceptable
transitions and physical evaluation before a new sequence can be claimed.

## Matched source refinement ablation

```bash
python tools/run_margin_hold_study.py --output "$root/hold" --no-web --object loaded \
  --case nominal --case common_up1 --case slow_up4
python tools/audit_hold_pairs.py "$root/hold" "$root/holds.json"
python tools/plot_margin_hold.py --input "$root/holds.json" --plot-only "$root/response.png"
```

Plotting requires Matplotlib. These are 16 s MuJoCo trials of a passive 2 kg
loaded platform held by three point contacts. Both conditions retain target
optimization and the same impedance controller with planned reaction
feedforward. Source refinement ON uses the disturbance vertices and margin
objective. OFF keeps nominal equilibrium. The contracted material sites are
transferred by a scale factor of four and fixed during target realization.
There is no fresh moving-trajectory solve in this diagnostic.

The force acts at body point $(0,0.18,0.02)$ m. Upward holds use a 2 s rise,
4 s plateau and 2 s fall beginning at 4 s. At the reference orientation the
angular-first wrench is $w=[p\times F;F]$. The audit checks $EDu=w$ and
$\lVert u\rVert_\infty\leq\min(\rho_{\rm target},\rho_{\rm conic})$,
the scheduled loads, passive bodies, native trace hashes, controller and
model identities. The matched wrench is evaluated at the nominal pose.
The application point moves with the body during execution. The initial
static box gives no guarantee of closed-loop stability. The prespecified
tracking limits are 8 mm and 0.06 rad. The final second is the recovery window.
The audit retains full-resolution metrics and thins only plot samples.

## Mobile and mixed embodiments

```bash
for task in mix rby
do
  for method in ci-ddp ipopt
  do
    python tools/run_sequence.py --task "$task" --backend "$method" --shared-tool \
      --mode material --output "$root/$task-$method" || echo "Review $task/$method"
  done
done
PYTHONPATH=tools python docs/validation/transition-65/handover/audit.py \
  "$root" "$root/handover-comparison.json"
python -c "from contact_transfer.mobile_panel import run_mobile; run_mobile('outputs/verification65/mobile', shared_tool=True)"
python tools/render_recording.py --task mix --trace "$root/mix-ci-ddp/replay/execution.npz" \
  --at 4 --output "$root/still" --cycles-python /path/to/cycles/bin/python
```

The RB5 IPOPT trial returned a nonzero execution status. Preserve its full
output for the paired audit. The script checks each initial pose hash against
its own raw trace. Across methods it compares the actual initial vectors with
absolute tolerance $10^{-14}$ and zero relative tolerance. The largest
difference was $5.06\times10^{-19}$ rad or less. Case and scene identifiers,
arm model hashes, solver seeds, contact structure and controller settings
must agree exactly within each pair.

The optional model replaces the RBY1 left hand at its URDF flange, preserving
the upstream wrist and force/torque sensor. The adapter reads the mounting
orientation from the existing fixed joint. It removes the modeled stock hand
body, its two finger joints and the previous 135 mm tool. The untouched right
hand still carries the pad gripper. Both point tools use the same 65 mm
flange-to-surface transform, 25 mm radius, stem, collision geometry and inertia.
This is a proposed interchangeable tool assembly. Physical mounting and
payload ratings remain unverified. The stock model remains available for old
records. Render with the measured trace and sibling URDFs in the output
directory. The renderer verifies hashes before mapping measured joints.

The 8 s handover uses a fixed-torso reduction in planning and a free mobile
base in MuJoCo. The 4, 8 and 6 cell intervals comprise two prescribed-mode
TOs and one restricted CITO for the departing support. The right gripper and
left point belong to RBY1. The external point belongs to RB5-850E or Panda.
The material profile uses the planner point friction in simulation and
measured-force admittance. The RB5 interface sends positions. URDF effort
limits are simulation constraints. No hardware torque mode or manufacturer
torque rating is inferred. The separate 36 s mobile trajectory uses a
prescribed differential-drive reference with IK and optimized reactions,
followed by native wheel/contact dynamics. It has a different controller
and objective from the three-interval lift.

### Varying point admittance at fixed plans

Run the following after the paired handovers. The default 0.4 s records
come from those runs. These additional executions use the very same NPZ
plans. An execution failure returns a nonzero status. Retain each failure
and its metrics in the comparison.

```bash
for task in mix rby
do
  for method in ci-ddp ipopt
  do
    f="$root/$task-$method"
    for tau in 0.2 0.8
    do
      python tools/replay_lift.py --input "$f" --output "$f/t$tau" \
        --shared-tool --match-point-mu --control admittance \
        --admittance-time-constant-s "$tau" || echo "Review $f/t$tau"
    done
  done
done
PYTHONPATH=tools python docs/validation/transition-65/handover/audit.py \
  "$root" "$root/sensitivity.json" --sensitivity
```

Let $e_f=f_m-f_d$ be the measured minus desired reaction **on the tool**,
in world axes. The point correction is the backward Euler step for
$\dot{\delta x}=0.003 e_f-\delta x/\tau_a$ with a 6 mm norm limit.

$$
\delta x_{k+1}=\Pi_{\lVert x\rVert\leq 0.006}
\left(\frac{\delta x_k+0.003\,h\,e_{f,k}}{1+h/\tau_a}\right).
$$

The same $\tau_a$ applies to both spherical tools for the entire lift.
The force input is disabled during the first 0.6 s and on the external
support after release. Its offset then decays. The mobility coefficient
stays fixed. Changing $\tau_a$ changes both decay time and static compliance
$0.003\tau_a$ m/N. The test therefore cannot isolate bandwidth alone.
The audit checks the original plan, initial pose and compiled model
identifiers, point friction, control mode and measured time constant.
Historical records without a time constant use the previous fixed value
of 0.4 s.
