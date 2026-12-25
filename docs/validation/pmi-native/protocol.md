# Generalized-coordinate PMI and its use in the panel benchmark

[Validation results](README.md) · [Linear reference step](../../../src/contact_transfer/mass_root.py) · [Planner](../../../src/contact_transfer/discretization.py) · [Pinocchio checks](../../../src/contact_transfer/full_validation.py) · [Python controller](../../../src/contact_transfer/hybrid_control.py) · [Eigen controller](../../../src/contact_transfer/pmi_servo.cpp)

## Reference equations

Kim et al., [Haptic rendering and interactive simulation using passive midpoint integration](https://doi.org/10.1177/0278364917731821), IJRR (2017), §§4.1 and 4.3, equations (36)–(40) and (47)–(50) in the supplied manuscript. The last equation is the paper's contact complementarity problem. The benchmark retains the framework's own contact constraints and MuJoCo contact solver.

Write $v=\dot q$, $M=M(q)\succ0$, $\dot M=C+C^T$. In (36)–(38), $S=M^{1/2}=S^T\succ0$ is the principal symmetric square root. The velocity and force ports use reciprocal transforms.

$$
T=S^{-1},\quad \xi=Sv,\quad \delta=Tf,\quad
S\dot S+\dot S S=C+C^T,\quad Q=TCT-\dot S T.
$$

Indeed $S(Q+Q^T)S=C+C^T-S\dot S-\dot S S=0$. Kinetic energy is $\xi^T\xi/2$. In the eigenbasis $M=U\operatorname{diag}(d_i^2)U^T$ with $d_i>0$, the $(i,j)$ entry of $U^T\dot S U$ is $(U^T(C+C^T)U)_{ij}/(d_i+d_j)$. This also works at repeated eigenvalues. An LLT factorization used to solve a separate linear system for the posture projector does not define $S$.

For a symmetric joint stiffness $K$, let $h$ be the step size, $\bar q=(q_k+q_{k+1})/2$, $y=(\xi_k+\xi_{k+1})/2$ and $w=T_k y$. Equations (39)–(40) give

$$
\frac{\xi_{k+1}-\xi_k}{h}+Q_k y+T_k K\bar q=T_k(f_k+f_{c,k}),\qquad q_{k+1}=q_k+h w.
$$

Eliminating $\bar q$ gives the implementation in `generalized_step`.

$$
\left(2I/h+Q_k+\tfrac h2 T_kKT_k\right)y
=2\xi_k/h+T_k(f_k+f_{c,k}-Kq_k),\qquad
\xi_{k+1}=2y-\xi_k.
$$

Carry $\xi$ forward and recover $v_{k+1}=T(q_{k+1})\xi_{k+1}$. The work balance is $\Delta(\|\xi\|^2+q^TKq)/2=h w^T(f_k+f_{c,k})$. Averaging the two physical joint velocities generally gives a different update.

For a contact impulse $P$, (47)–(49) pair $T_kJ_k^T P$ with contact velocity $J_kT_k y$. Their work is $y^TT_kJ_k^TP=(J_kw)^TP$. The same signs, mixed coordinates and angular-first ordering apply to the two sides of a contact. Internally the planner multiplies the transformed equation by $S_k$ and adds $J_k^T P$ in ordinary joint impulse coordinates.

## Planning extension

These archived schemes constrain contact velocity at the next node. See the [optional representative-velocity contact scheme](../pmi-scc/README.md) for the Signorini–Coulomb equations, strict projection check and measured tradeoffs.

`contact_pmi_root` applies the transform to the fixed-base arm trees. The CasADi graph solves the symmetric upper triangle of $S^2-M=0$ by Newton iteration from a positive scalar identity. Differentiating this equation in direction $v$ gives the Sylvester equation. The equivalent `contact_pmi_root_sylvester` option instead solves the upper-triangular representation of $X\mapsto SX+XS$ with right side $C+C^T$. This avoids differentiating through a material derivative during Hessian assembly. Structural zeros keep their locations in the packed matrix. The independent checker uses native Pinocchio matrices and the spectral formula above. The two endpoints use their own roots. The force map uses $J(q_k)$.

The planner treats nonlinear gravity using $g_m=\nabla V(\bar q)$. Writing $\Delta V=V(q_{k+1})-V(q_k)$, its unforced joint impulse is

$$
I_q=S_k(\xi_{k+1}-\xi_k+\alpha y)+h\left[(C_k-S_k\dot S_k)w+g_m\right],\qquad
\alpha=\frac{\Delta V-hw^T g_m}{y^T y}.
$$

For $y^Ty\le10^{-12}$ J it sets $\alpha=0$ and still checks work. The released-arm reduction evaluates the trial end potential at $q_k+hw$, equal to the end position at feasibility. The impulse balance includes actuator, passive and contact impulses. A separate check on each body prevents cancellation across arms. For an independent coordinate the integrator enforces (40). During closed-chain contact the [chart](../../../src/contact_transfer/trajectory.py) reconstructs dependent coordinates at the knots. Its difference from the unconstrained update is recorded separately. The object keeps the existing free-body midpoint integration with work correction. This is a declared extension of Sec. IV. The manuscript's end-velocity check, the chart-based dynamics check and a MuJoCo replay answer different questions.

## Torque prediction and physical execution

`pmi_root` and `pmi_root_eigen` use the same measured state at the start of every sample. The reference $u=v_d+h a_d/2$ and contact velocity error $z=J_{c,d}u-J_cw$ enter the [hybrid feedback law](../pmi-control/protocol.md). Motion-axis PD uses $K e+(D+hK/2)z$. Joint PD uses $K_q(q_d-q)+(D_q+hK_q/2)(u-w)$ before the torque null-space projection. The selected force axes use the filtered measured reaction minus desired reaction, the average of old and candidate integral states and force damping. Clipping is inside the solve. The controller holds its integral if an arm torque saturates.

Let $A$ index arm joints, $S^2=M_{AA}$ and $C_a=C_{AA}$. Measured finger velocities are held fixed in the predictor and $b$ includes the full measured bias. With $\ell_m$ the measured object-on-tool reaction,

$$
L=(J^T\ell_m-b)_A+C_a v_A,\qquad
2(y-Sv_A)=hT\left[\tau_A(w)+L-(C_a-S\dot S)w_A\right],\quad w_A=Ty.
$$

The $+C_a v_A$ term removes the part already included in $b$. A semismooth Newton solve takes at most 12 iterations and requires a joint impulse residual at most $10^{-11}$ in infinity norm. The sampled Jacobians, measured load, posture projector and inertia stay fixed during that prediction. Only the resulting torque goes to the simulated arm. MuJoCo integrates the free object and robot with `implicitfast` and resolves contacts. The Robotiq jaw retains its own force admittance and position transmission. The energy identity of the linear spring model gives no general closed-loop passivity guarantee for moving references, clipping, estimated loads or the chart reconstruction.

The legacy pair `pmi` and `pmi_eigen` solves $2M_{AA}(w_A-v_A)=h[\tau_A(w)+(J^T\ell_m-b)_A]$. The legacy planner `contact_pmi_secant` uses measured joint increments on the chart and a work correction. Neither legacy option performs (36)–(40). The explicit [configuration](../../../configs/pmi-root-eigen.json) selects both new options. These require fixed-base scalar-joint arms. There is no floating-base PMI or hardware timing claim here.

## Reproduction

Use a Linux checkout with the project's Python dependencies, CasADi, Pinocchio, MuJoCo, a C compiler, a C++17 compiler and Eigen headers. Set `EIGEN3_INCLUDE_DIR` to the directory containing `Eigen/Core` if the CasADi wheel lacks them. The Python package includes the C++ source. The explicit Eigen modes compile in temporary directories at setup, using `CC` and `CXX` when set. Generated FK, Jacobians, mass, Coriolis and bias expressions come from the loaded URDF. The per-process model cache keys on the serialized symbolic function. No shared library is checked in. Build, warm up and validate before requesting any control deadline.

Run from the repository root, with a fresh output directory for each call. The input records contain the same 65 mm panel keyframes, candidate contacts and step counts. Changing `--update` changes the dynamics transcription. Changing only the interval backend or worker count leaves the requested transcription fixed.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD/src:$PWD/tools"
archive=docs/validation/realization/rerank
dest=$(mktemp -d)
plan_panel() {
  local name="$1" backend="$2" update="$3"
  shift 3
  python tools/benchmark_sequence.py --root "$archive" --output "$dest/$name" \
    --task panel --policy auto --budget 420 --backend "$backend" --update "$update" "$@"
}
plan_panel before ci-ddp contact_pmi_secant
plan_panel serial ci-ddp contact_pmi_secant --workers 1
plan_panel parallel ci-ddp contact_pmi_secant --workers 2
plan_panel refresh ci-ddp-refresh contact_pmi_secant
plan_panel cost ci-ddp-cost contact_pmi_secant --indices 0
plan_panel root ci-ddp contact_pmi_root --indices 0 1 2
plan_panel sylvester ci-ddp contact_pmi_root_sylvester --indices 0 1 2
plan_panel syl-refresh ci-ddp-refresh contact_pmi_root_sylvester --indices 2
python tools/benchmark_root_rate.py --output "$dest/rate.json"
```

The in-tree CI-DDP baseline recomputes the smooth Lagrangian Hessian at each iteration. The experimental `ci-ddp-refresh` option reuses that part for up to two additional steps, updating it after a barrier change, short step or a large increase in dual residual. The experimental `ci-ddp-cost` uses only the objective Hessian plus barrier curvature. Both keep first derivatives, feasibility and KKT stopping tests. Neither selects parameters by task or interval.

A nonzero exit records a failed attempt. Partial requests do not qualify for a sequence objective or execution. Run the commands separately to retain failed attempts. The interval budget applies to the solver iteration loop, so the reported totals may be higher due to graph construction and independent validation. The parallel runner partitions independent, fixed-endpoint intervals across spawned processes, one BLAS thread each. It preserves the original interval indices and rejects missing or duplicate outputs. `sequence_wall_s` includes launching and joining workers, loading records and merging. `total_wall_s` sums individual intervals and can double-count overlapping work. `total_cpu_s` sums interval CPU times. Avoid parallel mass-root runs on memory-limited hosts.

```bash
python tools/audit_native_pmi.py --root "$archive" \
  --plans "$dest"/{before,serial,parallel,refresh,cost,root,sylvester,syl-refresh} --output "$dest/plans.json"

for mode in pmi pmi_eigen pmi_root_eigen; do
  python tools/replay_sequence.py --root "$archive" --input "$dest/before" \
    --torque-integration "$mode" --output "$dest/before/replay_$mode"
done
python tools/audit_native_pmi.py --root "$archive" \
  --runs "$dest"/before/replay_{pmi,pmi_eigen,pmi_root_eigen} --output "$dest/runs.json"
```

For timing, use the original `contact_coordinate_midpoint` plan and a sampled replay. Recreate the execution locally from the [saved intervals](../pmi-control/data/contact_coordinate_midpoint) if its raw trace is unavailable. The timing JSON records SHA-256 digests of both input files. Native replay auditing requires the raw traces. The compact planning audit needs only the archived input, planning records and interval files.

```bash
base="$dest/contact_coordinate_midpoint"
mkdir "$base"
cp docs/validation/pmi-control/data/contact_coordinate_midpoint/{planning.json,interval*.npz} "$base/"
python tools/replay_sequence.py --root "$archive" --input "$base" \
  --torque-integration sampled --output "$base/replay"
python tools/benchmark_native_servo.py --root "$archive" --baseline "$base" \
  --rounds 4 --repeats 50 --output "$dest/timing.json"
CT_TEST_EIGEN=1 python -m pytest -q tests/test_mass_root.py tests/test_native_servo.py \
  tests/test_hybrid_control.py tests/test_configuration.py tests/test_discretization.py \
  tests/test_implicit_ddp.py tests/test_interval_workers.py tests/test_pmi.py \
  tests/test_pmi_protocol.py tests/test_transition_tools.py
```

The timing protocol extracts three 80-sample windows starting at 4, 14 and 22 s. It reconstructs controller inputs using the archived trace and clears integral memory at each window boundary. For each mode it warms up, checks the command stream, then measures four passes of three sequential torque calls per tick. A separate C++ test runs 50 passes of the packed inputs continuously and again with absolute 1 ms releases using a steady clock. A late release can cause several subsequent misses. Report both calculation time and release-to-finish latency. This test excludes sensor I/O, force estimation, reference synthesis, the separate jaw servo and the physical plant. The implementation allocates dynamic Eigen buffers and uses a normal shared operating system scheduler.

## Checked artifacts

Use the archived records without solving again from the repository root.

```bash
d=docs/validation/pmi-native/data
python tools/audit_native_pmi.py --root docs/validation/realization/rerank \
  --plans "$d"/{before,serial,parallel,refresh,cost,root,sylvester,syl-refresh} \
  --output "$dest/rechecked-plans.json"
python examples/dual_arm_keyframe.py
contact-transfer demo-control franka_panda --seconds 1.4
```

The standard and direct-rate variants use identical joint dynamics in exact arithmetic. The direct solver can take a different sequence of steps due to floating-point differences. On interval 2 both exact-curvature variants failed. Changing only the curvature reuse policy of the direct-rate variant yielded an independently accepted solution. No failed iterate or archived neighbour was substituted. The original AD trial was stopped after its interval 2 failure, and the objective-only trial after its interval 0 failure. Their JSON files retain the attempted rows. The auditor sums the rows when the final summary is absent.
