# Integration and energy checks for Sec. IV

[Results](README.md) · [Model conventions](../../conventions.md) · [Scheme definitions](../../../src/contact_transfer/discretization.py) · [Independent mechanics](../../../src/contact_transfer/full_validation.py)

## What changes in the optimization

Each interval inherits the two configurations, fixed tool assignment and contracted sites from the [G/P/P search](../realization/rerank/panel/full/result.json). The 65 mm tools retain their axes and the same contact frames throughout each maintained contact. The experiment changes the transcription in Sec. IV. No source refinement, target realization or tool selection is rerun. Time step $h$ is a planning variable for moving intervals within 90–110% of the nominal cell duration. A stationary dwell uses fixed steps.

Let $q,v$ and $q^+,v^+$ denote neighboring configurations and angular-first tangent velocities. Let $\bar v=(v+v^+)/2$. Each root uses the body-frame exponential and each scalar joint uses addition. The independent formulations enforce

$$
q^+=q\oplus h v_*.
$$

For a chart formulation, enforce this equation on the object and independent coordinates. At each attached site recover the other arm coordinates through position and orientation closure. Require instantaneous velocity closure at the nodes. A full gripper fixes six coordinates. An aligned sticking spherical tool fixes three position and two axis coordinates, leaving rotation about the surface normal free. A released arm again integrates all coordinates. The same fixed-site constraints are imposed in the independent comparisons. Each full moving G/P/P interval replaces 256 scalar integration rows (16 dependent joints over 16 cells) while retaining every momentum equation. The chart is local, requires one eligible interface per fixed-base arm and is checked for loss of rank.

| Configuration option | Integrated coordinates | $v_*$ | Force evaluation | Energy correction |
|---|---|---|---|---|
| `independent_se3` | All | $v^+$ | Left | No |
| `independent_midpoint` | All | $\bar v$ | Left | No |
| `implicit_midpoint` | All | $\bar v$ | Center | No |
| `contact_coordinate_post_step` | Chart | $v^+$ | Left | No |
| `contact_coordinate_midpoint` | Chart | $\bar v$ | Left | No |
| `contact_implicit_midpoint` | Chart | $\bar v$ | Center | No |
| `contact_pmi` | Chart | $\bar v$ | Center | Per tree |

The reference manuscript check re-integrates **every** coordinate with $v^+$ and reports joint error, translation error and the relative rotation angle, even when the planning scheme uses a chart or a midpoint. A chart with post-step velocity can still have dependent-joint error. A numerical match on a stationary cell alone does not establish equation equivalence. The literal pipeline requires `independent_se3` and the other manuscript gates.

## Impulse and work

Left evaluation uses $(q_f,v_f)=(q,v)$. Center evaluation uses $v_f=\bar v$ and $q_f=q\oplus(h\bar v/2)$, with the arm joint entries set to the arithmetic mean of the actual endpoints, including dependent joints. The mechanical terms for each tree $b$ (one arm or one free object with all its links) are

$$
I_b^0=M_b(q_f)(v_b^+-v_b)+h\,b_b(q_f,v_f),\qquad
H_b(q,v)=\tfrac12 v_b^\top M_b(q)v_b-\sum_{\ell\in b}m_\ell g^\top x_{\ell,\mathrm{com}}(q).
$$

Here $b_b$ contains Coriolis, centrifugal and gravity terms. The imposed discrete momentum balance uses local contact impulses $P_c$, actuator efforts $\tau$, and passive loads $d$ such as hinge damping,

$$
I= h(B\tau-d)+\sum_c J_c(q_f)^\top P_c = L.
$$

Gap, Coulomb and slip conditions still use the right endpoint. The contact Jacobian used for momentum is evaluated at the chosen force state. Fixed-mode TO applies when contact modes are resolved. In interval 4, restricted CITO solves for the jig reactions and separation. The contact chart acts only on declared maintained arm contacts.

### Passive midpoint variant

`contact_pmi` adds a discrete work correction to the midpoint impulse. This is a project-specific mass-metric discrete gradient variant. It does not claim equivalence to a particular published nonlinear PMI integrator. It is separate from PMI-IK and the virtual low-level controller.

$$
s_b=\bar v_b^\top M_b(q_f)\bar v_b,\qquad
e_b=H_b^+-H_b-\bar v_b^\top I_b^0,
$$

$$
I_b=I_b^0+\begin{cases}
M_b(q_f)\bar v_b\,e_b/s_b & s_b>10^{-12}\ {\rm J},\\
0 & \text{otherwise}.
\end{cases}
$$

Where the direction exists, the added impulse has minimum inverse-mass norm among corrections satisfying $\bar v_b^\top I_b=H_b^+-H_b$. The mechanical work identity then follows from the momentum balance. No work error can be transferred from one arm to another to pass this check. With a vanishing direction the division is skipped. The independent gate still checks actual endpoint energy against supplied work and rejects a defect above $2\times10^{-5}$ J. The guard is piecewise and merits a near-rest sensitivity study.

During released-arm retreat every moving scalar coordinate obeys $q^+-q=h\bar v$. To avoid dividing an off-constraint position error by a small speed during a Newton step, the symbolic energy uses $\bar q\pm h\bar v/2$ for that reduced arm. These agree with the endpoints at feasibility. Pinocchio always uses the actual endpoints. This substitution is invalid for dependent coordinates, so the moving closed chain uses its actual endpoint energies.

## Interpretation

For all schemes the audit computes the maximum and sum of $|\Delta H_b-\bar v_b^\top L_b|$ over bodies and cells, using Pinocchio energy differences, native Jacobians and recorded impulses. For PMI the audit specifically tests implementation consistency of an imposed identity. The work defect alone cannot establish trajectory accuracy. For the other methods the same midpoint-work diagnostic is descriptive.

The audit also reports $W_c=\bar v^\top\sum_c J_c(q_f)^\top P_c$ per cell, its total and the sum of its positive parts. The largest net excess is the maximum positive value of $\sum_b \Delta H_b-\bar v^\top h(B\tau-d)$. The endpoint friction test does not enforce $W_c\le0$ at the force quadrature point. Positive contact work prevents a claim of passivity for the entire coupled system. Joint effort, physical tracking and placement are separate checks.

MuJoCo runs the same hybrid feedback controller with an interpolated, IK-corrected reference at 20 ms spacing and `implicitfast` at 1 ms. Each eligible plan starts a new free-object simulation with no weld, object actuator, prescribed object pose or imposed disturbance. There is no PMI substitution inside MuJoCo. Hardware, disturbance robustness, continuous collision freedom and generalization across embodiments remain outside this comparison.

## Reproduction

Use a clean checkout from the repository root. The recorded environment used Python 3.12, CasADi 3.7.2, Pinocchio 4.1.0, MuJoCo 4.0.0, NumPy 2.3.5, SciPy 1.17.0 and Clarabel 0.11.1. Fetch the pinned assets once. The paths below must be new for each run.

~~~bash
python -m pip install -e ".[dev,simulation,conic,alternative-solvers]"
python tools/fetch_panda_meshes.py
python tools/fetch_robotiq_assets.py
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=docs/validation/realization/rerank
out=outputs/integration-comparison
trials=()
for backend in ci-ddp ipopt
do
  modes=(contact_pmi contact_coordinate_post_step)
  if [[ "$backend" == ci-ddp ]]
  then
    modes+=(independent_se3 independent_midpoint implicit_midpoint
            contact_coordinate_midpoint contact_implicit_midpoint)
  fi
  for mode in "${modes[@]}"
  do
    dir=$out/$backend/$mode
    trials+=("$dir")
    if python tools/benchmark_sequence.py --task panel --root "$root" \
      --policy auto --budget 180 --backend "$backend" --update "$mode" --output "$dir"
    then
      python tools/replay_sequence.py --root "$root" --input "$dir" --output "$dir/replay"
    fi
  done
done
python tools/audit_integration.py --root "$root" --output "$out/audit.json" "${trials[@]}"
~~~

A partial solve exits with code 1 and its accepted intervals are retained for diagnostics. The audit requires all eight attempts, checks the initial decision hashes, endpoints, dimensions and grid, reloads the trajectories, and recomputes work and Eq. (17) errors. It checks each complete simulation against its trajectory and interface hashes, native model, controller, initial state and time grid. The summary includes the trace digest. The larger raw execution files can be regenerated with the replay command using the saved plan directories and a fresh output directory.

For an opt-in full framework run with new keyframes and selection, use the [configuration override](../../../configs/passive-midpoint.json). It preserves the scenario's controller and physical integrator. This run will have different inputs from the controlled comparison.

~~~bash
python tools/run_full_scenarios.py --tasks panel --variants full \
  --configuration configs/passive-midpoint.json --interval-backend ci-ddp \
  --output outputs/full-panel-pmi
~~~
