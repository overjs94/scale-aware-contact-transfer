# Workcells for the full task pipeline

[Three Panda stations](panda.json) and [docked RBY1 with RB5-850E](mixed.json) cover the panel, free hinged box and two-body assembly. Each file contains the three layouts. A layout is an experimental input. Reusing a file across tasks does not imply that one installation can reach all three objects.

## Configuration contract

All distances are in metres. Each transform is `[x, y, z, roll, pitch, yaw]` in radians, using the URDF convention $R_z R_y R_x$. A base, pedestal and tool flange can therefore have different orientations. Negative height is relative to the existing task coordinate system. The floor is specified in the same frame.

| Field | Interpretation |
|---|---|
| `models` | URDF and collision mesh directory relative to this JSON file. Optional SRDF self-collision pairs, adjacency depth 0–2 and pedestal. Declare the supported servo modes explicitly. |
| `servos` | Named controller settings. Torque uses the task impedance and integration profile. Position uses the finite inner gains and outer admittance below. |
| `tasks.<task>.stations` | One rigid installation transform per physical robot. A docked multibranch robot has one shared pose and a map of locked joint coordinates. Unspecified non-arm joints stay at URDF neutral. |
| `tasks.<task>.arms` | Ordered physical slots with station, optional first branch joint, flange link, tool mount transform, allowed tools, servo name and starting joint coordinates in URDF order. |
| `removable_hand` | Remove the specified hand body's inertia and geometry while preserving its incoming transform. All slots replace descendants of the flange. Use this only when the flange link itself models the removed hand. |
| `posture_hints` | Optional map from zero-based keyframe index to a posture in the slot's joint coordinates. These provide the initialization and posture reference for redundant or near-singular branches. No force, collision or endpoint certificate is supplied. |

An optional positive `retreat_radius_m` on a slot constrains the perpendicular TCP distance from the line through the two endpoints during a fixed-mode retreat. The solver and an independent native FK check evaluate the constraint at nodes. For coincident endpoints this is a ball about the starting point. This bound supplements the sampled mesh clearance test.

The three configured slots are ordered by functional group in the fixed-assignment validation. The general search also evaluates permutations. Tools are specified on physical slots, so a permutation cannot silently change a robot's tool, servo or mount. Use `["P","G"]` on a swappable slot to allow both calibrated interfaces where the task surface permits them. A tool assignment stays fixed through a sequence.

**P** uses the shared 65 mm sphere assembly measured from the calibrated tool flange to the leading surface. **G** uses the Robotiq 2F-85 geometry, finger inertias, actuator cut and four-bar constraints. The gripper fixture supplies the calibrated hand subtree. Its reference arm is discarded. Additional tools with different friction, kinematics or actuation need a corresponding capability model and calibration.

The world transform of a tool is

$$
{}^W T_{tool}={}^W T_{station}
{}^{station} T_{parent}(q_{locked})
{}^{parent} T_{flange}(q)
{}^{flange} T_{mount}
{}^{mount} T_{tool}.
$$

For a fixed single chain the parent transform is the identity. RBY1 shoulders are on the same locked torso. The remaining body appears once as a fixed collision model. The experiment assumes ideal rigid station attachments. The separate supporting structures, wheel loads, tip-over constraints, cables and moving-base dynamics are outside this validation.

## Commands

Run from the repository root after installing the research dependencies. The native PMI torque backend needs Eigen and a C++ compiler. Assets retain their upstream terms.

```sh
python tools/fetch_panda_meshes.py
python tools/fetch_rby1_assets.py
python tools/fetch_rb5_meshes.py
python tools/fetch_robotiq_assets.py
python tools/run_robotiq_clamp.py
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python tools/run_full_scenarios.py --workcell configs/workcells/mixed.json --tasks panel --variants full --output outputs/workcell-search
```

The following study isolates hardware transfer with one tool per slot and identity assignment. It uses the previous study's source weight, solver settings and centered PMI protocol. Give each run a fresh output directory.

```sh
for task in panel box assembly
do
  python tools/benchmark_workcell.py --workcell configs/workcells/panda.json --task "$task" --seed archived --output "outputs/panda-$task"
done
python tools/benchmark_workcell.py --workcell configs/workcells/mixed.json --task panel --seed smooth --refine 3 --output outputs/mixed-panel
python tools/benchmark_workcell.py --workcell configs/workcells/mixed.json --task box --seed smooth --grid 5 8 --refine 1 --point-reference center --output outputs/mixed-box
python tools/benchmark_workcell.py --workcell configs/workcells/mixed.json --task assembly --seed smooth --grid 2 8 --grid 3 10 --grid 4 10 --material-key docs/validation/workcells/panda/assembly/key0.npz --output outputs/mixed-assembly
```

An archived trajectory can initialize a new solve only when the tool kinds, base poses and joint names match. A smooth initialization uses each configured chain's own IK, gravity, Jacobians and inverse dynamics. In both cases, new keyframes and transitions have to pass independent tests. A solver failure, a failed reference check and a failed physical execution are separate outcomes. See the [validation record](../../docs/validation/workcells/README.md).

The commands above are fresh experiments. The mixed assembly run is expected to stop if the insertion cannot be certified. Use the explicit fixed-path diagnostic in the validation record to reproduce the separate physical trial. They may stop at an unsuccessful solve. `--material-key` supplies the material points on the object at the initial keyframe. The gripper uses its calibrated feature, and the point must lie in the permitted patch. This treatment fixes the sites and solves for the new robot configuration and feasible wrench margin. `--refine` doubles the mesh on an accepted interval. The optional `--grid 5 8` uses eight time steps on interval 5 with an IPOPT predictor followed by strict refinement. The time horizon and acceptance thresholds are unchanged. Indices start at zero.

Use the replay command for the exact selected plan, including any revalidated earlier segments. It checks the configuration and artifact hashes, loads the current robot mechanics, verifies keyframes, endpoints and dynamics, checks the projected mesh and runs MuJoCo. The output contains a new native trace and a report. An unsuccessful physics evaluation exits with status 1.

```sh
python tools/replay_workcell.py panda panel --output outputs/replay-panda-panel
```

### Spherical references

The default `site` interpolation projects both the position and tool axis at dense time samples. Rotation around the axis is free. At a wrist singularity this may demand a large joint correction even when a sphere can keep the same material point. With `--point-reference center` and object outward normal $n$, radius $r$, desired material point $p$ and URDF sphere center $c(q)$, the interpolator minimizes the joint correction by iterating

$$
q^+ = \operatorname{clip}_q\left(q + J_c^\dagger (p+r n - c(q))\right).
$$

The shaft orientation can change between nodes. The planner retains its point and axis constraints at nodes. The report includes the maximum axis error and site deviation. The same joint correction, joint velocity and geometry checks apply. A separate replay-only `plane` diagnostic constrains only the normal gap and can drift tangentially. This diagnostic does not certify the prescribed site. The replay defaults to the interpolation recorded for that run.

## Control and physical checks

For position-command arms the commanded joint position on the arm coordinates is

$$
q_{cmd}=\mathrm{clip}_{q}\left(q_d+J_{\lambda}^{\#}[0;\delta x]
 +K_p^{-1}(\tau_{ff}+K_d v_d)\right),\qquad
\tau_{ff}=M(q)a_d+h(q,v)-J^T w_d .
$$

$J$ uses angular-first mixed coordinates. The local angular component is zero in the correction and the translation is world-aligned. $w_d$ is the desired reaction **on the robot** at the controlled frame. The inverse dynamics includes the mounted tool. The arm receives positions. MuJoCo implements the model of the inner servo with effort clipping,

$$
\tau=\mathrm{clip}_{\tau}\left(K_p(q_{cmd}-q)-K_d v\right).
$$

With $P=n n^T$ on active normal-force axes and zero otherwise, the outer loop integrates a first-order admittance,

$$
\delta x_{j+1}=\mathrm{sat}_{d_{max}}\left(
\frac{\delta x_j+\Delta t\,bP(f_{measured}-f_d)}{1+\Delta t/T}\right).
$$

The parameters $b,T,d_{max}$ are `mobility`, `relaxation_s`, and `travel_m`. The inner gains represent a simulation hypothesis. No hardware torque interface is assumed for RB5. Its public URDF has 10 N·m per joint. Payload in kg is insufficient to infer a joint's torque rating.

The torque configuration uses the [joint impedance and PMI predictor](../../docs/validation/pmi-cycle/method.md). MuJoCo integrates the scene with `implicitfast`. The controller and planner do not prescribe object motion. Robotiq jaw force is measured separately, and only internal gripper constraints are allowed. Contact retention, wrench feasibility, tracking, actuator effort and unintended contacts are checked on each run. A sampled mesh check cannot certify continuous clearance.
