# Joint contact realization and rolling PMI

[Results](README.md) · [Previous protocol](../pmi-heldout/method.md) · [Matched lift runner](../../../tools/benchmark_joint_lift.py) · [Rolling test](../../../tools/run_rolling_pmi.py)

## What changes in the docked handover

The inputs are synthetic functional groups. Section III-B uses the same source geometry regularizer in both arms of the comparison. ON optimizes the source wrench radius and includes all 64 corners. OFF sets the source radius to zero and solves for a single nominal equilibrium. Section III-C always retains the physical target load set, actuator headroom and the same contact types. This isolates the effect of the **source** term. The comparison does not estimate the effect of removing target robustness.

The [docked target program](../../../src/contact_transfer/lift_realization.py) uses the existing sequential IK solutions $q_i^0$ as starting points and posture references. It solves for the three material anchors $p_j$, arm configurations $q_i$, radii $\rho_i$, and local wrenches $w_{ij}^v$ at the same time. The first two frames are a single decision, $q_1=q_0$. For $I=(0,2,3)$, $V=\{-1,1\}^6$ and transferred source priors $\hat p_j$, the objective is

$$
\begin{aligned}
\min\ &\sum_j\|(p_j-\hat p_j)/r\|^2+
0.2\left(\sum_{i\in I}\|q_i-q_i^0\|^2+
\sum_{(a,b)\in\{(0,2),(2,3)\}}\|q_b-q_a\|^2\right)\\
&+\sum_{i\in I}\left[
 \|g_i/\bar\tau\|^2-0.5\rho_i+
 \frac{1}{|V|}\sum_{v\in V}\left(
 \|\tau_i^v/(0.9\bar\tau)\|^2+10^{-7}\sum_j\|w_{ij}^v\|^2
 \right)\right].
\end{aligned}
$$

Vector division is componentwise. Each anchor stays inside its scaled tangent chart and within $r=8$ mm of the prior. The same material anchors are used at every frame. A maintained gripper closes the pose, while a point aligns its axis and position. At departure the external point has a 15 mm offset along the outward normal and carries zero load. Object poses, the locked torso and the docked base are inputs. The planning effort bounds apply to the reduced arm model.

With the tool-minus-panel relative Jacobian $J_{ij}$, actuation map $B$ and the panel block indexed by $o$, each vertex satisfies

$$
\begin{aligned}
0&=b_i^{\rm load}+\rho_i E_i D_i v+
                 \sum_j[J_{ij}^{\top}w_{ij}^v]_o,\\
\tau_i^v&=g_i-B^\top\sum_j J_{ij}^{\top}w_{ij}^v,\qquad
|\tau_i^v|\le0.9\bar\tau,\qquad |g_0|\le0.9\bar\tau.
\end{aligned}
$$

The tool wrench uses angular-first order. A point has zero moment, $4\le f_n\le40$ N and $\|f_t\|\le\mu f_n$. The grasp uses the configured wrench box with a 0.1 N·m planning reserve. The final gravity inequality protects the period before any contact force is available. The joint program uses IPOPT with tolerance $10^{-8}$ and requires successful termination. Native Pinocchio reconstructs the Jacobians, gravity, joint bounds and closure. Clarabel independently checks the available radius at the saved poses. The trajectory solvers share the resulting keyframes. The old IK-only path remains available when the configuration omits `joint_target`.

## Execution and interpretation

Both solvers receive the same compact centered mass-root transcription. Dwell, maintained motion and withdrawal use 4, 8 and 6 cells. The first two solve fixed-mode problems. All six withdrawal cells retain the external unilateral contact decision. The tolerance is $10^{-6}$ for both solvers. The reported interval CPU times include the strict interval solves and exclude target realization, source refinement, verification of the stored archive and replay.

For measured tool reaction $f$ and force reference $f^*$ the admittance update in [transfer_lift.py](../../../src/contact_transfer/transfer_lift.py) is

$$
d^+=\Pi_{6\,\mathrm{mm}}\frac{d+h\,a(f-f^*)}{1+h/T},
\qquad
\Delta q=J_v^\top(J_vJ_v^\top+0.02^2I)^{-1}d^+.
$$

The actual guarded code applies the nominal update and caps the displacement, then adds the external reference correction and caps again. Its external reference is $n\max(10\,\mathrm{N},n^\top f^*)$ during loaded control. The last loaded command is held to the scheduled withdrawal. The default mobility $a$ is 0.003 m/(N s), the first comparison uses 0.0008, and $T=0.2$ s. The final candidate takes the geometric midpoint of 0.2 s and 0.4 s at $aT=0.00016$ m/N. A separate pilot projects the force error onto the common normal. The position servo computes the requested PD effort before soft limiting. The limiter knee, cap and back-calculation are unchanged. See the [governor equations](../pmi-heldout/method.md). Measured saturation and requests above rating are separate quantities.

Each controller replays the exact same four plans with a 2.2 kg panel and $\mu=0.8$. The direction is $(1,-2,1)/\sqrt6$ at 2.7 s and its negative at 5.2 s in separate runs. Peak magnitude is 3.6 N with a 500 ms squared-sine envelope. A third run is unforced. The SOCP bound freezes each of the eight shared-load cells at the actual density. It certifies feasibility of redistributing forces under the specified wrench box. It gives no guarantee about feedback bandwidth, intersample behavior or recovery from a contact loss. The raw audit compares the unforced prefix, inertia, friction, actual force schedule, loaded contacts, servo telemetry and geometry. A task pass uses the [original gates](../pmi-heldout/method.md). A continuous pass also requires zero missed samples across all required contact windows.

## Rolling inverse dynamics

[rolling_pmi.py](../../../src/contact_transfer/rolling_pmi.py) operates on a validated, straight, level RBY1 carry. Its constant lift $L$ maps reduced forward, torso and arm velocities to floating-base angular-first velocities and wheel rates $-\dot x/r_w$. The full configuration includes the base translation and a unit quaternion. The reduced metric and midpoint port are

$$
S_i=(L^\top M_i L)^{1/2},\quad z_i=S_i\dot x_i,\quad
\bar S=\tfrac12(S_i+S_{i+1}),\quad w=\bar S^{-1}\bar z,\quad
x_{i+1}-x_i=h w .
$$

The archived cubic is evaluated at its original knots and halfway between knots. Each new interval is divided into two equal cells with one common interior state. For endpoints 0 and 2 the interior position solves

$$
(S_0+2S_1+S_2)x_1=(S_0+S_1)x_0+(S_1+S_2)x_2+h(z_0-z_2).
$$

The positive symmetric square root is reevaluated at $x_1$ until both kinematic equations agree. Each cell uses $K=L^\top C_m L-\bar S(S_{i+1}-S_i)/h$, reduced gravity $g=L^\top g_m$ and potential defect $e=U_{i+1}-U_i-hg^\top w$.

$$
y_r=\bar S\left(z_{i+1}-z_i+\bar z\,e/\|\bar z\|^2\right)/h
    +g+\tfrac12(K-K^\top)w,\qquad
y=b_m+M_mL(L^\top M_mL)^{-1}(y_r-L^\top b_m).
$$

At rest the correction is zero and a nonzero potential defect is rejected. Pinocchio inverse dynamics must satisfy $L^\top y=y_r$ and the robot work identity $h(Lw)^\top y=\Delta(T+U)$. This identity covers the reduced robot model only. The constrained projection specifies the complementary effort outside the rolling subspace.

One Clarabel SOCP per cell chooses the closest scaled reactions to the interpolated nominal loads, with free-base and panel balance, grip bounds, actuator reserve, point friction, wheel friction and nonnegative trailing support loads. The controller uses the new tool forces and wheel feedforward within the drive window. Arm position references, their inverse-dynamics correction, the base feedback gains and the native MuJoCo integrator stay unchanged. The plan hash includes times, wrenches, torques and ground reactions. This is inverse dynamics on a fixed path with a reduced rolling model. The method has no steering, contact search, moving-base disturbance study or full floating-base CITO.

## Reproduction

Run from the repository root in the documented environment with the robot mesh cache available. Use fresh output directories. The hardware is not commanded. Raw trajectories are regenerated locally and only compact records are tracked.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/src:$PWD/tools"
python tools/benchmark_joint_lift.py plan outputs/target
python tools/benchmark_joint_lift.py run outputs/target --workers 2
python tools/benchmark_joint_lift.py audit outputs/target --archive outputs/target-checked
python tools/lift_controller_pilots.py outputs/target outputs/target-checked/pilots.json
python tools/lift_orthogonal.py outputs/target outputs/target-checked/orthogonal --workers 2
python tools/run_rolling_pmi.py outputs/rolling
```
