# Measured reactions, delayed force allocation and straight transport

[Results](README.md) · [Controller](../../../src/contact_transfer/point_cycle.py) · [Worker](../../../src/contact_transfer/allocation_worker.py) · [Rolling model](../../../src/contact_transfer/rolling_pmi.py)

## Contact sensing

The world wrench from MuJoCo is on the second geometry about the contact point. For each relevant pair, let $s_c=+1$ if the observed body is second and $-1$ if first. For a body reference point $p$ the sum is

$$
w_p=\sum_c s_c
\begin{bmatrix}
m_c+(x_c-p)\times f_c\\
f_c
\end{bmatrix}.
$$

The jig curve uses the vertical force on the panel restricted to contact pairs with the fixed jig. The controller observes the generalized environment reaction. Its set of contacts can be wider in scenes with more bodies. A time-varying applied wrench is a separate input to MuJoCo. The allocator never reads the scheduled pulse.

For a moving tool origin, the previous world moment is shifted by $(p_{k-1}-p_k)\times \bar f_{k-1}$ before filtering. With $h$ the sample interval and $\tau_f$ the configured time constant, the filtered wrench is

$$
\bar w_k = (1-\alpha)\operatorname{shift}_{p_{k-1}\rightarrow p_k}(\bar w_{k-1})+\alpha w_{p_k},
\qquad \alpha = h/(\tau_f+h).
$$

The mixed input to the servo is $[R_{WT}^{\mathsf T}\bar m_k,\bar f_k]$. This remains power dual to the angular-first mixed Jacobian. See the [allocator objective](../pmi-handoff/method.md) and [bounded separating-speed feedback](../pmi-envelope/method.md). The controller computes the separation correction after force allocation. The per-tick measured force and torque checks remain necessary.

## Point control

The opt-in path batches the contact filter and calls all per-arm Eigen predictors in one native command. It uses the existing URDF-generated dynamics, gains, mass-root transform and actuator limits. It precomputes only the spline references on the episode clock. Desired forces, observations and actuator commands are computed during execution. A new episode needs a new controller. Runtime reference mutation, fingers, position-mode servos and nontrivial joint reduction use other paths. The full sensor pipeline still includes Python, NumPy and Pinocchio.

A semismooth Newton iteration can switch directly between opposite clipping limits. If two successive raw efforts $u^-,u^+$ are on opposite saturated branches, use the smallest crossing fraction among the affected coordinates,

$$
\beta=\min_j \frac{u^-_j}{u^-_j-u^+_j},\qquad
z_{\rm trial}=z^-+\beta(z^+-z^-).
$$

Here $z$ is the predictor iterate in the chosen coordinates. This interpolates raw endpoint values to propose an iterate, so the actual nonlinear residual must be evaluated again. The same guard runs in Python and C++. Both retain the 12-evaluation limit and impulse residual threshold $10^{-11}$. A failed batch never commits partial integral updates. A seeded stress test uses six and seven coordinates. The six-coordinate UR5e dynamics are a numerical fixture. Physical UR and RB position commands require the admittance and position servo adapters.

The default path remains synchronous. To opt into the point kernel with a compatible fixed episode, call

~~~python
from contact_transfer.full_execution import run_full_episode

trace, controller, scene, geometry = run_full_episode(
    episode, output, point_cycle=True, allocation_lag_steps=0
)
~~~

Setting the lag to 5 with a 1 ms physics step and a 10 ms allocation period starts one worker for a single free rigid body with compliant allocation. The worker has private Pinocchio models and mutable data. It solves for a snapshot of the measured state, desired acceleration, filtered disturbance, previous allocation and current plan. While the worker is busy the last compatible result is held. Without a valid result, the nominal plan is used. The solver sees the same contact cones and actuation limits as the synchronous controller. A changed keyframe interval, holding mask or measured support flag invalidates held commands and pending results. The flag is active above 0.1 N of net external contact force. A rejected solve cannot become the applied command.

The simulator waits at delivery if the worker is unfinished. It also drains discarded work. The logged elapsed time runs from submission through solve completion. A late job exceeds the nominal 5 ms budget. The simulation clock has deterministic delay even when the wall clock overruns. This is an offline test of a delayed controller with reset logic. Its response can change from both the delay and the resets. The achieved forces and torques are checked on the actual trace. No real-time or passivity guarantee follows.

## Moving-base load test

Use the [validated rolling PMI seed](../pmi-target/mobile/audit.json). During straight transport, let $u$ collect the gripper reaction, point force and ground forces. Let $A$ take the two tool reactions to the panel origin in world coordinates, $H$ map tool and ground reactions to the chassis and joint coordinates, $d$ be the panel inverse-dynamics demand and $y$ the rolling midpoint inverse dynamics. Reactions on the robot have the opposite sign on the panel. For each external world wrench $w$ applied to the panel at its origin, the constraints include

$$
Au=w-d,\qquad H_bu=y_b,\qquad
-\bar\tau\le y_j-H_ju\le\bar\tau .
$$

At each of the 256 sampled cells, separate Clarabel SOCPs check $w=[0,0,0,0,\pm 1,0]^\mathsf T$ using the previous drive reserve, bounded gripper wrench, minimum point load and point and wheel friction cones. At a fixed cell convexity covers the segment between those vertices. This is a directional feasibility check for the reduced model. It does not certify intersample states or a six-dimensional disturbance ball. The computed witnesses are discarded. The nominal rolling plan hash must stay identical.

Use $F_y(t)=\pm\sin^2(\pi(t-15.75)/0.5)$ N on $[15.75,16.25]$ s and zero otherwise. The pulse acts on the free panel and has signed impulse $\pm 0.25$ N·s. The drive starts at 8 s and finishes at 24 s. The external Panda has already released at 6 s. Both RBY1 arms remain loaded. The joint guard, position admittance and wheel controller are unchanged. Recompute measured effort, contacts and task metrics, verify the pulse metadata and check the entire pre-pulse prefix against the unforced trace.

## Replay

Start with the raw [handoff](../pmi-handoff/method.md#reproduction) control tree in `$root` and the matching [separation](../pmi-envelope/method.md#reproduction) runs in `$prior`. The raw executions include the original 1 ms streams. The small JSON records alone cannot replace them. The rolling study requires the upstream meshes described in the [rolling protocol](../pmi-target/method.md). Run from the repository root with the project dependencies and optional Matplotlib installed.

~~~bash
set -eu
export PYTHONPATH="$PWD/tools:$PWD/src"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export CC=cc CXX=c++
out=$(mktemp -d)
python tools/benchmark_point_cycle.py "$root/control" "$prior" "$out/off-0"
for mode in on off; do
    python tools/benchmark_point_cycle.py "$root/control" "$prior" "$out/$mode-5" --mode "$mode" --lag-steps 5
done
python tools/benchmark_support_loop.py "$root/control" "$out/paired.json" --paired "$out/off-5"
python tools/run_rolling_pmi.py "$out/rolling"
for sign in 1 -1; do
    python tools/benchmark_rolling_force.py "$out/rolling" "$out/drive$sign" "$sign"
done
python tools/plot_point_cycle.py "$out/charts" --work "$out" --rolling "$out/rolling"
CT_TEST_EIGEN=1 python -m pytest -q tests/test_point_cycle*.py
~~~

The timing study uses the original IPOPT OFF panel dwell, one BLAS thread, optimized C++17 Eigen kernels and generated C at -O2. Both the legacy and new paths use the same binaries. Cloud Linux x86-64, GCC 14.2, Python 3.12, MuJoCo 4.0.0, Pinocchio 4.1.0, NumPy 2.3.5, SciPy 1.17.0 and Clarabel 0.11.1 were used. Each of three rounds rotates the order of the three modes. Each run starts from rest with a fresh controller. The measured 2.00–3.75 s interval includes 1,750 ticks and 175 allocation requests, including the first request. The separation correction is inactive before the jig. Clock, joints, torques and object poses must exactly reproduce the matching reference for the first 3.75 s. The delayed mode uses its own independent full replay for this test.

Per-tick time includes reference lookup, sensing, feedback, command computation, controller logging and any blocking inside callbacks. It excludes compilation, reference table construction, simulator trace capture, MuJoCo integration and hardware I/O. Thread CPU time excludes the worker. Wall time includes worker contention and waits. This is an unpaced throughput measurement. The full runs were allowed to share the cloud CPU. Use the interleaved short trials to compare timings. The chart can be redrawn from the versioned CSV files alone with the plotting script and the chart directory as its only argument.
