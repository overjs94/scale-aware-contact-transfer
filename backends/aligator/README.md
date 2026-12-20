# Optional Aligator Newton kernel

This bridge uses the C++ [Aligator](https://github.com/Simple-Robotics/aligator) 0.19.1
`gar::ProximalRiccatiSolver` from ProxDDP for the constrained LQ subproblem.
The nonlinear outer iteration, derivative graph, merit test, barrier update and
independent checks belong to contact-transfer. Report this method as **CI-DDP
with Aligator's proximal Riccati kernel**. A standalone nonlinear ProxDDP run
would be a separate comparison.

For a shooting interval let the augmented control be
$w_k=[u_k^\top, \tilde x_{k+1}^\top]^\top$, with the contact decisions in $u_k$.
The copy dynamics $x_{k+1}=\tilde x_{k+1}$ are exact. The original implicit
dynamics, endpoint, and contact equality rows are stage constraints. The
linear solve uses a dual diagonal shift. Original unshifted constraints govern
the final acceptance check. Curvature and gradient for an interior state enter
once through the previous stage. An iterative refinement step checks the
primal and dual equations in the original variable order.

## Build on Linux

Run from the repository root in a Python environment with Pinocchio 4 and
cmeel-boost 1.90 already installed. This recipe was tested with CPython 3.12,
GCC, Eigen 3.4.1, fmt 12.2.0 and mimalloc 3.4.3. Install dependencies in a
separate directory to preserve the solver environment.

```sh
deps="$PWD/outputs/aligator-deps"
python -m pip install --no-deps --only-binary=:all: --target "$deps" \
  libaligator==0.19.1 cmeel-eigen==3.4.1 cmeel-fmt==12.2.0 cmeel-mimalloc==3.4.3
pin_prefix="$(python -c 'import sysconfig; print(sysconfig.get_path("platlib"))')/cmeel.prefix"
export CT_ALIGATOR_LIBRARY="$deps/riccati.so"
bash backends/aligator/build.sh "$deps/cmeel.prefix" "$pin_prefix" "$CT_ALIGATOR_LIBRARY"
python -m pytest -q tests/test_implicit_ddp.py
python tools/benchmark_sequence.py --task panel --backend ci-ddp-aligator \
  --indices 4 --policy transcribe --budget 300 --output outputs/aligator-panel
```

The resulting library links the local cmeel prefixes. Rebuild after replacing
dependencies or relocating them. The source tree includes the bridge only.
Aligator and its dependencies retain their upstream licenses. The optional
backend fails explicitly when the shared library is unavailable.
