// Optional Aligator 0.19.1 proximal LQ kernel for the contact-implicit Newton step.
// All buffers are owned by the caller. No Eigen or C++ objects cross the ABI.
#include <aligator/gar/lqr-problem.hpp>
#include <aligator/gar/proximal-riccati.hpp>
#include <Eigen/Core>

using Vec = Eigen::VectorXd;
using Mat = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Problem = aligator::gar::LqrProblemTpl<double>;

extern "C" int ct_proximal_lq(int n, int nx, const int *nu, const int *nc,
                               const double *data, double mu, double *out) noexcept {
  try {
    Problem::KnotVector stages;
    stages.reserve(n + 1);
    std::vector<Vec> x(n + 1, Vec(nx)), u(n), v(n + 1), lambda(n + 1, Vec(nx));
    lambda[0].resize(0);
    for (int i = 0; i < n; ++i) {
      int m = nu[i], r = nc[i], dim = nx + m;
      auto &k = stages.emplace_back(nx, m, r);
      Eigen::Map<const Mat> H(data, dim, dim);
      data += dim * dim;
      Eigen::Map<const Vec> g(data, dim);
      data += dim;
      Eigen::Map<const Mat> A(data, r, dim);
      data += r * dim;
      k.Q = H.topLeftCorner(nx, nx);
      k.S = H.topRightCorner(nx, m);
      k.R = H.bottomRightCorner(m, m);
      k.q = g.head(nx);
      k.r = g.tail(m);
      k.C = A.leftCols(nx);
      k.D = A.rightCols(m);
      k.d = Eigen::Map<const Vec>(data, r);
      data += r;
      // Last nx controls are the copy of the next state. All physical
      // constraints, including the implicit dynamics, are in [C D].
      k.B.rightCols(nx).setIdentity();
      u[i].resize(m);
      v[i].resize(r);
    }
    stages.emplace_back(nx, 0, 0);
    Problem problem(std::move(stages), 0);
    aligator::gar::ProximalRiccatiSolver<double> solver(problem);
    if (!solver.backward(mu) || !solver.forward(x, u, v, lambda)) return 1;
    Eigen::Map<Vec>(out, nx) = x.front();
    out += nx;
    for (int i = 0; i < n; ++i) {
      Eigen::Map<Vec>(out, nu[i]) = u[i];
      out += nu[i];
      Eigen::Map<Vec>(out, nc[i]) = v[i];
      out += nc[i];
    }
    return 0;
  } catch (...) {
    return 2;
  }
}
