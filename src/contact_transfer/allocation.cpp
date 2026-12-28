// Per-update condensed wrench maps and quadratic objective. Row-major NumPy ABI.
#include <Eigen/Core>
using Matrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Input = Eigen::Map<const Matrix>;
using Output = Eigen::Map<Matrix>;
using Vector = Eigen::Map<const Eigen::VectorXd>;

extern "C" void ct_allocate(int w, int n, int d, int m, const double* basis,
    const double* object, const double* torque, const double* quadratic,
    const double* target, const double* weight, const double* rhs,
    double* map, double* torque_map, double* hessian, double* gradient) {
    const Input B(basis, w, n);
    Output G(map, d, n), T(torque_map, m, n), H(hessian, n, n);
    Eigen::Map<Eigen::VectorXd> q(gradient, n);
    G.noalias() = Input(object, d, w) * B;
    T.noalias() = Input(torque, m, w) * B;
    H = Input(quadratic, n, n);
    q.noalias() = -2.0 * B.transpose() * Vector(target, w);
    if (weight != nullptr) {
        const Matrix scaled = 2.0 * G.transpose() * Vector(weight, d).asDiagonal();
        H.noalias() += scaled * G;
        q.noalias() -= scaled * Vector(rhs, d);
    }
}
