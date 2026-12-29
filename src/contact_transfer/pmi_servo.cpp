// C++17 ABI used by native_servo.py. No robot-specific geometry or constants.
// All 6-vectors are angular first. Matrices at the boundary are column major.
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {
using namespace Eigen;
using Mat = MatrixXd;
using Vec = VectorXd;
using ConstVec = Map<const Vec>;
using ConstMat = Map<const Mat>;
using Six = Matrix<double,6,1>;
using Model = int (*)(const double*,double*);

Vec clip(const Vec& x, const Vec& cap) { return x.cwiseMin(cap).cwiseMax(-cap); }

int step(Model model, int n, int a, const int* indices, int root,
         const double* gains, const double* in, double* out) {
    // q, v, qd, vd, ad, desired and measured mixed wrenches, Rc, Sf, I, dt.
    ConstVec q(in,n), v(in+n,n), qd(in+2*n,n), vd(in+3*n,n), ad(in+4*n,n);
    const double* x=in+5*n;
    ConstVec ld(x,6), lm(x+6,6), integral(x+57,6);
    const Map<const Matrix3d> Rc(x+12);
    const ConstMat Sf(x+21,6,6);
    const double h=x[63];
    if (!ConstVec(in,5*n+64).allFinite() || !(h>0) ||
        (Rc.transpose()*Rc-Matrix3d::Identity()).cwiseAbs().maxCoeff()>1.e-7 ||
        Rc.determinant()<0) return 1;
    ConstVec K(gains,6),D(gains+6,6),Kf(gains+12,6),Ki(gains+18,6),
             Df(gains+24,6),fmax(gains+30,6),imax(gains+36,6),
             Kq(gains+42,n),Dq(gains+42+n,n),limit(gains+42+2*n,n);
    // Scratch space only. Every entry is replaced for every arm and tick.
    // Dimensions can change between adjacent calls on a mixed workcell.
    thread_local Vec storage;
    storage.resize(32+13*n+2*n*n);
    double* m=storage.data();
    if (model(in,m) || !storage.allFinite()) return 2;
    ConstMat T(m,4,4), Td(m+16,4,4), J(m+32,6,n), Jd(m+32+6*n,6,n);
    ConstMat M(m+32+12*n,n,n), C(m+32+13*n+n*n,n,n);
    ConstVec bias(m+32+12*n+n*n,n);
    thread_local Mat H, Hd;
    H.setZero(6,6);
    Hd.setZero(6,6);
    H.topLeftCorner(3,3)=Rc.transpose()*T.topLeftCorner(3,3);
    Hd.topLeftCorner(3,3)=Rc.transpose()*Td.topLeftCorner(3,3);
    H.bottomRightCorner(3,3)=Hd.bottomRightCorner(3,3)=Rc.transpose();
    Mat Jc=H*J, Sm=Mat::Identity(6,6)-Sf;
    const Matrix3d delta=T.topLeftCorner(3,3).transpose()*Td.topLeftCorner(3,3);
    AngleAxisd rot(delta);
    Six e;
    e << H.topLeftCorner(3,3)*(rot.angle()*rot.axis()),
         Rc.transpose()*(Td.block(0,3,3,1)-T.block(0,3,3,1));
    const Six ef=Sf*(H*(lm-ld));
    const Vec u=vd+.5*h*ad;
    const Vec target=Hd*(Jd*u);
    const Vec Cm=D+.5*h*K, Cq=Dq+.5*h*Kq;
    const Vec next=clip(integral+h*ef,imax);
    const Vec pi=Kf.cwiseProduct(ef)+.5*Ki.cwiseProduct(integral+next);
    const Vec feed=M*ad+bias-J.transpose()*ld;
    const Vec external=J.transpose()*lm-bias;
    LLT<Mat> mass(M);
    if (mass.info()!=Success) return 3;
    Mat X=mass.solve(Jc.transpose()), A=Jc*X;
    A.diagonal().array()+=1.e-8;
    Mat Nt=Mat::Identity(n,n)-Jc.transpose()*A.ldlt().solve(X.transpose());
    thread_local Mat Ma, Ca, Ja, P;
    thread_local Vec va, load;
    Ma.resize(a,a);
    Ca.resize(a,a);
    Ja.resize(6,a);
    P.resize(n,a);
    va.resize(a);
    load.resize(a);
    for (int i=0;i<a;i++) {
        const int k=indices[i];
        va[i]=v[k]; load[i]=external[k];
        Ja.col(i)=Jc.col(k); P.col(i)=Nt.col(k)*Cq[k];
        for (int j=0;j<a;j++) {
            Ma(i,j)=M(k,indices[j]); Ca(i,j)=C(k,indices[j]);
        }
    }
    // Kim et al., Sec. 4.1 (36)-(40). Principal symmetric S=sqrt(M).
    // In the eigenbasis solve S Sdot + Sdot S = C+C^T. No eigenvector
    // derivatives or divisions by eigenvalue differences at repeated roots.
    Mat R,invR,skew;
    if (root) {
        SelfAdjointEigenSolver<Mat> eig(Ma);
        if (eig.info()!=Success || eig.eigenvalues().minCoeff()<=0) return 3;
        const Mat& U=eig.eigenvectors();
        Vec d=eig.eigenvalues().cwiseSqrt();
        R=U*d.asDiagonal()*U.transpose();
        invR=U*d.cwiseInverse().asDiagonal()*U.transpose();
        Mat rate=U.transpose()*(Ca+Ca.transpose())*U;
        for (int i=0;i<a;i++)
            for (int j=0;j<a;j++) rate(i,j)/=d[i]+d[j];
        skew=Ca-R*U*rate*U.transpose();
        load+=Ca*va;
    }
    const Mat base=Jc.transpose()*Sm*Cm.asDiagonal()*Ja+P;
    Vec w=v, y=va, y0=va;
    if (root) { y=R*va; y0=y; }
    Vec prior_raw, prior_state;
    bool bracket=false;
    for (int iteration=1;iteration<=12;iteration++) {
        Vec wa=y;
        if (root) wa=invR*y;
        for (int i=0;i<a;i++) w[indices[i]]=wa[i];
        const Vec z=target-Jc*w, f=pi+Df.cwiseProduct(z);
        const Vec motion=Sm*(K.cwiseProduct(e)+Cm.cwiseProduct(z));
        const Vec force=Sf*clip(f,fmax);
        const Vec posture=Nt*(Kq.cwiseProduct(qd-q)+Cq.cwiseProduct(u-w));
        const Vec raw=feed+Jc.transpose()*(motion+force)+posture;
        const Vec tau=clip(raw,limit);
        Vec rhs=load;
        bool sat=false;
        for (int i=0;i<a;i++) {
            int k=indices[i]; rhs[i]+=tau[k];
            sat=sat || std::abs(tau[k]-raw[k])>1.e-9;
        }
        Vec residual;
        if (root) residual=2*(y-y0)-h*invR.transpose()*(rhs-skew*wa);
        else residual=2*Ma*(wa-va)-h*rhs;
        const double defect=root ? (R.transpose()*residual).lpNorm<Infinity>() :
                                    residual.lpNorm<Infinity>();
        if (!residual.allFinite() || !std::isfinite(defect)) return 4;
        if (defect<=1.e-11) {
            Map<Vec> result(out,4*n+40);
            result << tau,raw,posture,w,(sat?Vec(integral):next),ef,
                      Sm*(e+.5*h*z),motion,force,Sf*Df.cwiseProduct(z),
                      double(iteration),defect,double(sat),(Jc*mass.solve(posture)).norm();
            return result.allFinite() ? 0 : 4;
        }
        // Opposite clipped endpoints can form a Newton two-cycle. Interpolate
        // the first raw torque zero and re-evaluate the original residual.
        if (bracket) {
            double alpha=1.;
            for (int i=0;i<a;i++) {
                const int k=indices[i];
                if (std::abs(prior_raw[k])>=limit[k] && std::abs(raw[k])>=limit[k] &&
                    prior_raw[k]*raw[k]<0.)
                    alpha=std::min(alpha,prior_raw[k]/(prior_raw[k]-raw[k]));
            }
            if (alpha<1.) {
                y=prior_state+alpha*(y-prior_state);
                bracket=false;
                continue;
            }
        }
        bracket=sat;
        if (bracket) { prior_raw=raw; prior_state=y; }
        Vec free_d=Df;
        for (int i=0;i<6;i++) if (std::abs(f[i])>=fmax[i]) free_d[i]=0;
        Mat slope=base+Jc.transpose()*Sf*free_d.asDiagonal()*Ja;
        thread_local Mat jac;
        jac.setZero(a,a);
        for (int i=0;i<a;i++)
            if (std::abs(raw[indices[i]])<limit[indices[i]]) jac.row(i)=slope.row(indices[i]);
        if (root) jac=2*Mat::Identity(a,a)+h*invR.transpose()*(jac+skew)*invR;
        else jac=2*Ma+h*jac;
        y-=jac.partialPivLu().solve(residual);
    }
    return 5;
}
}

extern "C" int ct_step(Model model, int n, int a, const int* indices, int root,
                       const double* gains, const double* input, double* output) {
    try { return step(model,n,a,indices,root,gains,input,output); }
    catch (...) { return 6; }
}

// Replay a deterministic, pre-packed stream. A call times all arms together,
// including FK, dynamics and feedback memory. No plant or sensor I/O here.
#include <chrono>
#include <thread>
struct Arm {
    Model model;
    int n, a;
    const int* indices;
    int root;
    const double* gains;
    double* input;
    double* output;
};

extern "C" int ct_benchmark(Arm* arms, int count, int ticks, int window, int block,
                            int period_us, double* cost, double* latency) {
    using namespace std::chrono;
    using clock = steady_clock;
    auto epoch=clock::now();
    for (int t=0;t<ticks;t++) {
        const auto release=epoch+microseconds(int64_t(t)*period_us);
        if (period_us && t) std::this_thread::sleep_until(release);
        const auto start=clock::now();
        for (int j=0;j<count;j++) {
            const auto& arm=arms[j];
            double* in=arm.input+(t%window)*(5*arm.n+64);
            double* out=arm.output+(t%window)*(4*arm.n+40);
            if (t%block) std::copy_n(out-40,6,in+5*arm.n+57);
            int rc=ct_step(arm.model,arm.n,arm.a,arm.indices,arm.root,arm.gains,in,out);
            if (rc) return rc;
        }
        auto end=clock::now();
        cost[t]=duration<double,std::micro>(end-start).count();
        latency[t]=duration<double,std::micro>(end-release).count();
    }
    return 0;
}

// Rows are [signed arm (1-based), world position, world moment, world force].
// Pair force is on geom 2. Shift the old filter state before mixing the sample.
extern "C" int ct_filter_points(int count, int rows, const double* contacts,
                                const double* origins, const double* previous,
                                const double* alpha, double* filtered, double* sums) {
    using namespace Eigen;
    if (count < 1 || rows < 0) return 1;
    std::fill_n(sums,6*count,0.);
    for (int k=0;k<rows;k++) {
        const double* c=contacts+10*k;
        if (!std::isfinite(c[0]) || std::abs(c[0])>count || c[0]==0 ||
            c[0]!=std::trunc(c[0])) return 1;
        const int i=int(std::abs(c[0]))-1;
        const double sign=c[0]>0 ? 1. : -1.;
        const Vector3d F=sign*Map<const Vector3d>(c+7);
        const Vector3d r=Map<const Vector3d>(c+1)-Map<const Vector3d>(origins+3*i);
        Map<Six> sum(sums+6*i);
        sum.head<3>()+=sign*Map<const Vector3d>(c+4)+r.cross(F);
        sum.tail<3>()+=F;
    }
    for (int i=0;i<count;i++) {
        Map<Six> value(filtered+6*i);
        if (previous) {
            const Vector3d dx=Map<const Vector3d>(previous+3*i)-Map<const Vector3d>(origins+3*i);
            value.head<3>()+=dx.cross(value.tail<3>());
        }
        value+=alpha[i]*(Map<const Six>(sums+6*i)-value);
        if (!value.allFinite()) return 1;
    }
    return 0;
}

// One live multi-arm command. State rows are [q;v;qd;vd;ad], each concatenated
// across arms. No cross-tick predictor state is committed on partial failure.
extern "C" int ct_point_step(Arm* arms, int count, int width, const double* state,
                             const double* desired, const double* measured,
                             const double* rotations, const int* normal,
                             const double* integrals, double h, double* tau) {
    int offset=0;
    for (int j=0;j<count;j++) {
        const auto& arm=arms[j];
        if (arm.n<=0 || arm.n>width-offset) return 1;
        for (int l=0;l<5;l++)
            std::copy_n(state+width*l+offset,arm.n,arm.input+l*arm.n);
        double* x=arm.input+5*arm.n;
        std::copy_n(desired+6*j,6,x);
        std::copy_n(measured+6*j,6,x+6);
        std::copy_n(rotations+9*j,9,x+12);
        std::fill_n(x+21,36,0.);
        x[56]=normal[j] ? 1. : 0.;
        std::copy_n(integrals+6*j,6,x+57);
        x[63]=h;
        int code=ct_step(arm.model,arm.n,arm.a,arm.indices,arm.root,arm.gains,arm.input,arm.output);
        if (code) return code;
        std::copy_n(arm.output,arm.n,tau+offset);
        offset+=arm.n;
    }
    return offset==width ? 0 : 1;
}
