#ifndef MANIFOLD_OPS_H_
#define MANIFOLD_OPS_H_

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace ommcp {

inline const Eigen::Vector3d& GravityEnu() {
    static const Eigen::Vector3d g(0.0, 0.0, 9.81);
    return g;
}

inline Eigen::Matrix3d Hat(const Eigen::Vector3d& v) {
    Eigen::Matrix3d S;
    S <<   0.0, -v.z(),  v.y(),
         v.z(),    0.0, -v.x(),
        -v.y(),  v.x(),    0.0;
    return S;
}

inline Eigen::Vector3d Vee(const Eigen::Matrix3d& S) {
    return Eigen::Vector3d(S(2, 1), S(0, 2), S(1, 0));
}

inline Eigen::Matrix3d So3Exp(const Eigen::Vector3d& phi) {
    const double theta = phi.norm();
    const Eigen::Matrix3d Phi = Hat(phi);
    if (theta < 1e-8) {
        return Eigen::Matrix3d::Identity() + Phi + 0.5 * (Phi * Phi);
    }
    const double A = std::sin(theta) / theta;
    const double B = (1.0 - std::cos(theta)) / (theta * theta);
    return Eigen::Matrix3d::Identity() + A * Phi + B * (Phi * Phi);
}

inline Eigen::Vector3d So3Log(const Eigen::Matrix3d& R) {
    const double cos_theta = std::max(-1.0, std::min(1.0, 0.5 * (R.trace() - 1.0)));
    const double theta = std::acos(cos_theta);
    if (theta < 1e-7) {
        return 0.5 * Vee(R - R.transpose());
    }
    if (theta > M_PI - 1e-5) {
        Eigen::AngleAxisd aa(R);
        return aa.angle() * aa.axis();
    }
    const double coeff = theta / (2.0 * std::sin(theta));
    return coeff * Vee(R - R.transpose());
}

// A(s)^T used in the compound manifold Jacobian G_f (Lu et al. 2023, Table II).
inline Eigen::Matrix3d RightJacobianT(const Eigen::Vector3d& s) {
    const double theta = s.norm();
    const Eigen::Matrix3d S = Hat(s);
    Eigen::Matrix3d A;
    if (theta < 1e-7) {
        A = Eigen::Matrix3d::Identity() + 0.5 * S + (1.0 / 6.0) * (S * S);
    } else {
        const double c1 = (1.0 - std::cos(theta)) / (theta * theta);
        const double c2 = (theta - std::sin(theta)) / (theta * theta * theta);
        A = Eigen::Matrix3d::Identity() + c1 * S + c2 * (S * S);
    }
    return A.transpose();
}

struct QuadState {
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
};

struct QuadInput {
    double aT = 9.81;                              // Thrust acceleration [m/s^2] along body +z (ENU)
    Eigen::Vector3d omega = Eigen::Vector3d::Zero(); // Body angular rate [rad/s]

    Eigen::Vector4d toVector() const {
        Eigen::Vector4d u;
        u << aT, omega.x(), omega.y(), omega.z();
        return u;
    }

    static QuadInput fromVector(const Eigen::Vector4d& u) {
        QuadInput out;
        out.aT = u(0);
        out.omega = u.segment<3>(1);
        return out;
    }
};

using Vec9d = Eigen::Matrix<double, 9, 1>;
using Mat9d = Eigen::Matrix<double, 9, 9>;
using Mat9x4d = Eigen::Matrix<double, 9, 4>;

inline QuadState Boxplus(const QuadState& x_ref, const Vec9d& dx) {
    QuadState x;
    x.p = x_ref.p + dx.segment<3>(0);
    x.v = x_ref.v + dx.segment<3>(3);
    x.R = x_ref.R * So3Exp(dx.segment<3>(6));
    return x;
}

inline Vec9d Boxminus(const QuadState& x, const QuadState& x_ref) {
    Vec9d dx;
    dx.segment<3>(0) = x.p - x_ref.p;
    dx.segment<3>(3) = x.v - x_ref.v;
    dx.segment<3>(6) = So3Log(x_ref.R.transpose() * x.R);
    return dx;
}

// Manifold-preserving discrete dynamics in ENU (+Z up):
//   p_{k+1} = p_k + dt * v_k
//   v_{k+1} = v_k + dt * (aT * R_k * e3 - g_enu)
//   R_{k+1} = R_k * Exp(dt * omega_k)
inline QuadState QuadrotorStep(const QuadState& x,
                               const QuadInput& u,
                               double dt,
                               const Eigen::Vector3d& g_enu = GravityEnu()) {
    QuadState x_next;
    const Eigen::Vector3d e3(0.0, 0.0, 1.0);
    x_next.p = x.p + dt * x.v;
    x_next.v = x.v + dt * (u.aT * (x.R * e3) - g_enu);
    x_next.R = x.R * So3Exp(dt * u.omega);
    return x_next;
}

// Exact nonlinear error propagation:
//   E(dx, du) = QuadrotorStep(x_ref [+] dx, u_ref + du) [-] QuadrotorStep(x_ref, u_ref)
inline Vec9d NonlinearErrorStep(const Vec9d& dx,
                                const Eigen::Vector4d& du,
                                const QuadState& x_ref,
                                const QuadInput& u_ref,
                                double dt,
                                const Eigen::Vector3d& g_enu = GravityEnu()) {
    const QuadState x_perturbed = Boxplus(x_ref, dx);
    const QuadInput u_perturbed = QuadInput::fromVector(u_ref.toVector() + du);
    const QuadState x_next = QuadrotorStep(x_perturbed, u_perturbed, dt, g_enu);
    const QuadState x_ref_next = QuadrotorStep(x_ref, u_ref, dt, g_enu);
    return Boxminus(x_next, x_ref_next);
}

// Linearized error dynamics matrices F_k (9x9) and G_k (9x4) in ENU (+Z up):
//   delta_x_{k+1} = F_k * delta_x_k + G_k * delta_u_k
inline void LinearizeErrorDynamics(const QuadState& x_ref,
                                   const QuadInput& u_ref,
                                   double dt,
                                   Mat9d& F,
                                   Mat9x4d& G) {
    const Eigen::Vector3d e3(0.0, 0.0, 1.0);
    const Eigen::Matrix3d e3_hat = Hat(e3);

    Mat9d Jx = Mat9d::Zero();
    Jx.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
    // ENU: d/d(dtheta) [aT * R * Exp(dtheta) * e3] = -aT * R * [e3]_x
    Jx.block<3, 3>(3, 6) = -u_ref.aT * x_ref.R * e3_hat;

    Mat9x4d Ju = Mat9x4d::Zero();
    Ju.block<3, 1>(3, 0) = x_ref.R * e3;
    Ju.block<3, 3>(6, 1) = Eigen::Matrix3d::Identity();

    Mat9d Gx = Mat9d::Identity();
    Gx.block<3, 3>(6, 6) = So3Exp(-dt * u_ref.omega);

    Mat9d Gf = Mat9d::Identity();
    Gf.block<3, 3>(6, 6) = RightJacobianT(dt * u_ref.omega);

    F = Gx + dt * (Gf * Jx);
    G = dt * (Gf * Ju);
}

}  // namespace ommcp

#endif  // MANIFOLD_OPS_H_
