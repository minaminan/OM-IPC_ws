#ifndef MANIFOLD_MPC_H_
#define MANIFOLD_MPC_H_

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>

#include "OsqpEigen/OsqpEigen.h"
#include "manifold_ops.h"

namespace ros {
class NodeHandle;
}

struct ManifoldMPCParams {
    int horizon = 15;
    double step = 0.05;             // Prediction step dt [s]

    // Stage tracking weights
    double Q_p = 60.0;
    double Q_v = 12.0;
    double Q_rp = 10.0;             // Roll/pitch regularization
    double Q_yaw = 8.0;             // Yaw tracking weight

    // Terminal weights
    double P_p = 120.0;
    double P_v = 25.0;
    double P_rp = 15.0;
    double P_yaw = 10.0;

    // Input weights
    double R_aT = 0.2;              // Effort around hover thrust
    double R_omega = 2.0;           // Body rate effort
    double R_du = 0.5;              // Linearization trust-region regularization
    double R_u_con = 0.5;           // Control smoothness between steps

    // CTBR input limits (ENU: aT in m/s^2, omega in rad/s)
    double aT_min = 4.0;
    double aT_max = 20.0;
    double omega_xy_max = 2.5;
    double omega_z_max = 1.5;

    // Attitude tilt limit [rad] to keep RTI linearization valid and prevent flips
    double max_tilt_rad = 0.55;     // ~31.5 deg (~6.0 m/s^2 horizontal accel)

    // Optional safety margin subtracted from every corridor plane [m]
    double corridor_margin = 0.0;

    // Soft-slack penalty for SFC boundary numerical robustness (s >= 0)
    double sfc_slack_weight = 1e4;

    // OSQP settings (OSQP defaults: 1e-3 tolerances for fast 100 Hz ADMM convergence)
    int max_iter = 1000;
    double eps_abs = 1e-3;
    double eps_rel = 1e-3;
};

class ManifoldMPCClass {
public:
    ManifoldMPCClass();
    explicit ManifoldMPCClass(const ManifoldMPCParams& params);
    explicit ManifoldMPCClass(ros::NodeHandle& nh);

    int MPC_HORIZON = 15;
    double MPC_STEP = 0.05;

    void SetStatus(const Eigen::Vector3d& p,
                   const Eigen::Vector3d& v,
                   const Eigen::Matrix3d& R);

    void SetGoal(const Eigen::Vector3d& p_goal,
                 const Eigen::Vector3d& v_goal,
                 double yaw_goal,
                 int step);

    // planes: M x 4 matrix where A*x + B*y + C*z + D <= 0 is interior.
    // step in [0, MPC_HORIZON - 1] constrains predicted state k = step + 1.
    void SetFSC(const Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, int step);

    void ClearFSC();

    bool IsInFSC(const Eigen::Vector3d& pos,
                 const Eigen::Matrix<double, Eigen::Dynamic, 4>& planes) const;

    void ResetNominal();

    bool Run();

    void GetOptimCTBR(double& aT, Eigen::Vector3d& omega, int step = 0) const;

    void GetPredictedState(Eigen::Vector3d& p,
                           Eigen::Vector3d& v,
                           Eigen::Matrix3d& R,
                           int step) const;

    double LastSolveTimeMs() const { return last_solve_time_ms_; }
    double LastMaxCorridorViolation() const { return last_max_violation_; }
    const ManifoldMPCParams& Params() const { return params_; }

private:
    void InitBuffers();
    void BuildNominalHorizon();

    ManifoldMPCParams params_;

    ommcp::QuadState x0_;
    std::vector<Eigen::Vector3d> goal_p_;
    std::vector<Eigen::Vector3d> goal_v_;
    std::vector<double> goal_yaw_;
    std::vector<Eigen::Matrix<double, Eigen::Dynamic, 4>> planes_;

    // Nominal trajectory (linearization point)
    std::vector<ommcp::QuadState> nom_x_;   // size N + 1
    std::vector<ommcp::QuadInput> nom_u_;   // size N

    // Last optimal trajectory & inputs
    bool has_prev_solution_ = false;
    bool has_last_applied_u_ = false;
    Eigen::Vector4d last_applied_u_ = Eigen::Vector4d(9.81, 0.0, 0.0, 0.0);
    std::vector<ommcp::QuadState> opt_x_;   // size N + 1
    std::vector<ommcp::QuadInput> opt_u_;   // size N

    double last_solve_time_ms_ = 0.0;
    double last_max_violation_ = 0.0;
};

#endif  // MANIFOLD_MPC_H_
