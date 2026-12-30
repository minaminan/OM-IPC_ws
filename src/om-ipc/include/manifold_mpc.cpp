#include "manifold_mpc.h"

#include <ros/ros.h>

#include <algorithm>
#include <chrono>
#include <cmath>

ManifoldMPCClass::ManifoldMPCClass() {
    InitBuffers();
}

ManifoldMPCClass::ManifoldMPCClass(const ManifoldMPCParams& params) : params_(params) {
    InitBuffers();
}

ManifoldMPCClass::ManifoldMPCClass(ros::NodeHandle& nh) {
    nh.param("/om_ipc_node/mpc/horizon", params_.horizon, 15);
    nh.param("/om_ipc_node/mpc/step", params_.step, 0.05);

    nh.param("/om_ipc_node/manifold_mpc/Q_p", params_.Q_p, 60.0);
    nh.param("/om_ipc_node/manifold_mpc/Q_v", params_.Q_v, 12.0);
    nh.param("/om_ipc_node/manifold_mpc/Q_rp", params_.Q_rp, 10.0);
    nh.param("/om_ipc_node/manifold_mpc/Q_yaw", params_.Q_yaw, 8.0);
    nh.param("/om_ipc_node/manifold_mpc/P_p", params_.P_p, 120.0);
    nh.param("/om_ipc_node/manifold_mpc/P_v", params_.P_v, 25.0);
    nh.param("/om_ipc_node/manifold_mpc/P_rp", params_.P_rp, 15.0);
    nh.param("/om_ipc_node/manifold_mpc/P_yaw", params_.P_yaw, 10.0);

    nh.param("/om_ipc_node/manifold_mpc/R_aT", params_.R_aT, 0.2);
    nh.param("/om_ipc_node/manifold_mpc/R_omega", params_.R_omega, 2.0);
    nh.param("/om_ipc_node/manifold_mpc/R_du", params_.R_du, 0.5);
    nh.param("/om_ipc_node/manifold_mpc/R_u_con", params_.R_u_con, 0.5);

    nh.param("/om_ipc_node/manifold_mpc/aT_min", params_.aT_min, 4.0);
    nh.param("/om_ipc_node/manifold_mpc/aT_max", params_.aT_max, 20.0);
    nh.param("/om_ipc_node/manifold_mpc/omega_xy_max", params_.omega_xy_max, 2.5);
    nh.param("/om_ipc_node/manifold_mpc/omega_z_max", params_.omega_z_max, 1.5);
    nh.param("/om_ipc_node/manifold_mpc/max_tilt_rad", params_.max_tilt_rad, 0.55);
    nh.param("/om_ipc_node/manifold_mpc/corridor_margin", params_.corridor_margin, 0.0);
    nh.param("/om_ipc_node/manifold_mpc/sfc_slack_weight", params_.sfc_slack_weight, 1e4);
    nh.param("/om_ipc_node/manifold_mpc/max_iter", params_.max_iter, 1000);
    nh.param("/om_ipc_node/manifold_mpc/eps_abs", params_.eps_abs, 1e-3);
    nh.param("/om_ipc_node/manifold_mpc/eps_rel", params_.eps_rel, 1e-3);

    InitBuffers();
    ROS_INFO("[OM-IPC ManifoldMPC] horizon=%d, step=%.3fs, Q_p=%.1f, Q_v=%.1f, Q_rp=%.1f, R_omega=%.2f, R_u_con=%.2f, aT=[%.1f, %.1f], omega_xy=%.1f, max_tilt=%.2frad",
             MPC_HORIZON, MPC_STEP, params_.Q_p, params_.Q_v, params_.Q_rp,
             params_.R_omega, params_.R_u_con,
             params_.aT_min, params_.aT_max, params_.omega_xy_max, params_.max_tilt_rad);
}

void ManifoldMPCClass::InitBuffers() {
    MPC_HORIZON = std::max(1, params_.horizon);
    MPC_STEP = std::max(1e-3, params_.step);

    goal_p_.assign(MPC_HORIZON, Eigen::Vector3d::Zero());
    goal_v_.assign(MPC_HORIZON, Eigen::Vector3d::Zero());
    goal_yaw_.assign(MPC_HORIZON, 0.0);
    planes_.assign(MPC_HORIZON, Eigen::Matrix<double, Eigen::Dynamic, 4>(0, 4));

    nom_x_.assign(MPC_HORIZON + 1, ommcp::QuadState());
    nom_u_.assign(MPC_HORIZON, ommcp::QuadInput());
    opt_x_.assign(MPC_HORIZON + 1, ommcp::QuadState());
    opt_u_.assign(MPC_HORIZON, ommcp::QuadInput());
    has_prev_solution_ = false;
    has_last_applied_u_ = false;
    last_applied_u_ << 9.81, 0.0, 0.0, 0.0;
}

void ManifoldMPCClass::SetStatus(const Eigen::Vector3d& p,
                                 const Eigen::Vector3d& v,
                                 const Eigen::Matrix3d& R) {
    x0_.p = p;
    x0_.v = v;
    x0_.R = R;
}

void ManifoldMPCClass::SetGoal(const Eigen::Vector3d& p_goal,
                               const Eigen::Vector3d& v_goal,
                               double yaw_goal,
                               int step) {
    if (step < 0 || step >= MPC_HORIZON) return;
    goal_p_[step] = p_goal;
    goal_v_[step] = v_goal;
    goal_yaw_[step] = yaw_goal;
}

void ManifoldMPCClass::SetFSC(const Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, int step) {
    if (step < 0 || step >= MPC_HORIZON) return;
    planes_[step] = planes;
}

void ManifoldMPCClass::ClearFSC() {
    for (int k = 0; k < MPC_HORIZON; ++k) {
        planes_[k].resize(0, 4);
    }
}

bool ManifoldMPCClass::IsInFSC(const Eigen::Vector3d& pos,
                               const Eigen::Matrix<double, Eigen::Dynamic, 4>& planes) const {
    if (planes.rows() == 0) return false;
    for (int i = 0; i < planes.rows(); ++i) {
        const double val = planes(i, 0) * pos.x() + planes(i, 1) * pos.y()
                         + planes(i, 2) * pos.z() + planes(i, 3);
        if (val > 1e-6) return false;
    }
    return true;
}

void ManifoldMPCClass::ResetNominal() {
    has_prev_solution_ = false;
    has_last_applied_u_ = false;
    last_applied_u_ << 9.81, 0.0, 0.0, 0.0;
    for (int k = 0; k < MPC_HORIZON; ++k) {
        nom_u_[k] = ommcp::QuadInput();
        opt_u_[k] = ommcp::QuadInput();
    }
}

void ManifoldMPCClass::BuildNominalHorizon() {
    const Eigen::Vector4d u_min(params_.aT_min, -params_.omega_xy_max, -params_.omega_xy_max, -params_.omega_z_max);
    const Eigen::Vector4d u_max(params_.aT_max,  params_.omega_xy_max,  params_.omega_xy_max,  params_.omega_z_max);
    const double min_cos_tilt = std::cos(std::min(1.0, params_.max_tilt_rad + 0.05));

    auto rollout = [&](bool use_prev) -> bool {
        nom_x_[0] = x0_;
        for (int k = 0; k < MPC_HORIZON; ++k) {
            Eigen::Vector4d u_vec;
            if (use_prev && has_prev_solution_) {
                u_vec = opt_u_[k].toVector();
            } else {
                u_vec << 9.81, 0.0, 0.0, 0.0;
            }
            u_vec = u_vec.cwiseMax(u_min).cwiseMin(u_max);
            nom_u_[k] = ommcp::QuadInput::fromVector(u_vec);
            nom_x_[k + 1] = ommcp::QuadrotorStep(nom_x_[k], nom_u_[k], MPC_STEP);
            if (use_prev && nom_x_[k + 1].R(2, 2) < min_cos_tilt) {
                return false;  // Guard against overly tilted / flipped nominal rollout
            }
        }
        return true;
    };

    if (!rollout(true)) {
        rollout(false);
    }
}

bool ManifoldMPCClass::Run() {
    const auto t0 = std::chrono::steady_clock::now();

    const int N = MPC_HORIZON;
    const int n_u = 4 * N;

    int n_sfc_rows = 0;
    for (int k = 0; k < N; ++k) {
        n_sfc_rows += static_cast<int>(planes_[k].rows());
    }
    const bool use_tilt_con = (params_.max_tilt_rad > 0.0);
    const int n_tilt_rows = use_tilt_con ? (2 * N) : 0;  // roll, pitch two-sided bounds for i = 1..N

    // 1. Build dynamically consistent nominal trajectory from current state x0_
    BuildNominalHorizon();
    const ommcp::Vec9d delta_x0 = ommcp::Boxminus(x0_, nom_x_[0]);  // zero when nom_x_[0] == x0_

    // 2. Linearize error dynamics along nominal horizon and build lifted prediction
    //    delta_x_i = Phi_i * delta_x0 + Gamma_i * delta_U, i = 0..N
    std::vector<ommcp::Mat9d> Phi(N + 1, ommcp::Mat9d::Zero());
    std::vector<Eigen::MatrixXd> Gamma(N + 1, Eigen::MatrixXd::Zero(9, n_u));
    Phi[0] = ommcp::Mat9d::Identity();

    for (int k = 0; k < N; ++k) {
        ommcp::Mat9d F_k;
        ommcp::Mat9x4d G_k;
        ommcp::LinearizeErrorDynamics(nom_x_[k], nom_u_[k], MPC_STEP, F_k, G_k);
        Phi[k + 1] = F_k * Phi[k];
        Gamma[k + 1] = F_k * Gamma[k];
        Gamma[k + 1].block(0, 4 * k, 9, 4) += G_k;
    }

    // 3. Assemble base quadratic cost on dU: 0.5 * dU^T H_u dU + g_u^T dU
    Eigen::MatrixXd H_u = Eigen::MatrixXd::Zero(n_u, n_u);
    Eigen::VectorXd g_u = Eigen::VectorXd::Zero(n_u);

    Eigen::Matrix<double, 9, 1> q_stage, q_term;
    q_stage << params_.Q_p, params_.Q_p, params_.Q_p,
               params_.Q_v, params_.Q_v, params_.Q_v,
               params_.Q_rp, params_.Q_rp, params_.Q_yaw;
    q_term  << params_.P_p, params_.P_p, params_.P_p,
               params_.P_v, params_.P_v, params_.P_v,
               params_.P_rp, params_.P_rp, params_.P_yaw;

    for (int i = 1; i <= N; ++i) {
        const Eigen::Matrix<double, 9, 1>& q_vec = (i == N) ? q_term : q_stage;
        const ommcp::Vec9d free_dx = Phi[i] * delta_x0;

        // Desired yaw rotation R_yaw = Rz(goal_yaw)
        const double yaw_d = goal_yaw_[i - 1];
        const Eigen::Matrix3d R_yaw = Eigen::AngleAxisd(yaw_d, Eigen::Vector3d::UnitZ()).toRotationMatrix();

        // Residual at dU = 0:
        //   e_p = (nom_p + free_dp) - goal_p
        //   e_v = (nom_v + free_dv) - goal_v
        //   e_R = Log(R_yaw^T * nom_R) + free_dtheta
        ommcp::Vec9d err_free;
        err_free.segment<3>(0) = (nom_x_[i].p + free_dx.segment<3>(0)) - goal_p_[i - 1];
        err_free.segment<3>(3) = (nom_x_[i].v + free_dx.segment<3>(3)) - goal_v_[i - 1];
        err_free.segment<3>(6) = ommcp::So3Log(R_yaw.transpose() * nom_x_[i].R) + free_dx.segment<3>(6);

        const Eigen::MatrixXd Q_Gamma = q_vec.asDiagonal() * Gamma[i];
        H_u.noalias() += 2.0 * (Gamma[i].transpose() * Q_Gamma);
        g_u.noalias() += 2.0 * (Gamma[i].transpose() * (q_vec.asDiagonal() * err_free));
    }

    // Input effort around hover + trust-region regularization + smoothness
    Eigen::Vector4d r_u_vec;
    r_u_vec << params_.R_aT, params_.R_omega, params_.R_omega, params_.R_omega;
    const Eigen::Vector4d u_hover(9.81, 0.0, 0.0, 0.0);

    for (int k = 0; k < N; ++k) {
        const Eigen::Vector4d u_nom_err = nom_u_[k].toVector() - u_hover;
        for (int j = 0; j < 4; ++j) {
            const int idx = 4 * k + j;
            H_u(idx, idx) += 2.0 * (r_u_vec(j) + params_.R_du);
            g_u(idx)      += 2.0 * r_u_vec(j) * u_nom_err(j);
        }
        // Inter-cycle input smoothness at k = 0: ||u[0] - last_applied_u_||^2
        if (k == 0 && has_last_applied_u_ && params_.R_u_con > 0.0) {
            const Eigen::Vector4d du0_nom = nom_u_[0].toVector() - last_applied_u_;
            const double w0 = 2.0 * params_.R_u_con;
            for (int j = 0; j < 4; ++j) {
                H_u(j, j) += w0;
                g_u(j)    += w0 * du0_nom(j);
            }
        }
        if (k > 0 && params_.R_u_con > 0.0) {
            const Eigen::Vector4d du_nom = nom_u_[k].toVector() - nom_u_[k - 1].toVector();
            const double w = 2.0 * params_.R_u_con;
            for (int j = 0; j < 4; ++j) {
                const int i_cur = 4 * k + j;
                const int i_prv = 4 * (k - 1) + j;
                H_u(i_cur, i_cur) += w;
                H_u(i_prv, i_prv) += w;
                H_u(i_cur, i_prv) -= w;
                H_u(i_prv, i_cur) -= w;
                g_u(i_cur) += w * du_nom(j);
                g_u(i_prv) -= w * du_nom(j);
            }
        }
    }
    H_u = 0.5 * (H_u + H_u.transpose());

    const Eigen::Vector4d u_min(params_.aT_min, -params_.omega_xy_max, -params_.omega_xy_max, -params_.omega_z_max);
    const Eigen::Vector4d u_max(params_.aT_max,  params_.omega_xy_max,  params_.omega_xy_max,  params_.omega_z_max);

    // 4. Two-stage solve: fast hard-constraint QP first; soft-slack fallback only if infeasible
    Eigen::VectorXd dU_sol;
    auto solve_qp = [&](bool with_slack) -> bool {
        const int n_var = with_slack ? (n_u + 1) : n_u;
        const int slack_idx = n_u;
        const int n_con = n_var + n_tilt_rows + n_sfc_rows;

        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n_var, n_var);
        Eigen::VectorXd g = Eigen::VectorXd::Zero(n_var);
        H.topLeftCorner(n_u, n_u) = H_u;
        g.head(n_u) = g_u;
        if (with_slack) {
            H(slack_idx, slack_idx) = 2.0 * params_.sfc_slack_weight;
            g(slack_idx) = 5000.0;
        }

        Eigen::VectorXd lower = Eigen::VectorXd::Constant(n_con, -OsqpEigen::INFTY);
        Eigen::VectorXd upper = Eigen::VectorXd::Constant(n_con,  OsqpEigen::INFTY);

        std::vector<Eigen::Triplet<double>> triplets;
        triplets.reserve(n_var + (n_tilt_rows + n_sfc_rows) * (n_u / 2 + 1));

        for (int k = 0; k < N; ++k) {
            const Eigen::Vector4d u_nom = nom_u_[k].toVector();
            for (int j = 0; j < 4; ++j) {
                const int idx = 4 * k + j;
                triplets.emplace_back(idx, idx, 1.0);
                lower(idx) = u_min(j) - u_nom(j);
                upper(idx) = u_max(j) - u_nom(j);
            }
        }
        if (with_slack) {
            triplets.emplace_back(slack_idx, slack_idx, 1.0);
            lower(slack_idx) = 0.0;
            upper(slack_idx) = OsqpEigen::INFTY;
        }

        int row = n_var;

        // Attitude tilt constraints: -lim <= theta_free + g_row * dU <= +lim
        // Anchor relaxation strictly to current state x0_ tilt (never to rolled-out theta_free)
        // so the constraint can never ratchet outward!
        if (use_tilt_con) {
            const Eigen::Matrix3d R_yaw0 = Eigen::AngleAxisd(goal_yaw_[0], Eigen::Vector3d::UnitZ()).toRotationMatrix();
            const Eigen::Vector3d theta0 = ommcp::So3Log(R_yaw0.transpose() * x0_.R);
            for (int i = 1; i <= N; ++i) {
                const double yaw_d = goal_yaw_[i - 1];
                const Eigen::Matrix3d R_yaw = Eigen::AngleAxisd(yaw_d, Eigen::Vector3d::UnitZ()).toRotationMatrix();
                const Eigen::Vector3d theta_free = ommcp::So3Log(R_yaw.transpose() * nom_x_[i].R)
                                                 + (Phi[i] * delta_x0).segment<3>(6);
                for (int axis = 0; axis < 2; ++axis) {
                    const Eigen::RowVectorXd g_row = Gamma[i].row(6 + axis);
                    if (g_row.cwiseAbs().maxCoeff() < 1e-9) continue;
                    const double lim = std::max(params_.max_tilt_rad, std::abs(theta0(axis)));
                    lower(row) = -lim - theta_free(axis);
                    upper(row) =  lim - theta_free(axis);
                    for (int c = 0; c < n_u; ++c) {
                        if (std::abs(g_row(c)) > 1e-12) triplets.emplace_back(row, c, g_row(c));
                    }
                    ++row;
                }
            }
        }

        // SFC corridor halfspaces on predicted positions i = 1..N
        for (int k = 0; k < N; ++k) {
            const auto& pl = planes_[k];
            if (pl.rows() == 0) continue;

            const Eigen::MatrixXd Gamma_p = Gamma[k + 1].topRows<3>();
            const Eigen::Vector3d p_free = nom_x_[k + 1].p + (Phi[k + 1] * delta_x0).head<3>();

            const Eigen::MatrixXd C = pl.leftCols<3>();
            const Eigen::VectorXd D = pl.col(3);
            const Eigen::MatrixXd A_blk = C * Gamma_p;

            for (int r = 0; r < pl.rows(); ++r) {
                if (A_blk.row(r).cwiseAbs().maxCoeff() < 1e-9) continue;
                const double norm_c = C.row(r).norm();
                const double rhs = -D(r) - params_.corridor_margin * norm_c - C.row(r).dot(p_free);
                upper(row) = rhs;
                for (int c = 0; c < n_u; ++c) {
                    const double val = A_blk(r, c);
                    if (std::abs(val) > 1e-12) {
                        triplets.emplace_back(row, c, val);
                    }
                }
                if (with_slack) {
                    triplets.emplace_back(row, slack_idx, -1.0);
                }
                ++row;
            }
        }

        const int active_con = row;
        lower.conservativeResize(active_con);
        upper.conservativeResize(active_con);

        Eigen::SparseMatrix<double> H_sparse = H.sparseView();
        Eigen::SparseMatrix<double> A_sparse(active_con, n_var);
        A_sparse.setFromTriplets(triplets.begin(), triplets.end());

        OsqpEigen::Solver solver;
        solver.settings()->setVerbosity(false);
        solver.settings()->setWarmStart(true);
        solver.settings()->setMaxIteration(params_.max_iter);
        solver.settings()->setAbsoluteTolerance(params_.eps_abs);
        solver.settings()->setRelativeTolerance(params_.eps_rel);

        solver.data()->setNumberOfVariables(n_var);
        solver.data()->setNumberOfConstraints(active_con);

        bool solved = solver.data()->setHessianMatrix(H_sparse)
                   && solver.data()->setGradient(g)
                   && solver.data()->setLinearConstraintsMatrix(A_sparse)
                   && solver.data()->setLowerBound(lower)
                   && solver.data()->setUpperBound(upper)
                   && solver.initSolver();

        if (solved) {
            const auto exit_flag = solver.solveProblem();
            const auto status = solver.getStatus();
            solved = (exit_flag == OsqpEigen::ErrorExitFlag::NoError) &&
                     (status == OsqpEigen::Status::Solved || status == OsqpEigen::Status::SolvedInaccurate);
            if (solved) {
                dU_sol = solver.getSolution().head(n_u);
            }
        }
        return solved;
    };

    bool ok = solve_qp(false);
    if (!ok && n_sfc_rows > 0 && params_.sfc_slack_weight > 0.0) {
        ok = solve_qp(true);
    }

    if (ok) {
        const Eigen::VectorXd& dU = dU_sol;
        opt_x_[0] = x0_;
        double max_viol = -1e9;
        bool has_planes = false;
        for (int k = 0; k < N; ++k) {
            Eigen::Vector4d u_cmd = nom_u_[k].toVector() + dU.segment<4>(4 * k);
            u_cmd = u_cmd.cwiseMax(u_min).cwiseMin(u_max);
            opt_u_[k] = ommcp::QuadInput::fromVector(u_cmd);
            opt_x_[k + 1] = ommcp::QuadrotorStep(opt_x_[k], opt_u_[k], MPC_STEP);

            const auto& pl = planes_[k];
            for (int r = 0; r < pl.rows(); ++r) {
                has_planes = true;
                const double v = pl(r, 0) * opt_x_[k + 1].p.x()
                               + pl(r, 1) * opt_x_[k + 1].p.y()
                               + pl(r, 2) * opt_x_[k + 1].p.z()
                               + pl(r, 3);
                if (v > max_viol) max_viol = v;
            }
        }
        last_max_violation_ = has_planes ? std::max(0.0, max_viol) : 0.0;
        has_prev_solution_ = true;
        last_applied_u_ = opt_u_[0].toVector();
        has_last_applied_u_ = true;
    }

    // Clear per-cycle SFC planes just like IPC's MPCPlannerClass::Run()
    ClearFSC();

    const auto t1 = std::chrono::steady_clock::now();
    last_solve_time_ms_ = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return ok;
}

void ManifoldMPCClass::GetOptimCTBR(double& aT, Eigen::Vector3d& omega, int step) const {
    if (!has_prev_solution_) {
        aT = 9.81;
        omega.setZero();
        return;
    }
    const int idx = std::max(0, std::min(step, MPC_HORIZON - 1));
    aT = opt_u_[idx].aT;
    omega = opt_u_[idx].omega;
}

void ManifoldMPCClass::GetPredictedState(Eigen::Vector3d& p,
                                         Eigen::Vector3d& v,
                                         Eigen::Matrix3d& R,
                                         int step) const {
    const int idx = std::max(0, std::min(step, MPC_HORIZON));
    p = opt_x_[idx].p;
    v = opt_x_[idx].v;
    R = opt_x_[idx].R;
}
