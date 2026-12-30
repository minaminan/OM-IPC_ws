#include "manifold_mpc.h"
#include "manifold_ops.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numeric>
#include <vector>

#define CHECK(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " " #cond << "\n"; \
            std::exit(1);                                                         \
        }                                                                         \
    } while (0)

using namespace ommcp;

static void TestSo3AndManifoldOps() {
    std::vector<Eigen::Vector3d> phis = {
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(1e-9, -2e-9, 3e-9),
        Eigen::Vector3d(0.2, -0.1, 0.3),
        Eigen::Vector3d(-0.6, 0.45, -0.8),
    };
    for (const auto& phi : phis) {
        const Eigen::Matrix3d R = So3Exp(phi);
        CHECK((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() < 1e-12);
        CHECK(std::abs(R.determinant() - 1.0) < 1e-12);
        const Eigen::Vector3d phi_rec = So3Log(R);
        CHECK((phi_rec - phi).norm() < 1e-10);
    }

    QuadState x_ref;
    x_ref.p = Eigen::Vector3d(1.0, -2.0, 1.5);
    x_ref.v = Eigen::Vector3d(0.5, 0.2, -0.1);
    x_ref.R = So3Exp(Eigen::Vector3d(0.25, -0.3, 0.5));

    Vec9d dx;
    dx << 0.1, -0.2, 0.05, -0.3, 0.15, 0.2, 0.12, -0.08, 0.2;
    const QuadState x = Boxplus(x_ref, dx);
    const Vec9d dx_rec = Boxminus(x, x_ref);
    CHECK((dx_rec - dx).norm() < 1e-10);

    std::cout << "[PASS] TestSo3AndManifoldOps\n";
}

static void TestLinearizationFiniteDiff() {
    struct TestCase {
        const char* name;
        QuadState x;
        QuadInput u;
        double dt;
    };

    std::vector<TestCase> cases;
    {
        TestCase c{"hover", QuadState(), QuadInput{9.81, Eigen::Vector3d::Zero()}, 0.05};
        c.x.p = Eigen::Vector3d(0.0, 0.0, 1.0);
        cases.push_back(c);
    }
    {
        TestCase c{"tilted_and_rotating", QuadState(), QuadInput{13.5, Eigen::Vector3d(0.7, -0.45, 0.3)}, 0.05};
        c.x.p = Eigen::Vector3d(0.2, -0.1, 1.2);
        c.x.v = Eigen::Vector3d(1.2, -0.5, 0.3);
        c.x.R = So3Exp(Eigen::Vector3d(0.4, -0.25, 0.2));
        cases.push_back(c);
    }
    {
        TestCase c{"large_yaw_and_rate", QuadState(), QuadInput{7.2, Eigen::Vector3d(-1.1, 0.9, -0.8)}, 0.05};
        c.x.p = Eigen::Vector3d(-1.0, 2.0, 0.8);
        c.x.v = Eigen::Vector3d(-0.8, 1.4, -0.2);
        c.x.R = So3Exp(Eigen::Vector3d(-0.3, 0.35, 1.2));
        cases.push_back(c);
    }

    const double eps = 1e-6;
    for (const auto& tc : cases) {
        Mat9d F_ana;
        Mat9x4d G_ana;
        LinearizeErrorDynamics(tc.x, tc.u, tc.dt, F_ana, G_ana);

        const Vec9d e0 = NonlinearErrorStep(Vec9d::Zero(), Eigen::Vector4d::Zero(), tc.x, tc.u, tc.dt);
        CHECK(e0.norm() < 1e-12);

        Mat9d F_num = Mat9d::Zero();
        for (int j = 0; j < 9; ++j) {
            Vec9d dx = Vec9d::Zero();
            dx(j) = eps;
            const Vec9d ep = NonlinearErrorStep( dx, Eigen::Vector4d::Zero(), tc.x, tc.u, tc.dt);
            const Vec9d em = NonlinearErrorStep(-dx, Eigen::Vector4d::Zero(), tc.x, tc.u, tc.dt);
            F_num.col(j) = (ep - em) / (2.0 * eps);
        }

        Mat9x4d G_num = Mat9x4d::Zero();
        for (int j = 0; j < 4; ++j) {
            Eigen::Vector4d du = Eigen::Vector4d::Zero();
            du(j) = eps;
            const Vec9d ep = NonlinearErrorStep(Vec9d::Zero(),  du, tc.x, tc.u, tc.dt);
            const Vec9d em = NonlinearErrorStep(Vec9d::Zero(), -du, tc.x, tc.u, tc.dt);
            G_num.col(j) = (ep - em) / (2.0 * eps);
        }

        const double err_F = (F_ana - F_num).lpNorm<Eigen::Infinity>();
        const double err_G = (G_ana - G_num).lpNorm<Eigen::Infinity>();
        std::cout << "  [" << tc.name << "] max|F_ana - F_num|=" << err_F
                  << ", max|G_ana - G_num|=" << err_G << "\n";
        CHECK(err_F < 1e-6);
        CHECK(err_G < 1e-6);
    }
    std::cout << "[PASS] TestLinearizationFiniteDiff\n";
}

static Eigen::Matrix<double, 6, 4> MakeBoxPlanes(const Eigen::Vector3d& low,
                                                 const Eigen::Vector3d& upp) {
    // A*x + B*y + C*z + D <= 0
    Eigen::Matrix<double, 6, 4> pl;
    pl.row(0) <<  1,  0,  0, -upp.x();
    pl.row(1) << -1,  0,  0,  low.x();
    pl.row(2) <<  0,  1,  0, -upp.y();
    pl.row(3) <<  0, -1,  0,  low.y();
    pl.row(4) <<  0,  0,  1, -upp.z();
    pl.row(5) <<  0,  0, -1,  low.z();
    return pl;
}

static void TestClosedLoopHoverAndCorridor() {
    ManifoldMPCParams params;
    params.horizon = 15;
    params.step = 0.05;
    ManifoldMPCClass mpc(params);

    // 1. Hover recovery from perturbed state
    QuadState x;
    x.p = Eigen::Vector3d(0.4, -0.35, 1.3);
    x.v = Eigen::Vector3d(-0.2, 0.3, -0.1);
    x.R = So3Exp(Eigen::Vector3d(0.25, -0.2, 0.3));
    const Eigen::Vector3d goal(0.0, 0.0, 1.0);

    const double control_dt = 0.01;
    const double sim_dt = 0.002;
    const int n_sub = 5;
    int infeasible = 0;

    for (int step = 0; step < 300; ++step) {
        mpc.SetStatus(x.p, x.v, x.R);
        for (int k = 0; k < mpc.MPC_HORIZON; ++k) {
            mpc.SetGoal(goal, Eigen::Vector3d::Zero(), 0.0, k);
        }
        bool ok = mpc.Run();
        if (!ok) ++infeasible;
        QuadInput u;
        mpc.GetOptimCTBR(u.aT, u.omega, 0);
        for (int s = 0; s < n_sub; ++s) {
            x = QuadrotorStep(x, u, sim_dt);
        }
    }
    const double hover_err = (x.p - goal).norm();
    const double att_err = So3Log(x.R).norm();
    std::cout << "  [hover] final_pos_err=" << hover_err
              << " m, final_att_err=" << att_err << " rad, infeasible=" << infeasible << "\n";
    CHECK(infeasible == 0);
    CHECK(hover_err < 0.05);
    CHECK(att_err < 0.05);

    // 2. Box corridor constraint test (goal intentionally outside y <= 0.25)
    mpc.ResetNominal();
    x = QuadState();
    x.p = Eigen::Vector3d(0.0, 0.0, 1.0);
    const auto box = MakeBoxPlanes(Eigen::Vector3d(-1.0, -0.5, 0.5),
                                   Eigen::Vector3d( 3.0,  0.25, 1.8));
    double max_y = -1e9;
    std::vector<double> solve_ms;
    infeasible = 0;

    for (int step = 0; step < 250; ++step) {
        mpc.SetStatus(x.p, x.v, x.R);
        for (int k = 0; k < mpc.MPC_HORIZON; ++k) {
            mpc.SetGoal(Eigen::Vector3d(2.0, 0.8, 1.0), Eigen::Vector3d::Zero(), 0.0, k);
            mpc.SetFSC(box, k);
        }
        bool ok = mpc.Run();
        if (!ok) ++infeasible;
        solve_ms.push_back(mpc.LastSolveTimeMs());
        QuadInput u;
        mpc.GetOptimCTBR(u.aT, u.omega, 0);
        for (int s = 0; s < n_sub; ++s) {
            x = QuadrotorStep(x, u, sim_dt);
        }
        if (x.p.y() > max_y) max_y = x.p.y();
    }

    std::sort(solve_ms.begin(), solve_ms.end());
    const double mean_ms = std::accumulate(solve_ms.begin(), solve_ms.end(), 0.0) / solve_ms.size();
    const double p95_ms = solve_ms[static_cast<size_t>(0.95 * solve_ms.size())];
    const double max_ms = solve_ms.back();

    std::cout << "  [corridor] final_p=" << x.p.transpose()
              << ", max_y=" << max_y << " (limit 0.25), infeasible=" << infeasible
              << ", solve_ms mean=" << mean_ms << " p95=" << p95_ms << " max=" << max_ms << "\n";
    CHECK(infeasible == 0);
    CHECK(x.p.x() > 1.5);
    CHECK(max_y <= 0.27);  // Hard corridor respected within small discretization tolerance

    // 3. Step-jump corridor test (mimics IPC 3D Goal Set with 0.15m/step A* reference)
    mpc.ResetNominal();
    x = QuadState();
    x.p = Eigen::Vector3d(0.0, 0.0, 1.0);
    const auto corridor = MakeBoxPlanes(Eigen::Vector3d(-1.0, -1.1, 0.3),
                                        Eigen::Vector3d(12.0,  1.1, 2.5));
    double max_tilt = 0.0;
    double min_aT = 1e9;
    double max_abs_y = 0.0;
    infeasible = 0;

    for (int step = 0; step < 350; ++step) {
        mpc.SetStatus(x.p, x.v, x.R);
        const double x_cur = std::max(0.0, x.p.x());
        for (int k = 0; k < mpc.MPC_HORIZON; ++k) {
            const double x_g = std::min(10.0, x_cur + k * 0.15);
            const double v_g = (x_g < 10.0 && k < mpc.MPC_HORIZON - 1) ? 3.0 : 0.0;
            mpc.SetGoal(Eigen::Vector3d(x_g, 0.0, 1.0), Eigen::Vector3d(v_g, 0.0, 0.0), 0.0, k);
            mpc.SetFSC(corridor, k);
        }
        bool ok = mpc.Run();
        if (!ok) ++infeasible;
        QuadInput u;
        mpc.GetOptimCTBR(u.aT, u.omega, 0);
        if (u.aT < min_aT) min_aT = u.aT;
        for (int s = 0; s < n_sub; ++s) {
            x = QuadrotorStep(x, u, sim_dt);
        }
        const double tilt = std::acos(std::max(-1.0, std::min(1.0, x.R(2, 2))));
        if (tilt > max_tilt) max_tilt = tilt;
        if (std::abs(x.p.y()) > max_abs_y) max_abs_y = std::abs(x.p.y());
    }
    std::cout << "  [step_jump_corridor] final_p=" << x.p.transpose()
              << ", max_tilt=" << max_tilt << " rad, min_aT=" << min_aT
              << ", max_abs_y=" << max_abs_y << ", infeasible=" << infeasible << "\n";
    CHECK(infeasible == 0);
    CHECK(max_tilt < 0.75);
    CHECK(min_aT > 5.0);
    CHECK(max_abs_y < 0.2);
    CHECK(x.p.x() > 5.0);
    std::cout << "[PASS] TestClosedLoopHoverAndCorridor\n";
}

int main() {
    TestSo3AndManifoldOps();
    TestLinearizationFiniteDiff();
    TestClosedLoopHoverAndCorridor();
    std::cout << "ALL MANIFOLD MPC UNIT TESTS PASSED.\n";
    return 0;
}
