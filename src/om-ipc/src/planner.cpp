#include "planner.h"
#include "../include/polytope/emvp.hpp"

#define BACKWARD_HAS_DW 1
#include "backward.hpp"
namespace backward{
    backward::SignalHandling sh;
}

void PlannerClass::TimerCallback(const ros::TimerEvent &)
{
    std::unique_lock<std::mutex> timer_lock(timer_mutex_, std::try_to_lock);
    if (!timer_lock.owns_lock()) return;

    // 1. Atomic snapshot of latest odometry under odom_mutex_
    ros::Time last_odom_rx;
    bool has_odom = false;
    {
        std::lock_guard<std::mutex> lk(odom_mutex_);
        has_odom = has_odom_flag_;
        if (has_odom) {
            odom_p_ = odom_p_shared_;
            odom_v_ = odom_v_shared_;
            odom_q_ = odom_q_shared_;
            yaw_ = yaw_shared_;
            last_odom_rx = last_odom_rx_time_;
        }
    }
    if (!has_odom) return;

    // 2. Snapshot RC mode & deferred mode-switch actions under rc_mutex_
    UAVMode_e cur_mode = Command;
    bool do_rc_reset_goal = false;
    bool do_rc_land = false;
    {
        std::lock_guard<std::mutex> lk(rc_mutex_);
        cur_mode = mode_;
        do_rc_reset_goal = rc_reset_goal_flag_;
        do_rc_land = rc_land_flag_;
        rc_reset_goal_flag_ = false;
        rc_land_flag_ = false;
    }

    if (cur_mode == Manual) {
        BodyrateCtrlPub(Eigen::Vector3d(0,0,0), 0.05, ros::Time::now());
        return;
    }

    // 3. Real-flight odom watchdog: safe level hover if odom freezes/drops out
    const double odom_age = (ros::Time::now() - last_odom_rx).toSec();
    if (odom_timeout_ > 0.0 && odom_age > odom_timeout_) {
        ROS_ERROR_THROTTLE(1.0, "[OM-IPC SAFETY] Odometry timeout (%.2fs > %.2fs)! Publishing safe hover fallback.",
                           odom_age, odom_timeout_);
        mpc_->ResetNominal();
        BodyrateCtrlPub(Eigen::Vector3d::Zero(), hover_perc_, ros::Time::now());
        return;
    }

    if (do_rc_reset_goal) {
        {
            std::lock_guard<std::mutex> lk(goal_mutex_);
            goal_p_ = odom_p_;
            new_goal_flag_ = false;
        }
        {
            std::lock_guard<std::mutex> lk(path_mutex_);
            follow_path_.clear();
            astar_index_ = 0;
            goal_reached_ = false;
        }
        hover_p_ = odom_p_;
        mpc_->ResetNominal();
    }
    if (do_rc_land) {
        std::lock_guard<std::mutex> lk(goal_mutex_);
        goal_p_.z() = 0.0;
    }

    ros::Time t_start = ros::Time::now();

    // ---- 实验日志：本周期默认按"非导航段"记录，进入路径跟随后置位 ----
    nav_flag_ = false;
    ref_p_.setZero();

    // Snapshot goal & trigger flags safely
    Eigen::Vector3d active_goal;
    bool trigger_new_goal = false;
    bool trigger_replan = false;
    {
        std::lock_guard<std::mutex> lk(goal_mutex_);
        active_goal = goal_p_;
        if (new_goal_flag_) {
            trigger_new_goal = true;
            new_goal_flag_ = false;
        }
    }
    {
        std::lock_guard<std::mutex> lk(local_pc_mutex_);
        if (trigger_new_goal) {
            replan_flag_ = false;
        } else if (replan_flag_) {
            trigger_replan = true;
            replan_flag_ = false;
        }
    }

    if (cur_mode == Command) {
        if (trigger_new_goal) {
            PathReplan(true);
            event_bits_ |= EV_NEW_GOAL;
        } else if (trigger_replan) {
            PathReplan(false);
            event_bits_ |= EV_REPLAN;
        }
        log_times_[1] = (ros::Time::now() - t_start).toSec() * 1000.0;

        ros::Time sfc_start = ros::Time::now();
        if (follow_path_.size() > 0) { // follow A* path
            double min_dis = 10000.0;
            int nearest_idx = 0;
            for (int i = 0; i < (int)follow_path_.size(); i++) { // find the nearest point
                double dis = (odom_p_ - follow_path_[i]).norm();
                if (dis < min_dis) {
                    min_dis = dis;
                    nearest_idx = i;
                }
            }
            {
                std::lock_guard<std::mutex> lk(path_mutex_);
                astar_index_ = nearest_idx;
            }

            // ---- 实验日志：导航段与路径参考点（离线用 e_ref = 实际位置 - ref 标定 r_track）----
            nav_flag_ = true;
            ref_p_ = follow_path_[astar_index_];

            const double dist_to_end = (follow_path_.back() - odom_p_).norm();

            // Latch clean hover once arrived at the final goal (avoid LiDAR-noise replan drift)
            if (!goal_reached_ &&
                ((int)follow_path_.size() - astar_index_ <= ref_dis_ || dist_to_end < 0.40) &&
                dist_to_end < 0.35 && odom_v_.norm() < 0.35) {
                if (path_reaches_goal_ || follow_path_.size() == 1) {
                    {
                        std::lock_guard<std::mutex> lk(path_mutex_);
                        goal_reached_ = true;
                    }
                    hover_p_ = follow_path_.back();
                    ROS_INFO("\033[1;32m[OM-IPC] Goal reached! Hovering at (%.2f, %.2f, %.2f)\033[0m",
                             hover_p_.x(), hover_p_.y(), hover_p_.z());
                } else {
                    std::lock_guard<std::mutex> lk(local_pc_mutex_);
                    replan_flag_ = true;
                }
            } else if (goal_reached_ && (odom_p_ - hover_p_).norm() > 1.2) {
                // Disturbed far away from hover point: release lock and replan back
                {
                    std::lock_guard<std::mutex> lk(path_mutex_);
                    goal_reached_ = false;
                }
                std::lock_guard<std::mutex> lk(local_pc_mutex_);
                replan_flag_ = true;
            }

            if (goal_reached_) {
                ref_p_ = hover_p_;
                Eigen::Matrix<double, Eigen::Dynamic, 4> planes;
                GenerateAPolytope(hover_p_, hover_p_, planes, 0);
                if (!mpc_->IsInFSC(odom_p_, planes)) {
                    GenerateAPolytope(odom_p_, odom_p_, planes, 0);
                }
                for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                    mpc_->SetFSC(planes, i);
                }
                const double yaw_target = yaw_ctrl_flag_ ? yaw_r_ : 0.0;
                mpc_goals_.clear();
                for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                    mpc_->SetGoal(hover_p_, Eigen::Vector3d::Zero(), yaw_target, i);
                    mpc_goals_.push_back(hover_p_);
                }
                AstarPublish(mpc_goals_, 3, 0.1);
            } else {
                int goal_in_sfc = astar_index_;
                if ((int)follow_path_.size() - astar_index_ <= ref_dis_) { // near the end, find the sfc
                    goal_in_sfc = follow_path_.size();
                    Eigen::Matrix<double, Eigen::Dynamic, 4> planes;
                    bool line_free = false;
                    {
                        std::lock_guard<std::mutex> lk(local_pc_mutex_);
                        line_free = local_astar_->CheckLineObstacleFree(odom_p_, follow_path_.back());
                    }
                    if (dist_to_end > 1.5 && !line_free) {
                        {
                            std::lock_guard<std::mutex> lk(local_pc_mutex_);
                            replan_flag_ = true;
                        }
                        GenerateAPolytope(odom_p_, odom_p_, planes, 0);
                    } else if (dist_to_end > 0.15 && dist_to_end < 3.0 && line_free) {
                        GenerateAPolytope(odom_p_, follow_path_.back(), planes, 0);
                        if (!mpc_->IsInFSC(odom_p_, planes)) {
                            GenerateAPolytope(odom_p_, odom_p_, planes, 0);
                        }
                    } else {
                        GenerateAPolytope(odom_p_, odom_p_, planes, 0);
                    }
                    for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                        mpc_->SetFSC(planes, i);
                    }
                } else { // find the biggest and the longest sfc
                    Eigen::Matrix<double, Eigen::Dynamic, 4> planes, last_planes;
                    GenerateAPolytope(follow_path_[astar_index_], follow_path_[astar_index_], planes, 0);
                    last_planes = planes;
                    int init_num = 0;
                    if (mpc_->IsInFSC(odom_p_, planes) == false) { // if odom is not in initial sfc
                        init_num = (odom_p_ - follow_path_[astar_index_]).norm() / path_dis_ / ref_dis_;
                        ROS_INFO("\033[35m UAV is out sfc! init num is %d \033[0m", init_num);
                        event_bits_ |= EV_OUT_SFC;
                    }
                    int first_id = astar_index_, mpc_goal_index = 0;
                    for (int i = first_id+1; i < (int)follow_path_.size(); i++) { // find last pos in first sfc
                        if (mpc_->IsInFSC(follow_path_[i], planes)) {
                            first_id = i;
                            goal_in_sfc = i;
                        } else {
                            first_id -= 0.2 / path_dis_;
                            if (first_id < astar_index_) first_id = astar_index_;
                            break;
                        }
                    }
                    mpc_goal_index = (first_id - astar_index_) / ref_dis_ + init_num + 1;
                    assert(first_id >= astar_index_);
                    for (int i = init_num; i <= mpc_goal_index && i < mpc_->MPC_HORIZON; i++) {
                        mpc_->SetFSC(planes, i);
                    }
                    int end_index = first_id + (mpc_->MPC_HORIZON-mpc_goal_index) * ref_dis_;
                    if (end_index >= (int)follow_path_.size()) end_index = (int)follow_path_.size() - 1;
                    for (int i = end_index; i >= first_id && mpc_goal_index < mpc_->MPC_HORIZON - 1; i--) {
                        bool pt_and_line_free = false;
                        {
                            std::lock_guard<std::mutex> lk(local_pc_mutex_);
                            pt_and_line_free = local_astar_->CheckPoint(follow_path_[i]) &&
                                               local_astar_->CheckLineObstacleFree(follow_path_[first_id], follow_path_[i]);
                        }
                        if (!pt_and_line_free) continue;
                        i = i - 0.2 / path_dis_;
                        if (i <= first_id) break;
                        Eigen::Matrix<double, Eigen::Dynamic, 4> long_planes;
                        GenerateAPolytope(follow_path_[first_id], follow_path_[i], long_planes, 1);
                        if (long_planes.rows() > 0) {
                            for (int j = mpc_goal_index+1; j < mpc_->MPC_HORIZON; j++) {
                                mpc_->SetFSC(long_planes, j);
                            }
                            mpc_goal_index = mpc_->MPC_HORIZON;
                            for (int k = first_id; k < (int)follow_path_.size(); k++) {
                                if (mpc_->IsInFSC(follow_path_[k], long_planes)) goal_in_sfc = k;
                                else break;
                            }
                            break;
                        }
                    }
                    for (int i = mpc_goal_index+1; i < mpc_->MPC_HORIZON; i++) {
                        if (last_planes.rows() > 0) mpc_->SetFSC(last_planes, i);
                    }
                }

                // yaw target (computed before SetGoal; freeze near goal to avoid 180-deg flip on overshoot)
                const double dist_to_end_xy = (follow_path_.back().head<2>() - odom_p_.head<2>()).norm();
                if (astar_index_ < (int)follow_path_.size() - 0.3 / path_dis_ && dist_to_end_xy > 0.6) {
                    yaw_r_ = std::atan2(follow_path_.back().y()-odom_p_.y(), follow_path_.back().x()-odom_p_.x());
                }
                const double yaw_target = yaw_ctrl_flag_ ? yaw_r_ : 0.0;

                // MPC set goal (use pure path-tangent v_r; lock to zero-velocity hover near goal)
                mpc_goals_.clear();
                if (dist_to_end < 0.35) {
                    for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                        mpc_->SetGoal(follow_path_.back(), Eigen::Vector3d::Zero(), yaw_target, i);
                        mpc_goals_.push_back(follow_path_.back());
                    }
                } else {
                    Eigen::Vector3d last_p_ref = follow_path_[astar_index_];
                    for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                        int index = astar_index_ + (i + 1) * ref_dis_;
                        if (index >= goal_in_sfc) index = goal_in_sfc;
                        if (index >= (int)follow_path_.size()) index = (int)follow_path_.size() - 1;
                        Eigen::Vector3d v_r = (follow_path_[index] - last_p_ref) / mpc_->MPC_STEP;
                        if (index >= (int)follow_path_.size() - 1) v_r.setZero();
                        last_p_ref = follow_path_[index];

                        mpc_->SetGoal(follow_path_[index], v_r, yaw_target, i);
                        mpc_goals_.push_back(follow_path_[index]);
                    }
                }
                AstarPublish(mpc_goals_, 3, 0.1);
            }
        } else { // stay at initial position
            yaw_r_ = 0.0;
            for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                mpc_->SetGoal(active_goal, Eigen::Vector3d::Zero(), 0.0, i);
            }
        }
        log_times_[2] = (ros::Time::now() - sfc_start).toSec() * 1000.0;
    }

    if (cur_mode == Hover) {
        const double yaw_target = yaw_ctrl_flag_ ? yaw_r_ : 0.0;
        for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
            mpc_->SetGoal(active_goal, Eigen::Vector3d::Zero(), yaw_target, i);
        }
    }

    // Solve On-Manifold MPC + SFC directly in ENU (+Z up)
    ros::Time mpc_start = ros::Time::now();
    mpc_->SetStatus(odom_p_, odom_v_, odom_q_.toRotationMatrix());
    bool success_flag = mpc_->Run();
    log_times_[3] = (ros::Time::now() - mpc_start).toSec() * 1000.0;
    mpc_ok_ = success_flag;
    if (!success_flag) {
        event_bits_ |= EV_MPC_INFEASIBLE;
        mpc_bad_total_++;
    }

    double aT_opt = 9.81;
    Eigen::Vector3d omega_opt = Eigen::Vector3d::Zero();
    Eigen::Vector3d p_optimal = odom_p_;
    Eigen::Vector3d v_optimal = odom_v_;
    Eigen::Matrix3d R_optimal = odom_q_.toRotationMatrix();

    if (success_flag) {
        last_mpc_time_ = ros::Time::now();
        mpc_ctrl_index_ = std::max(0, static_cast<int>(ctrl_delay_ / mpc_->MPC_STEP));
        mpc_->GetOptimCTBR(aT_opt, omega_opt, mpc_ctrl_index_);
        mpc_->GetPredictedState(p_optimal, v_optimal, R_optimal, mpc_ctrl_index_ + 1);

        std::vector<Eigen::Vector3d> path;
        path.reserve(mpc_->MPC_HORIZON);
        for (int i = 1; i <= mpc_->MPC_HORIZON; i++) {
            Eigen::Vector3d p_k, v_k;
            Eigen::Matrix3d R_k;
            mpc_->GetPredictedState(p_k, v_k, R_k, i);
            path.push_back(p_k);
        }
        MPCPathPublish(path);
    } else {
        double delta_t = (ros::Time::now() - last_mpc_time_).toSec();
        if (delta_t >= mpc_->MPC_STEP) {
            mpc_ctrl_index_ += static_cast<int>(delta_t / mpc_->MPC_STEP);
            last_mpc_time_ = ros::Time::now();
        }
        if (mpc_ctrl_index_ < mpc_->MPC_HORIZON) {
            mpc_->GetOptimCTBR(aT_opt, omega_opt, mpc_ctrl_index_);
            mpc_->GetPredictedState(p_optimal, v_optimal, R_optimal, mpc_ctrl_index_ + 1);
        } else {
            // Exhausted previous plan: safe hover fallback
            aT_opt = 9.81;
            omega_opt.setZero();
            mpc_->ResetNominal();
        }
    }

    const Eigen::Vector3d a_world = aT_opt * (odom_q_ * Eigen::Vector3d::UnitZ()) - Gravity_;
    if (!perfect_simu_flag_) CmdPublish(odom_p_, v_optimal, a_world, Eigen::Vector3d::Zero());
    else CmdPublish(p_optimal, v_optimal, a_world, Eigen::Vector3d::Zero());

    // ---- 跟踪误差：MPC 预测位置与实际位置之差 ----
    e_track_ = odom_p_ - p_optimal;
    dist_goal_ = (odom_p_ - active_goal).norm();

    ros::Time df_start = ros::Time::now();
    double est_aT = 9.81;
    {
        std::lock_guard<std::mutex> lk(imu_mutex_);
        est_aT = imu_a_body_.z();
    }
    estimateThrustModel(est_aT);
    thrust_ = aT_opt / thr2acc_;
    rate_ = omega_opt;

    // ---- 执行侧诊断：记录发布前的原始指令并判定饱和 ----
    thrust_log_ = thrust_;
    rate_max_log_ = rate_.cwiseAbs().maxCoeff();
    if (thrust_log_ < 0.08 || thrust_log_ > 0.9) {
        event_bits_ |= EV_THRUST_SAT;
        sat_total_++;
    }
    if (rate_max_log_ > rate_limit_) {
        event_bits_ |= EV_RATE_SAT;
        sat_total_++;
    }
    if (e_track_.norm() > track_err_limit_) event_bits_ |= EV_TRACK_ERR;

    BodyrateCtrlPub(rate_, thrust_, ros::Time::now());

    timed_thrust_.push(std::pair<ros::Time, double>(ros::Time::now(), thrust_));
    while (timed_thrust_.size() > 100) {
        timed_thrust_.pop();
    }
    log_times_[4] = (ros::Time::now() - df_start).toSec() * 1000.0;

    // ---- 实验日志：本周期 TimerCallback 全程耗时（含五段分类之外的其余开销）----
    cycle_total_ms_ = (ros::Time::now() - t_start).toSec() * 1000.0;
    WriteLogTime();
}

void PlannerClass::GenerateAPolytope(Eigen::Vector3d p1, Eigen::Vector3d p2, Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, uint8_t index)
{
    // G10/G11 的走廊复用率由本计数与 sfc_reuse 列统计
    sfc_calls_cycle_++;
    sfc_total_++;
    // 精确统计多面体生成耗时（含可视化）：所有 return 路径经 RAII 自动累加
    const ros::Time sfc_gen_start = ros::Time::now();
    struct SfcGenGuard {
        const ros::Time& t0;
        double& acc;
        SfcGenGuard(const ros::Time& t, double& a) : t0(t), acc(a) {}
        ~SfcGenGuard() { acc += (ros::Time::now() - t0).toSec() * 1000.0; }
    } sfc_gen_guard(sfc_gen_start, sfc_gen_ms_);
    planes.resize(0, 4);
    ros::Time start_t = ros::Time::now();
    // Dynamically enclose both seed points (p1, p2) inside the bounding box so EMVP never fails with "ah, bh not in BD".
    const double xy_pad = 10.0;
    const double x_min = std::min(p1.x(), p2.x()) - xy_pad;
    const double x_max = std::max(p1.x(), p2.x()) + xy_pad;
    const double y_min = std::min(p1.y(), p2.y()) - xy_pad;
    const double y_max = std::max(p1.y(), p2.y()) + xy_pad;
    const double z_max = std::max(map_upp_.z() + 0.5, std::max(p1.z(), p2.z()) + 0.5);
    const double z_min = std::min(-0.5, std::min(p1.z(), p2.z()) - 0.5);

    Eigen::Matrix<double, 6, 4> bd;
    bd.setZero();
    bd(0, 0) =  1.0;
    bd(1, 0) = -1.0;
    bd(2, 1) =  1.0;
    bd(3, 1) = -1.0;
    bd(4, 2) =  1.0;
    bd(5, 2) = -1.0;
    bd(0, 3) = -x_max;
    bd(1, 3) =  x_min;
    bd(2, 3) = -y_max;
    bd(3, 3) =  y_min;
    bd(4, 3) = -z_max;
    bd(5, 3) =  z_min;

    // Snapshot point cloud under lock so EMVP never reads freed memory under AsyncSpinner
    std::vector<Eigen::Vector3d> pc_snap;
    {
        std::lock_guard<std::mutex> lk(local_pc_mutex_);
        pc_snap = local_pc_;
    }

    Polytope p;
    if (pc_snap.empty()) { // 障碍物点云为空，直接返回一个方块
        planes = bd;
        return;
    }
    Eigen::Map<const Eigen::Matrix<double, 3, -1, Eigen::ColMajor>> pp(pc_snap[0].data(), 3, pc_snap.size());

    bool success = emvp::emvp(bd, pp, p1, p2, p, sfc_dis_, false, 1);
    if (success) {
        if (index == 0) p.Visualize(sfc_pub_, "emvp", true);
        p.Visualize(sfc_pub_, "emvp", false);
        planes = p.GetPlanes();
    } else {
        p.Reset();
        if (index == 0) {
            planes = bd;
        }
    }
}

void PlannerClass::PathReplan(bool extend)
{
    replan_total_++;
    astar_path_.clear();
    waypoints_.clear();
    {
        std::lock_guard<std::mutex> lk(path_mutex_);
        follow_path_.clear();
        astar_index_ = 0;
        goal_reached_ = false;
    }

    Eigen::Vector3d goal_snap;
    {
        std::lock_guard<std::mutex> lk(goal_mutex_);
        goal_snap = goal_p_;
    }

    Eigen::Vector3d start_p, end_p;
    start_p = odom_p_;

    std::vector<Eigen::Vector3d> new_follow_path;
    bool search_flag = false;

    // Hold local_pc_mutex_ while mutating/searching local_astar_ so LocalPcCallback never races
    {
        std::lock_guard<std::mutex> lk(local_pc_mutex_);
        if (extend) {
            local_astar_->SetCenter(Eigen::Vector3d(odom_p_.x(), odom_p_.y(), 0.0));
        }
        local_astar_->setObsVector(local_pc_, expand_dyn_);

        bool add_goal_flag = false;
        end_p = goal_snap;
        double delta_x = goal_snap.x() - odom_p_.x();
        double delta_y = goal_snap.y() - odom_p_.y();
        if (std::fabs(delta_x) > map_upp_.x() || std::fabs(delta_y) > map_upp_.y()) {
            add_goal_flag = true;
            if (std::fabs(delta_x) > std::fabs(delta_y)) {
                end_p.x() = odom_p_.x() + (delta_x/std::fabs(delta_x)) * (map_upp_.x() - resolution_);
                end_p.y() = odom_p_.y() + ((map_upp_.x() - resolution_)/std::fabs(delta_x)) * delta_y;
            } else {
                end_p.x() = odom_p_.x() + ((map_upp_.y() - resolution_)/std::fabs(delta_y)) * delta_x;
                end_p.y() = odom_p_.y() + (delta_y/std::fabs(delta_y)) * (map_upp_.y() - resolution_);
            }
        }

        int point_num = 8;
        double r = expand_fix_ / 2;
        if (local_astar_->CheckStartEnd(start_p) == false) {
            ROS_INFO("\033[41;37m start point in obstacle \033[0m");
            const Eigen::Vector3d orig_start = start_p;
            while (r <= 3.0) {
                bool flag = false;
                double dis_min = 10000.0;
                Eigen::Vector3d best_pt = orig_start;
                for (int i = 0; i < point_num; i++) {
                    Eigen::Vector3d pt;
                    pt << orig_start.x() + r*sin(M_PI*2*i/point_num), orig_start.y() + r*cos(M_PI*2*i/point_num), orig_start.z();
                    double dis = (orig_start - pt).norm();
                    if (local_astar_->CheckStartEnd(pt) == true && dis < dis_min) {
                        dis_min = dis;
                        best_pt = pt;
                        flag = true;
                    }
                }
                if (flag) {
                    start_p = best_pt;
                    ROS_INFO("\033[1;32m Change start goal! %f %f %f\033[0m", start_p.x(), start_p.y(), start_p.z());
                    break;
                }
                r += expand_fix_ / 2;
            }
        }
        r = expand_fix_ / 2;
        if (local_astar_->CheckStartEnd(end_p) == false) {
            ROS_INFO("\033[41;37m end point in obstacle \033[0m");
            const Eigen::Vector3d orig_end = end_p;
            while (r <= 3.0) {
                bool flag = false;
                double dis_min = 10000.0;
                Eigen::Vector3d best_pt = orig_end;
                for (int i = 0; i < point_num; i++) {
                    Eigen::Vector3d pt;
                    pt << orig_end.x() + r*sin(M_PI*2*i/point_num), orig_end.y() + r*cos(M_PI*2*i/point_num), orig_end.z();
                    double dis = (orig_end - pt).norm();
                    if (local_astar_->CheckStartEnd(pt) == true && dis < dis_min) {
                        dis_min = dis;
                        best_pt = pt;
                        flag = true;
                    }
                }
                if (flag) {
                    end_p = best_pt;
                    ROS_INFO("\033[1;32m Change end goal! %f %f %f\033[0m", end_p.x(), end_p.y(), end_p.z());
                    break;
                }
                r += expand_fix_ / 2;
            }
        }

        search_flag = local_astar_->SearchPath(start_p, end_p);
        if (search_flag) {
            local_astar_->GetPath(astar_path_);
            local_astar_->FloydHandle(astar_path_, waypoints_);
            path_reaches_goal_ = !add_goal_flag;
            if (add_goal_flag && local_astar_->CheckPoint(goal_snap)) {
                waypoints_.push_back(goal_snap);
                path_reaches_goal_ = true;
            }
            for (int i = 0; i < (int)waypoints_.size() - 1; i++) {
                Eigen::Vector3d vector = waypoints_[i+1] - waypoints_[i];
                int num = vector.norm() / path_dis_;
                for (int j = 0; j < num; j++) {
                    Eigen::Vector3d pt = waypoints_[i] + vector * j / num;
                    new_follow_path.push_back(pt);
                }
            }
            new_follow_path.push_back(waypoints_.back());
        } else {
            ROS_INFO("\033[41;37m No path! Stay at current point! \033[0m");
            new_follow_path.push_back(odom_p_);
        }
        local_astar_->Reset();
    }

    {
        std::lock_guard<std::mutex> lk(path_mutex_);
        follow_path_ = new_follow_path;
        astar_index_ = 0;
        goal_reached_ = false;
    }

    if (search_flag) {
        AstarPublish(astar_path_, 0, 0.1);
        AstarPublish(waypoints_, 1, 0.1);
        AstarPublish(follow_path_, 2, path_dis_);
    }

    geometry_msgs::PoseStamped msg;
    msg.header.frame_id = "world";
    msg.header.stamp = ros::Time::now();
    msg.pose.position.x = follow_path_.back().x();
    msg.pose.position.y = follow_path_.back().y();
    msg.pose.position.z = follow_path_.back().z();
    goal_pub_.publish(msg);
}

void PlannerClass::GoalCallback(const geometry_msgs::PoseStampedConstPtr& msg)
{
    UAVMode_e cur_mode;
    {
        std::lock_guard<std::mutex> lk(rc_mutex_);
        cur_mode = mode_;
    }

    std::lock_guard<std::mutex> lk(goal_mutex_);
    static Eigen::Vector3d last_goal(1e9, 1e9, 1e9);
    Eigen::Vector3d new_goal(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

    if (last_goal != new_goal && cur_mode == Command) {
        // RViz 3D Nav Goal clicks on the XY ground plane send z ~= 0.0; preserve default cruise altitude
        const double target_z = (std::abs(msg->pose.position.z) < 0.1) ? default_goal_z_ : msg->pose.position.z;
        goal_p_ << msg->pose.position.x, msg->pose.position.y, target_z;
        if (goal_p_.z() > map_upp_.z() - 0.5) goal_p_.z() = map_upp_.z() - 0.5;
        if (goal_p_.z() < min_goal_z_) goal_p_.z() = min_goal_z_;
        new_goal_flag_ = true;
        ROS_INFO("\033[1;36m[OM-IPC] New goal set: (%.2f, %.2f, %.2f)\033[0m",
                 goal_p_.x(), goal_p_.y(), goal_p_.z());
    }
    last_goal = new_goal;
}

void PlannerClass::OdomCallback(const nav_msgs::OdometryConstPtr& msg)
{
    std::lock_guard<std::mutex> lk(odom_mutex_);
    odom_time_ = msg->header.stamp;
    last_odom_rx_time_ = ros::Time::now();
    odom_p_shared_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
    odom_v_shared_ << msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z;
    odom_q_shared_ = Eigen::Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                        msg->pose.pose.orientation.y, msg->pose.pose.orientation.z).normalized();
    if (perfect_simu_flag_) {
        odom_v_shared_.setZero();
    }
    yaw_shared_ = tf::getYaw(msg->pose.pose.orientation);
    has_odom_flag_ = true;
}

void PlannerClass::IMUCallback(const sensor_msgs::ImuConstPtr& msg)
{
    Eigen::Quaterniond q_snap;
    {
        std::lock_guard<std::mutex> lk(odom_mutex_);
        q_snap = has_odom_flag_ ? odom_q_shared_ : Eigen::Quaterniond::Identity();
    }
    std::lock_guard<std::mutex> lk(imu_mutex_);
    imu_a_body_ << msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z;
    // Transform body-frame specific force to world ENU via R_wb (NOT R_wb^T)
    imu_a_ = q_snap.toRotationMatrix() * imu_a_body_;
}

void PlannerClass::LocalPcCallback(const sensor_msgs::PointCloud2ConstPtr& msg)
{
    ros::Time now = ros::Time::now();

    Eigen::Vector3d cur_p;
    {
        std::lock_guard<std::mutex> lk(odom_mutex_);
        if (!has_odom_flag_) return;
        cur_p = odom_p_shared_;
    }

    // Run PCL cropping & downsampling locally before touching shared planner state
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    std::vector<Eigen::Vector3d> new_pc;
    {
        std::lock_guard<std::mutex> lk(cloud_mutex_);
        vec_cloud_.push_back(cloud);
        if (vec_cloud_.size() > 10) vec_cloud_.pop_front();
        static_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>());
        for (int i = 0; i < (int)vec_cloud_.size(); i++) *static_cloud_ += vec_cloud_[i];
        pcl::CropBox<pcl::PointXYZ> cb;
        cb.setMin(Eigen::Vector4f(cur_p.x() - (map_upp_.x()-0.5), cur_p.y() - (map_upp_.y()-0.5), 0.2, 1.0));
        cb.setMax(Eigen::Vector4f(cur_p.x() + (map_upp_.x()-0.5), cur_p.y() + (map_upp_.y()-0.5), map_upp_.z(), 1.0));
        cb.setInputCloud(static_cloud_);
        cb.filter(*static_cloud_);
        pcl::VoxelGrid<pcl::PointXYZ> vf;
        vf.setLeafSize(0.2, 0.2, 0.2);
        vf.setInputCloud(static_cloud_);
        vf.filter(static_map_);
        new_pc.reserve(static_map_.points.size());
        for (const auto &point : static_map_.points) {
            new_pc.push_back(Eigen::Vector3d(point.x, point.y, point.z));
        }
    }

    // Snapshot remaining path without holding local_pc_mutex_
    std::vector<Eigen::Vector3d> remain_path;
    {
        std::lock_guard<std::mutex> lk(path_mutex_);
        if (!follow_path_.empty() && !goal_reached_) {
            int start_idx = std::min(std::max(astar_index_, 0), (int)follow_path_.size() - 1);
            remain_path.assign(follow_path_.begin() + start_idx, follow_path_.end());
        }
    }

    {
        std::lock_guard<std::mutex> lk(local_pc_mutex_);
        local_pc_.swap(new_pc);
        local_astar_->SetCenter(Eigen::Vector3d(cur_p.x(), cur_p.y(), 0.0));
        local_astar_->setObsVector(local_pc_, expand_fix_);
        if (!remain_path.empty() && local_astar_->CheckPathFree(remain_path) == false) {
            replan_flag_ = true;
        }
        log_times_[0] = (ros::Time::now() - now).toSec() * 1000.0;

        ros::Time mm_start = ros::Time::now();
        if (local_pc_.empty()) {
            min_obs_dist_ = -1.0;
        } else {
            double d_min = 1e9;
            for (int i = 0; i < (int)local_pc_.size(); i++) {
                double d = (local_pc_[i] - cur_p).norm();
                if (d < d_min) d_min = d;
            }
            min_obs_dist_ = d_min;
        }
        log_extra_ms_ = (ros::Time::now() - mm_start).toSec() * 1000.0;
    }
}

void PlannerClass::RCInCallback(const mavros_msgs::RCInConstPtr& msg)
{
    std::lock_guard<std::mutex> lk(rc_mutex_);

    if (simu_flag_) {
        mode_ = Command;
        return;
    }

    if (msg->channels.size() <= 4) {
        return;
    }

    static UAVMode_e mode_last = Manual;
    static uint16_t takeoff_ch_last = 0;
    const uint16_t mode_ch = msg->channels[4];

    if (mode_ch < 1400 && mode_last != Manual) {
        mode_ = Manual;
        rc_reset_goal_flag_ = true;
        ROS_WARN("[OM-IPC FSM]: --> Manual.");
    } else if (mode_ch > 1650 && mode_ch < 1800 && mode_last != Command) {
        mode_ = Command;
        rc_reset_goal_flag_ = true;
        ROS_INFO("\033[1;32m[OM-IPC FSM]: Manual or Hover --> Command (holding current pos).\033[0m");
    } else if (mode_ == Command && mode_ch > 1850) {
        mode_ = Hover;
        rc_reset_goal_flag_ = true;
        ROS_INFO("\033[32m[OM-IPC FSM]: Command --> Hover.\033[0m");
    }

    if (msg->channels.size() > 10) {
        const uint16_t land_ch = msg->channels[10];
        if (mode_ == Hover && takeoff_ch_last < 1500 && land_ch > 1500) {
            rc_land_flag_ = true;
            ROS_WARN("[OM-IPC FSM]: Land triggered via RC ch10!");
        }
        takeoff_ch_last = land_ch;
    }
    mode_last = mode_;
}
