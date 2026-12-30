#ifndef PLANNER_H
#define PLANNER_H

#include <ros/ros.h>
#include <ros/package.h>

#include <ctime>
#include <fstream>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <tf/tf.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/RCIn.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/crop_box.h>

#include "../include/astar.h"
#include "../include/manifold_mpc.h"
#include "../include/local_astar.h"

enum UAVMode_e {
    Manual  = 0,
    Hover   = 1,
    Takeoff = 2,
    Land    = 3,
    Command = 4
};

// event 列的位定义（按位或，可同时置多位）
enum LogEvent_e {
    EV_NEW_GOAL       = 1 << 0,  // 收到新目标点
    EV_REPLAN         = 1 << 1,  // 剩余路径被障碍阻塞，触发重规划
    EV_MPC_INFEASIBLE = 1 << 2,  // MPC/QP 求解失败
    EV_THRUST_SAT     = 1 << 3,  // 推力指令超出 [0.08, 0.9]
    EV_RATE_SAT       = 1 << 4,  // 机体角速度指令超过 rate_limit
    EV_TRACK_ERR      = 1 << 5,  // 跟踪误差超过 track_err_limit
    EV_OUT_SFC        = 1 << 6   // 当前位置不在已生成的安全走廊内
};

class PlannerClass {
public:
    // PlannerClass() {}
    PlannerClass(ros::NodeHandle &nh) {
        // load param
        double freq;
        nh.param("/om_ipc_node/simulation", simu_flag_, true);
        nh.param("/om_ipc_node/perfect_simu", perfect_simu_flag_, false);
        nh.param("/om_ipc_node/frequency", freq, 100.0);
        nh.param("/om_ipc_node/ctrl_delay", ctrl_delay_, 0.1);
        nh.param("/om_ipc_node/odom_timeout", odom_timeout_, 0.5);
        nh.param("/om_ipc_node/sfc_dis", sfc_dis_, 0.1);
        nh.param("/om_ipc_node/thrust_limit", thrust_limit_, 0.5);
        nh.param("/om_ipc_node/hover_esti", hover_esti_flag_, true);
        nh.param("/om_ipc_node/hover_perc", hover_perc_, 0.23);
        nh.param("/om_ipc_node/yaw_ctrl_flag", yaw_ctrl_flag_, false);
        nh.param("/om_ipc_node/yaw_gain", yaw_gain_, 0.1);
        // 实验日志参数
        std::string home = getenv("HOME") ? getenv("HOME") : std::string(".");
        nh.param<std::string>("/om_ipc_node/log_dir", log_dir_, home + "/.ros/om_ipc_logs");
        nh.param<std::string>("/om_ipc_node/run_tag", run_tag_, std::string("run"));
        nh.param("/om_ipc_node/rate_limit", rate_limit_, 3.0);
        nh.param("/om_ipc_node/track_err_limit", track_err_limit_, 0.25);
        nh.param("/om_ipc_node/goal_x", goal_p_.x(), 0.0);
        nh.param("/om_ipc_node/goal_y", goal_p_.y(), 0.0);
        nh.param("/om_ipc_node/goal_z", goal_p_.z(), 1.0);
        default_goal_z_ = goal_p_.z();
        nh.param("/om_ipc_node/min_goal_z", min_goal_z_, 0.5);
        hover_p_ = goal_p_;
        Eigen::Vector3d map_size, map_low, map_upp;
        nh.param("/om_ipc_node/astar/resolution", resolution_, 0.1);
        nh.param("/om_ipc_node/astar/map_x_size", map_size.x(), 10.0);
        nh.param("/om_ipc_node/astar/map_y_size", map_size.y(), 10.0);
        nh.param("/om_ipc_node/astar/map_z_size", map_size.z(), 5.0);
        nh.param("/om_ipc_node/astar/expand_dyn", expand_dyn_, 0.25);
        nh.param("/om_ipc_node/astar/expand_fix", expand_fix_, 0.25);
        map_low << -map_size.x()/2.0, -map_size.y()/2.0, 0;
        map_upp <<  map_size.x()/2.0,  map_size.y()/2.0, map_size.z();
        map_upp_ = map_upp;
        nh.param("/om_ipc_node/fsm/ref_dis", ref_dis_, 1);
        nh.param("/om_ipc_node/fsm/path_dis", path_dis_, 0.1);

        // instantiation
        odom_p_ << 0, 0, 1;
        Gravity_ << 0, 0, 9.81;
        odom_v_.setZero();
        odom_a_.setZero();
        imu_a_.setZero();
        imu_a_body_ << 0.0, 0.0, 9.81;
        odom_q_ = Eigen::Quaterniond::Identity();
        if (simu_flag_) {
            thrust_ = hover_perc_;
            mode_ = Command;
        } else {
            thrust_ = hover_perc_;
            mode_ = Manual;
            if (thrust_limit_ < hover_perc_ + 0.1) {
                ROS_WARN("[OM-IPC SAFETY] Real-flight mode (simulation=false) has thrust_limit=%.2f near/below hover_perc=%.2f! Please check YAML.",
                         thrust_limit_, hover_perc_);
            }
        }
        thr2acc_ = 9.81 / thrust_;

        mpc_   = std::make_shared<ManifoldMPCClass>(nh);
        local_astar_ = std::make_shared<LoaclAstarClass>();
        local_astar_->InitMap(resolution_, map_low, map_upp);
        // local_astar_->InitMap(resolution_, Eigen::Vector3d(-5, -5, 0), Eigen::Vector3d(5, 5, 3));

        // ros topic
        astar_pub_ = nh.advertise<visualization_msgs::Marker>("astar_path", 1);
        gird_map_pub_ = nh.advertise<sensor_msgs::PointCloud2>("grid_map", 1);
        cmd_pub_ = nh.advertise<quadrotor_msgs::PositionCommand>("cmd", 1);
        mpc_path_pub_ = nh.advertise<nav_msgs::Path>("mpc_path", 1);
        sfc_pub_ = nh.advertise<visualization_msgs::MarkerArray>("sfc", 1);
        px4ctrl_pub_ = nh.advertise<mavros_msgs::AttitudeTarget>("px4ctrl", 1);
        goal_pub_ = nh.advertise<geometry_msgs::PoseStamped>("goal_pub", 1);

        local_pc_sub_ = nh.subscribe<sensor_msgs::PointCloud2>("local_pc", 1, &PlannerClass::LocalPcCallback, this, ros::TransportHints().tcpNoDelay());
        odom_sub_ = nh.subscribe<nav_msgs::Odometry>("odom", 1, &PlannerClass::OdomCallback, this, ros::TransportHints().tcpNoDelay());
        goal_sub_ = nh.subscribe<geometry_msgs::PoseStamped>("goal", 1, &PlannerClass::GoalCallback, this, ros::TransportHints().tcpNoDelay());
        imu_sub_ = nh.subscribe<sensor_msgs::Imu>("imu", 1, &PlannerClass::IMUCallback, this, ros::TransportHints().tcpNoDelay());
        rc_sub_ = nh.subscribe<mavros_msgs::RCIn>("rc_in", 1, &PlannerClass::RCInCallback, this, ros::TransportHints().tcpNoDelay());

        timer_ = nh.createTimer(ros::Duration(1.0/freq), &PlannerClass::TimerCallback, this, false, true);

        // ---- 日志：每次运行写独立文件，避免历史数据被 trunc 覆盖 ----
        mkdir(log_dir_.c_str(), 0755);   // 已存在时返回 EEXIST，直接忽略
        log_path_ = log_dir_ + "/" + run_tag_ + "_" + TimeStamp() + ".csv";
        write_time_.open(log_path_.c_str(), std::ios::out | std::ios::trunc);
        if (!write_time_.is_open()) {
            ROS_ERROR("[OM-IPC LOG] cannot open %s", log_path_.c_str());
        }
        ROS_INFO("\033[1;36m[OM-IPC LOG] time_consuming -> %s\033[0m", log_path_.c_str());
        log_times_.resize(5, 1);
        WriteLogHeader();
    }
    ~PlannerClass() {}

private:
    void AstarPublish(std::vector<Eigen::Vector3d>& nodes, uint8_t type, double scale) {
        visualization_msgs::Marker node_vis; 
        node_vis.header.frame_id = "world";
        node_vis.header.stamp = ros::Time::now();

        if (type == 0) {
            node_vis.ns = "astar_path";
            node_vis.color.a = 1.0;
            node_vis.color.r = 0.0;
            node_vis.color.g = 0.0;
            node_vis.color.b = 0.0;
        } else if (type == 1) {
            node_vis.ns = "floyd_path";
            node_vis.color.a = 1.0;
            node_vis.color.r = 1.0;
            node_vis.color.g = 0.0;
            node_vis.color.b = 0.0;
        } else if (type == 2) {
            node_vis.ns = "short_path";
            node_vis.color.a = 1.0;
            node_vis.color.r = 0.0;
            node_vis.color.g = 0.0;
            node_vis.color.b = 1.0;
        } else if (type == 3) {
            node_vis.ns = "set_points";
            node_vis.color.a = 1.0;
            node_vis.color.r = 0.0;
            node_vis.color.g = 1.0;
            node_vis.color.b = 0.0;
        }

        node_vis.type = visualization_msgs::Marker::CUBE_LIST;
        node_vis.action = visualization_msgs::Marker::ADD;
        node_vis.id = 0;
        node_vis.pose.orientation.x = 0.0;
        node_vis.pose.orientation.y = 0.0;
        node_vis.pose.orientation.z = 0.0;
        node_vis.pose.orientation.w = 1.0;
        
        node_vis.scale.x = scale;
        node_vis.scale.y = scale;
        node_vis.scale.z = scale;

        geometry_msgs::Point pt;
        for (int i = 0; i < int(nodes.size()); i++) {
            Eigen::Vector3d coord = nodes[i];
            pt.x = coord(0);
            pt.y = coord(1);
            pt.z = coord(2);
            node_vis.points.push_back(pt);
        }
        astar_pub_.publish(node_vis);
    }
    void CmdPublish(Eigen::Vector3d p_r, Eigen::Vector3d v_r, Eigen::Vector3d a_r, Eigen::Vector3d j_r) {
        quadrotor_msgs::PositionCommand msg;
        msg.header.frame_id = "world";
        msg.header.stamp    = ros::Time::now();
        msg.position.x      = p_r.x();
        msg.position.y      = p_r.y();
        msg.position.z      = p_r.z();
        msg.velocity.x      = v_r.x();
        msg.velocity.y      = v_r.y();
        msg.velocity.z      = v_r.z();
        msg.acceleration.x  = a_r.x();
        msg.acceleration.y  = a_r.y();
        msg.acceleration.z  = a_r.z();
        msg.jerk.x          = j_r.x();
        msg.jerk.y          = j_r.y();
        msg.jerk.z          = j_r.z();
        if (yaw_ctrl_flag_) {
            double yaw_error = yaw_r_ - yaw_;
            if (yaw_error >  M_PI) yaw_error -= M_PI * 2;
            if (yaw_error < -M_PI) yaw_error += M_PI * 2;
            msg.yaw     = yaw_ + yaw_error * 0.1;
            msg.yaw_dot = 0;
        } else {
            msg.yaw     = 0;
            msg.yaw_dot = 0;
        }
        cmd_pub_.publish(msg);
    }
    void MPCPathPublish(std::vector<Eigen::Vector3d> &pt) {
        nav_msgs::Path msg;
        msg.header.frame_id = "world";
        msg.header.stamp = ros::Time::now();
        for (int i = 0; i < pt.size(); i++) {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = pt[i].x();
            pose.pose.position.y = pt[i].y();
            pose.pose.position.z = pt[i].z();
            msg.poses.push_back(pose);
            // std::cout << "mpc path " << i << ": " << pt[i].transpose() << std::endl;
        }
        mpc_path_pub_.publish(msg);
    }
    static std::string TimeStamp(void) {
        char buf[32];
        std::time_t t = std::time(nullptr);
        std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&t));
        return std::string(buf);
    }
    void WriteLogHeader(void) {
        write_time_ << "mapping, replan, sfc, mpc, df, "
                    << "mpc_ok, sfc_calls, sfc_reuse, ex, ey, ez, min_obs, "
                    << "thrust_cmd, rate_max, dist_goal, event, "
                    << "sfc_total, replan_total, mpc_bad_total, sat_total, "
                    << "log_extra, cycle_total, nav, mode, rebuild, invalid_reason, "
                    << "cache_check, r_tube, sfc_gen, px, py, pz, vx, vy, vz, "
                    << "ref_x, ref_y, ref_z" << std::endl;
    }
    void WriteLogTime(void) {
        for (int i = 0; i < log_times_.size(); i++) {
            write_time_ << log_times_[i] << ", ";
            log_times_[i] = 0.0;
        }
        write_time_ << (mpc_ok_ ? 1 : 0) << ", "
                    << sfc_calls_cycle_ << ", "
                    << sfc_reuse_steps_ << ", "
                    << e_track_.x() << ", " << e_track_.y() << ", " << e_track_.z() << ", "
                    << min_obs_dist_ << ", "
                    << thrust_log_ << ", "
                    << rate_max_log_ << ", "
                    << dist_goal_ << ", "
                    << event_bits_ << ", "
                    << sfc_total_ << ", " << replan_total_ << ", "
                    << mpc_bad_total_ << ", " << sat_total_ << ", "
                    << log_extra_ms_ << ", "
                    << cycle_total_ms_ << ", "
                    << (nav_flag_ ? 1 : 0) << ", "
                    << (int)mode_ << ", "
                    << (sfc_calls_cycle_ > 0 ? 1 : 0) << ", "
                    << invalid_reason_ << ", "
                    << cache_check_ms_ << ", "
                    << r_tube_ << ", "
                    << sfc_gen_ms_ << ", "
                    << odom_p_.x() << ", " << odom_p_.y() << ", " << odom_p_.z() << ", "
                    << odom_v_.x() << ", " << odom_v_.y() << ", " << odom_v_.z() << ", "
                    << ref_p_.x() << ", " << ref_p_.y() << ", " << ref_p_.z()
                    << std::endl;
        // 每周期量清零（min_obs / 累计量 / 状态量保留）
        sfc_calls_cycle_ = 0;
        event_bits_ = 0;
        mpc_ok_ = true;
        log_extra_ms_ = 0.0;
        sfc_gen_ms_ = 0.0;
        sfc_reuse_steps_ = 0;
        cache_check_ms_ = 0.0;
        invalid_reason_ = 0;
    }
    
    bool estimateThrustModel(double est_aT)
    {
        if (hover_esti_flag_ == false) {
            thr2acc_ = 9.81 / hover_perc_;
            return true;
        }
        if (mode_ != Command) {
            P_ = 100.0;
            thr2acc_ = 9.81 / hover_perc_;
            return true;
        }
        // Reject implausible IMU shock spikes during real flight
        if (!std::isfinite(est_aT) || est_aT < 2.0 || est_aT > 30.0) {
            return false;
        }
        ros::Time t_now = ros::Time::now();
        if (timed_thrust_.empty()) return false;

        while (!timed_thrust_.empty()) {
            const std::pair<ros::Time, double> t_t = timed_thrust_.front();
            double delta_t = (t_now - t_t.first).toSec();
            if (delta_t > 1.0) {
                timed_thrust_.pop();
                continue;
            }
            if (delta_t < 0.035) {
                return false;
            }

            /* Recursive least squares algorithm with vanishing memory
             * Model: body-Z specific force est_aT = thr2acc * thr (tilt-invariant!) */
            double thr = t_t.second;
            timed_thrust_.pop();
            if (thr < 0.08) continue;
            double R = 0.3;
            double K = P_ / (P_ + R);
            thr2acc_ = thr2acc_ + K * (est_aT - thr * thr2acc_);
            P_ = (1.0 - K * thr) * P_;
            double hover_percentage = 9.81 / thr2acc_;
            if (hover_percentage > 0.85 || hover_percentage < 0.15) {
                thr2acc_ = hover_percentage > 0.85 ? 9.81 / 0.85 : thr2acc_;
                thr2acc_ = hover_percentage < 0.15 ? 9.81 / 0.15 : thr2acc_;
            }
            return true;
        }
        return false;
    }
    void AttitudeCtrlPub(const Eigen::Quaterniond &q, const double thrust, const ros::Time &stamp) {
        mavros_msgs::AttitudeTarget msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = std::string("FCU");
        msg.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ROLL_RATE |
                        mavros_msgs::AttitudeTarget::IGNORE_PITCH_RATE |
                        mavros_msgs::AttitudeTarget::IGNORE_YAW_RATE;
        msg.orientation.x = q.x();
        msg.orientation.y = q.y();
        msg.orientation.z = q.z();
        msg.orientation.w = q.w();
        msg.thrust = thrust;
        if (msg.thrust < 0.1) msg.thrust = 0.1;
        if (msg.thrust > 0.9) msg.thrust = 0.9;
        if (mode_ == Manual) msg.thrust = 0.05;
        if (!simu_flag_ && msg.thrust > thrust_limit_) msg.thrust = thrust_limit_;
        px4ctrl_pub_.publish(msg);
    }
    void BodyrateCtrlPub(const Eigen::Vector3d &rate, const double thrust, const ros::Time &stamp) {
        mavros_msgs::AttitudeTarget msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = std::string("FCU");
        msg.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE;
        msg.body_rate.x = rate.x();
        msg.body_rate.y = rate.y();
        msg.body_rate.z = rate.z();
        msg.thrust = thrust;
        if (msg.thrust < 0.08) msg.thrust = 0.08;
        if (msg.thrust > 0.9) msg.thrust = 0.9;
        if (mode_ == Manual) msg.thrust = 0.05;
        if (!simu_flag_ && msg.thrust > thrust_limit_) msg.thrust = thrust_limit_;
        px4ctrl_pub_.publish(msg);
    }

    void OdomCallback(const nav_msgs::OdometryConstPtr& msg);
    void GoalCallback(const geometry_msgs::PoseStampedConstPtr& msg);
    void IMUCallback(const sensor_msgs::ImuConstPtr& msg);
    void LocalPcCallback(const sensor_msgs::PointCloud2ConstPtr& msg);
    void RCInCallback(const mavros_msgs::RCInConstPtr& msg);

    void TimerCallback(const ros::TimerEvent &);

    void PathReplan(bool extend);
    void GeneratePolyOnPath();
    void GenerateAPolytope(Eigen::Vector3d p1, Eigen::Vector3d p2, Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, uint8_t index);

    ros::Timer      timer_;
    ros::Subscriber odom_sub_, goal_sub_, imu_sub_, local_pc_sub_, rc_sub_;
    ros::Publisher  gird_map_pub_, astar_pub_, cmd_pub_, sfc_pub_, mpc_path_pub_, px4ctrl_pub_, goal_pub_;
    ros::Time       odom_time_, last_odom_rx_time_, last_mpc_time_;
    std::mutex  odom_mutex_, goal_mutex_, cloud_mutex_, timer_mutex_, imu_mutex_,
                local_pc_mutex_, rc_mutex_, path_mutex_;

    UAVMode_e mode_;
    bool rc_reset_goal_flag_{false}, rc_land_flag_{false};

    bool simu_flag_, perfect_simu_flag_, pc_ctrl_flag_, hover_esti_flag_, yaw_ctrl_flag_;
    bool has_map_flag_{false}, has_odom_flag_{false}, replan_flag_{false}, new_goal_flag_{false}, goal_reached_{false}, path_reaches_goal_{true};
    double resolution_;
    double ctrl_delay_, odom_timeout_{0.5};
    double thrust_limit_, hover_perc_;
    double default_goal_z_{1.0}, min_goal_z_{0.5};
    double sfc_dis_, path_dis_, expand_dyn_, expand_fix_;
    int ref_dis_;
    int mpc_ctrl_index_;
    std::vector<Eigen::Vector3d> remain_nodes_;

    std::ofstream write_time_;
    std::vector<double> log_times_;

    // ---- 实验日志状态 ----
    std::string log_dir_, run_tag_, log_path_;
    double rate_limit_{3.0}, track_err_limit_{0.25};
    bool   mpc_ok_{true};
    int    sfc_calls_cycle_{0}, event_bits_{0};
    long   sfc_total_{0}, replan_total_{0}, mpc_bad_total_{0}, sat_total_{0};
    double min_obs_dist_{-1.0};
    double thrust_log_{0.0}, rate_max_log_{0.0}, dist_goal_{0.0}, log_extra_ms_{0.0};
    Eigen::Vector3d e_track_{Eigen::Vector3d::Zero()};

    // ---- 实验日志（阶段 0 增补）----
    // nav：本周期是否处于导航段（Command 且有 follow_path_）
    // sfc_reuse_steps：本周期复用覆盖的预测步数（阶段 1 起有效，当前恒 0）
    // invalid_reason：走廊缓存失效原因枚举（阶段 1 起有效，0=无）
    // cache_check：缓存有效性检查耗时 ms（阶段 1 起有效）
    // r_tube：本周期生效的安全管半径 m（阶段 4 起有效）
    // cycle_total：TimerCallback 全程耗时 ms
    // sfc_gen：GenerateAPolytope 内部累计耗时 ms（含所有调用与可视化）
    bool   nav_flag_{false};
    int    sfc_reuse_steps_{0}, invalid_reason_{0};
    double cache_check_ms_{0.0}, r_tube_{0.0}, cycle_total_ms_{0.0}, sfc_gen_ms_{0.0};
    Eigen::Vector3d ref_p_{Eigen::Vector3d::Zero()};

    Eigen::Vector3d goal_p_, hover_p_, map_upp_;
    Eigen::Vector3d odom_p_, odom_v_, odom_a_, imu_a_, imu_a_body_;
    Eigen::Vector3d odom_p_shared_, odom_v_shared_;
    Eigen::Quaterniond odom_q_, odom_q_shared_, u_q_;
    double yaw_{0}, yaw_shared_{0}, yaw_r_{0}, yaw_dot_r_{0}, yaw_gain_;

    Eigen::Vector3d rate_;
    int astar_index_{0};
    std::vector<Eigen::Vector3d> astar_path_;
    std::vector<Eigen::Vector3d> waypoints_;
    std::vector<Eigen::Vector3d> follow_path_;
    std::vector<Eigen::Vector3d> replan_path_;
    std::vector<Eigen::Vector3d> local_pc_;
    std::vector<Eigen::Vector3d> local_pc_buffer_[10];
    std::vector<Eigen::Vector3d> mpc_goals_;

    double thr2acc_;
    double thrust_;
    double P_{100.0};
    Eigen::Vector3d Gravity_;
    std::queue<std::pair<ros::Time, double>> timed_thrust_;

    std::deque<pcl::PointCloud<pcl::PointXYZ>> vec_cloud_;
    pcl::PointCloud<pcl::PointXYZ> static_map_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr static_cloud_;

    std::shared_ptr<LoaclAstarClass> local_astar_;
    std::shared_ptr<ManifoldMPCClass> mpc_;
};

#endif
