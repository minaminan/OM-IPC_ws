# OM-IPC_ws — 流形 MPC + 安全走廊（SFC）CTBR 闭环避障工程

本工作空间面向 **ENU (+Z 向上) 流形 MPC（On-Manifold MPC）+ EMVP 安全飞行走廊（SFC）** 闭环仿真，集成了 **A* 路径规划、局部建图、安全走廊生成、动态障碍物测试、`uav_sim` CTBR 闭环仿真与 RViz 可视化**。

---

## 一、工作空间结构

> 说明：ROS Catkin（REP-144）要求包名不含连字符 `-`，因此目录与启动文件使用 `om-ipc`，ROS 包名与节点/参数命名空间统一为 `om_ipc` / `om_ipc_node`。

```text
OM-IPC_ws/
├── src/
│   ├── om-ipc/                       # ROS 包名: om_ipc
│   │   ├── include/
│   │   │   ├── manifold_ops.h        # ENU (+Z 向上) SO(3) 与复合流形运算、误差雅可比
│   │   │   ├── manifold_mpc.h/.cpp   # 基于 OsqpEigen 的两阶段流形 MPC + SFC 求解器
│   │   │   ├── astar.h               # 栅格节点与基础数据结构
│   │   │   ├── local_astar.h/.cpp    # 局部占据栅格与 A* 搜索
│   │   │   └── polytope/             # EMVP 安全飞行走廊生成库
│   │   ├── src/
│   │   │   ├── main.cpp              # om_ipc_node 入口
│   │   │   └── planner.h/.cpp        # 主规划框架（直接输出 CTBR）
│   │   ├── launch/
│   │   │   ├── om-ipc.launch         # 常规仿真规划节点 + RViz (env.rviz)
│   │   │   ├── om-ipc_headless.launch# 无 GUI 规划节点（批量脚本测试）
│   │   │   ├── om-ipc_avoid.launch   # 动态障碍物 CTBR 闭环仿真 + RViz (fast_obs.rviz)
│   │   │   ├── gazebo_px4_sim.launch # Gazebo Classic 11 + PX4 SITL v1.14.3 + MAVROS + 桥接节点
│   │   │   └── om-ipc_gazebo.launch  # OM-IPC 规划控制节点（适配 Gazebo/PX4 SITL）
│   │   ├── config/
│   │   │   ├── param.yaml            # 常规场景与流形 MPC 参数
│   │   │   ├── param_avoid.yaml      # 动态避障场景参数
│   │   │   ├── param_gazebo.yaml     # Gazebo + PX4 iris SITL 参数（hover_perc=0.712, sfc_dis=0.45）
│   │   │   ├── env.rviz              # uav_sim 走廊/林地 RViz 配置
│   │   │   ├── fast_obs.rviz         # 动态避障 RViz 配置
│   │   │   ├── gazebo.rviz           # Gazebo 日常交互 RViz 配置（左侧 Displays 栏 + 3D 场景）
│   │   │   └── gazebo_demo.rviz      # Gazebo 录屏演示 RViz 配置（无侧边栏纯净 3D 视图）
│   │   ├── scripts/
│   │   │   └── px4_gazebo_bridge.py  # MAVROS(ENU位姿/世界系速度) + 3D LiDAR + .world 障碍物同步 + 自动 OFFBOARD/解锁
│   │   ├── gazebo/
│   │   │   ├── models/iris_om_ipc_lidar/ # 带 3D CPU 光线投射雷达（90x10 射线, ±30° 俯仰）的 PX4 iris 模型
│   │   │   └── worlds/
│   │   │       ├── om_ipc_obstacles.world # 圆柱走廊场景（关闭阴影提帧）
│   │   │       └── om_ipc_3d_demo.world   # 3D 立体避障场景（圆柱 + 低矮跨栏墙 + 高空过街横梁）
│   │   └── test/
│   │       ├── manifold_mpc_test.cpp # 纯 C++ 数值与闭环回归测试
│   │       └── fast_avoid.cpp        # 突现动态障碍物测试节点
│   └── uav_sim/                      # 四旋翼 CTBR 刚体仿真与地图/点云渲染
│       ├── quadrotor_msgs/
│       ├── test_interface/           # map_corridor.launch / map_random.launch (默认 use_bodyrate=true)
│       ├── uav_simulator/            # so3_quadrotor, local_sensing, map_generator, odom_visualization
│       ├── perfect_drone_sim/
│       └── rviz_plugins/             # Goal3DTool (RViz 按 G 下发 3D 目标点)
└── scripts/
    ├── setup_px4_gazebo_env.sh       # Gazebo Classic + PX4 SITL + OM-IPC 环境变量脚本
    ├── record_gazebo_rviz_demo.py    # Gazebo + RViz 防遮挡同屏录屏脚本（仿真时间对齐 30 FPS H.264 MP4）
    └── run_all_benchmarks.sh         # 一键 C++ 单测 + 4 场景无头回归基准
```

---

## 二、常用启动命令

### 1. 编译与纯 C++ 单元测试
```bash
source /opt/ros/noetic/setup.bash
cd /home/nan/OM-IPC_ws && catkin_make -j$(nproc)
/home/nan/OM-IPC_ws/devel/lib/om_ipc/manifold_mpc_test
```

### 2. 走廊避障仿真（带 RViz，`use_bodyrate` 已默认开启）
```bash
# 终端 1：启动仿真器与走廊地图
source /home/nan/OM-IPC_ws/devel/setup.bash
roslaunch test_interface map_corridor.launch

# 终端 2：启动 OM-IPC 规划节点与 RViz
source /home/nan/OM-IPC_ws/devel/setup.bash
roslaunch om_ipc om-ipc.launch
```

### 3. 复杂随机林地避障仿真（70 圆柱 / 220 密集林地）
```bash
# 终端 1（默认 70 圆柱林地）
source /home/nan/OM-IPC_ws/devel/setup.bash
roslaunch test_interface map_random.launch

# 或 140 圆柱 + 80 树枝密集林地：
roslaunch test_interface map_random.launch \
  map_config:=/home/nan/OM-IPC_ws/src/uav_sim/uav_simulator/map_generator/config/config.yaml

# 终端 2：启动 OM-IPC 规划节点与 RViz
source /home/nan/OM-IPC_ws/devel/setup.bash
roslaunch om_ipc om-ipc.launch
```

### 4. 动态障碍物避障仿真（CTBR 闭环 + `fast_avoid`）
```bash
source /home/nan/OM-IPC_ws/devel/setup.bash
roslaunch om_ipc om-ipc_avoid.launch rviz:=true obs_dis:=2.5
```

### 5. 一键无头批量回归测试
```bash
/home/nan/OM-IPC_ws/scripts/run_all_benchmarks.sh
```

### 6. Gazebo + PX4 SITL 真实动力学仿真
已配置 **Gazebo Classic 11.15.1 + PX4 SITL v1.14.3（EKF2 + 四电机 ODE 动力学 + 角速度内环）+ MAVROS + 3D LiDAR + OM-IPC** 闭环环境：

```bash
# 终端 1：加载 PX4 + Gazebo 环境变量并启动仿真器与桥接节点
source /home/nan/OM-IPC_ws/scripts/setup_px4_gazebo_env.sh
roslaunch om_ipc gazebo_px4_sim.launch gui:=true

# 终端 2：启动 OM-IPC 规划控制节点（自动流发 CTBR 指令，桥接节点会自动切 OFFBOARD 并解锁起飞至 1.2 m 悬停）
source /home/nan/OM-IPC_ws/scripts/setup_px4_gazebo_env.sh
roslaunch om_ipc om-ipc_gazebo.launch rviz:=true

# 终端 3（或在 RViz 中按 G 键点击目标）：下发 3D 目标点穿越障碍走廊
rostopic pub -1 /goal geometry_msgs/PoseStamped \
  "{header: {frame_id: 'world'}, pose: {position: {x: 12.5, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}"
```

**常用启动参数：**
- 无头运行 Gazebo（节省 GPU/CPU）：`gui:=false`
- 手动控制 OFFBOARD/解锁：`auto_arm_offboard:=false`
- 切换 3D 立体避障演示场景：`world:=$(find om_ipc)/gazebo/worlds/om_ipc_3d_demo.world`
- 切换纯净无侧边栏 RViz 视图：`rviz_config:=$(find om_ipc)/config/gazebo_demo.rviz`
- 切换其他 Gazebo 世界文件：`world:=/abs/path/to/custom.world`
- 切换带传感器模型：`sdf:=/abs/path/to/custom.sdf`

**一键录制 Gazebo + RViz 同屏汇报视频（换场景或换目标点直接复用）：**
```bash
# 先启动 Gazebo + OM-IPC（使用 gazebo_demo.rviz）后运行：
python3 /home/nan/OM-IPC_ws/scripts/record_gazebo_rviz_demo.py \
  --goals "6.2,-0.8,2.2;11.2,0.9,1.0;15.0,-0.7,2.3" \
  --output /home/nan/OM-IPC_ws/videos/om_ipc_3d_gazebo_rviz_demo.mp4 \
  --fps 30 --speed 1.0
```

**已验证的 Gazebo + PX4 SITL 往返闭环指标（`om_ipc_obstacles.world`，RViz 平面点击目标 `(12.5, 0.0, 0.0)` → 返回 `(1.0, 0.5, 0.0)`，自动保持巡航高度 `1.2 m`）：**

| 指标 | 实测结果 |
| --- | --- |
| QP 可行率 | **9177 / 9179 (99.98%)** |
| `out_sfc` / `ah, bh not in BD` 次数 | **0 / 0** |
| 真实 3D 雷达点云（过滤后） | 772–899 点/帧（已过滤 `iris` 机身 0.60 m 自遮挡与 0.35 m 以下地面） |
| 全程最小障碍距离 | **0.539 m**（往返绕行全部 4 根圆柱，`sfc_dis = 0.45 m > iris` 桨尖半径 `0.384 m`） |
| 往返到点悬停精度 | 去程 `(12.47, -0.05, 1.18) m`（`dist = 0.06 m`）；返程 `(1.15, 0.59, 1.12) m`（`dist = 0.19 m`，`v = 0.04 m/s`） |
| 峰值速度 | 2.28 m/s |
| MPC 求解耗时均值 | **2.19 ms** |

---

## 三、RViz 可视化说明

三个 RViz 配置文件（`env.rviz`、`fast_obs.rviz` 与 `gazebo.rviz`）均采用白色背景（`255; 255; 255`）主题与统一的无人机/轨迹渲染风格：
- **无人机显示**：通过 `odom_visualization`（`/odom_visualization/robot`）渲染原版 `yunque-M.dae` 3D 机体模型（`color/r=g=b=a=1.0`，`robot_scale=1.0`）；在 Gazebo 模式下由 `gazebo_px4_sim.launch` 自动启动并接入 `/gazebo_bridge/odom`。
- **地图与障碍显示**：
  - `env.rviz`：用于 `uav_sim`，显示全局点云（`/map_generator/global_cloud`）、局部感知点云（`/pcl_render_node/cloud`）与栅格地图（`/astar/grid_map`），采用浅灰→深蓝 Z 轴渐变。
  - `env_demo.rviz` + `scripts/record_rviz_demo.py`：面向论文/汇报录屏的纯净无侧栏全屏单 RViz 配置，订阅无地面可视化点云 `/map_generator/visual_cloud`（冷岩灰半透明）与实时局部雷达 `/pcl_render_node/cloud`（亮钴蓝），配合防遮挡 `GdkX11` 录屏器一键生成 1080p@30fps H.264 MP4（如 220 障碍物复杂随机林地 3D 连续避障视频 `videos/om_ipc_dense_forest_rviz_demo.mp4`）。
  - `gazebo.rviz`：用于 `om-ipc_gazebo.launch`，订阅 `px4_gazebo_bridge` 解析自 Gazebo `.world` 并与 `/gazebo/model_states` 实时同步的障碍物 `MarkerArray`（`/gazebo_bridge/world_obstacles`）、实时 3D 雷达点云（`/gazebo_bridge/local_pc`）、无人机 3D 模型（`/odom_visualization/robot`）、飞行轨迹（`/odom_visualization/path`）、SFC 走廊（`/mkr_arr`）、A* 路径（`/astar/path`）与 MPC 预测轨迹（`/mpc/path`）。
  - `fast_obs.rviz`：保留原版白色背景与显示样式，适配 `om-ipc_avoid.launch`。
- **目标点交互**：在 RViz 中按 `G` 键使用 `Goal3DTool` 直接单击 XY 地面（`z ≈ 0`）时，规划器会自动保持默认巡航高度（Gazebo 为 `1.2 m`），避免跌落贴地；如需指定其他高度，可按住鼠标左键拖动高度（受 `[min_goal_z, map_z_size - 0.5]` 保护）。

---

## 四、实飞安全与扩展性说明（面向创新点接入与实机部署）

1. **线程安全与实飞保护（已内置）**：
   - `main.cpp` 使用 `ros::AsyncSpinner(4)` 并发回调，[planner.cpp](src/om-ipc/src/planner.cpp) 已对 `odom`、`imu`、`goal`、`rc_in`、`local_pc/local_astar` 与 `follow_path` 实施完整互斥保护（无嵌套死锁）。
   - **里程计断流看门狗**：新增 `odom_timeout` 参数（默认 `0.5 s`），若 VIO/LIO/MAVROS 掉帧超时自动重置名义轨迹并输出水平悬停推力保护。
   - **IMU 与在线推力估计修复**：修正 `IMUCallback` 旋转矩阵方向（`R_wb` 而非 `R_wb^T`）与 `estimateThrustModel()` 队头过期时间戳读取逻辑，使用姿态无关的机体 Z 轴比力回归 `thr2acc`，并附带冲击野值剔除（实飞开启 `hover_esti: true` 时可直接应对电池压降）。
   - **遥控器通道安全与模式切换保护**：`RCInCallback` 增加通道数量越界检查（兼容 6/8 通道遥控器），`Manual/Hover ↔ Command` 切换时自动清空旧路径并以当前位姿悬停；若 `simulation: false` 且 `thrust_limit < hover_perc + 0.1` 启动时自动告警。
2. **抗抖与低延迟接口**：
   - [manifold_mpc.cpp](src/om-ipc/include/manifold_mpc.cpp) 在首步 `k = 0` 增加跨周期输入平滑项 $\|u_0 - u_{\text{prev}}\|_{R_{u\_\text{con}}}^2$，并全面暴露 `sfc_slack_weight / max_iter / eps_abs / eps_rel` 到 YAML 参数。
   - [px4_gazebo_bridge.py](src/om-ipc/scripts/px4_gazebo_bridge.py) 连上 MAVROS 后自动调用 `/mavros/set_message_interval` 将位姿/姿态/IMU 流提升至 **100 Hz**；搭配 [param_gazebo.yaml](src/om-ipc/config/param_gazebo.yaml) 抗抖参数后，悬停俯仰抖动从 `4.5°~5.2°` 降至 **`0.03°~0.09°`**，飞行段 `1.6 Hz` 共振幅值下降 **~88%**。
3. **接入新创新点与消融实验**：
   - [om-ipc.launch](src/om-ipc/launch/om-ipc.launch) 与 [om-ipc_gazebo.launch](src/om-ipc/launch/om-ipc_gazebo.launch) 均已支持 `param_file:=` 参数，可直接加载多套 YAML 做无改代码的消融对比。
   - **后续创新点扩展（规划中，暂未启用）**：**姿态感知机身椭球安全走廊约束 + 条件多步 SQP**——将 `sfc_dis` 降为极小噪声裕度，在 `ManifoldMPCClass` 中将 $c^\top p_i + \sqrt{\|E_b R_i^\top c\|_2^2 + \epsilon^2} + d \le 0$ 沿 $SO(3)$ 右扰动线性化替代球体膨胀，配合条件 2–3 步 SQP、对称破缺与低推力近弹道/协调压弯穿缝机制实现窄缝与倾斜窄门穿越。
