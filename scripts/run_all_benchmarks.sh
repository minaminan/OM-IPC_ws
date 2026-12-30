#!/usr/bin/env bash
# 一键运行 OM-IPC_ws 全部 C++ 单元测试 + 4 项 ROS CTBR 闭环避障无头仿真基准
set -euo pipefail

WS="/home/nan/OM-IPC_ws"
LOG_DIR="${WS}/sim_logs"
mkdir -p "${LOG_DIR}"

source /opt/ros/noetic/setup.bash
source "${WS}/devel/setup.bash"

echo "=== [0/4] C++ Unit Test (manifold_mpc_test) ==="
"${WS}/devel/lib/om_ipc/manifold_mpc_test"

stop_launch() {
    local pid="$1"
    if kill -0 "${pid}" 2>/dev/null; then
        kill -INT "${pid}" 2>/dev/null || true
        for _ in $(seq 1 20); do
            kill -0 "${pid}" 2>/dev/null || break
            sleep 0.25
        done
        kill -TERM "${pid}" 2>/dev/null || true
        wait "${pid}" 2>/dev/null || true
    fi
}

run_nav_scenario() {
    local tag="$1"
    local gx="$2"
    local gy="$3"
    local gz="$4"
    local wait_sim="$5"
    local flight_sec="$6"
    shift 6

    rm -f "${LOG_DIR}/${tag}_"*.csv
    echo "=== Running scenario: ${tag} ==="
    "$@" > "${LOG_DIR}/sim_${tag}.log" 2>&1 &
    local sim_pid=$!
    sleep "${wait_sim}"

    roslaunch om_ipc om-ipc_headless.launch run_tag:="${tag}" log_dir:="${LOG_DIR}" > "${LOG_DIR}/om_ipc_${tag}.log" 2>&1 &
    local ipc_pid=$!
    sleep 3

    rostopic pub -1 /goal geometry_msgs/PoseStamped \
        "{header: {frame_id: \"world\"}, pose: {position: {x: ${gx}, y: ${gy}, z: ${gz}}, orientation: {w: 1.0}}}" \
        > /dev/null 2>&1

    sleep "${flight_sec}"
    stop_launch "${ipc_pid}"
    stop_launch "${sim_pid}"
    sleep 2
}

run_nav_scenario "bench_corridor" 15.0 0.0 1.0 4 14 \
    roslaunch test_interface map_corridor.launch

run_nav_scenario "bench_forest70" 0.0 15.0 1.0 5 18 \
    roslaunch test_interface map_random.launch

run_nav_scenario "bench_dense220" 0.0 15.0 1.0 6 20 \
    roslaunch test_interface map_random.launch \
    "map_config:=${WS}/src/uav_sim/uav_simulator/map_generator/config/config.yaml"

rm -f "${LOG_DIR}/bench_dynamic_"*.csv
echo "=== Running scenario: bench_dynamic ==="
roslaunch om_ipc om-ipc_avoid.launch rviz:=false run_tag:=bench_dynamic log_dir:="${LOG_DIR}" obs_dis:=2.5 \
    > "${LOG_DIR}/sim_bench_dynamic.log" 2>&1 &
DYN_PID=$!
sleep 14
stop_launch "${DYN_PID}"

python3 - "${LOG_DIR}" <<'PY'
import glob, os, sys
import numpy as np
import pandas as pd

log_dir = sys.argv[1]
tags = ["bench_corridor", "bench_forest70", "bench_dense220", "bench_dynamic"]
print("\n| Scenario | QP Feasible | out_sfc | Min Obs (m) | Final Err (m) | Max Speed (m/s) | MPC Mean/P95 (ms) |")
print("| --- | --- | --- | --- | --- | --- | --- |")
for tag in tags:
    files = sorted(glob.glob(os.path.join(log_dir, f"{tag}_*.csv")))
    if not files:
        print(f"| {tag} | MISSING | - | - | - | - | - |")
        continue
    df = pd.read_csv(files[-1], skipinitialspace=True)
    if len(df) == 0:
        print(f"| {tag} | EMPTY | - | - | - | - | - |")
        continue
    nav = df[df["nav"] == 1]
    ok_str = f"{int(df['mpc_ok'].sum())}/{len(df)}"
    out_sfc = int(((df["event"].astype(int) & 64) > 0).sum())
    obs_valid = nav[nav["min_obs"] > 0]["min_obs"]
    min_obs = f"{obs_valid.min():.3f}" if len(obs_valid) else "N/A"
    final_err = f"{df['dist_goal'].iloc[-1]:.5f}"
    vmax = f"{np.sqrt(nav['vx']**2 + nav['vy']**2 + nav['vz']**2).max():.2f}" if len(nav) else "0.00"
    mpc_t = f"{df['mpc'].mean():.2f} / {df['mpc'].quantile(0.95):.2f}"
    print(f"| {tag} | {ok_str} | {out_sfc} | {min_obs} | {final_err} | {vmax} | {mpc_t} |")
PY
