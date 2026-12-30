#!/usr/bin/env bash
# Setup environment for Gazebo Classic 11 + PX4 SITL v1.14.3 + MAVROS + OM-IPC.
# Usage: source /home/nan/OM-IPC_ws/scripts/setup_px4_gazebo_env.sh

OM_IPC_WS="/home/nan/OM-IPC_ws"
PX4_DIR="/home/nan/PX4-Autopilot"
PX4_BUILD="${PX4_DIR}/build/px4_sitl_default"

source /opt/ros/noetic/setup.bash
source "${OM_IPC_WS}/devel/setup.bash"
source "${PX4_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash" "${PX4_DIR}" "${PX4_BUILD}"

export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${PX4_DIR}:${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH}:${OM_IPC_WS}/src/om-ipc/gazebo/models"

echo "[OM-IPC] PX4 + Gazebo Classic environment ready."
echo "  PX4_DIR=${PX4_DIR}"
echo "  OM_IPC_WS=${OM_IPC_WS}"
