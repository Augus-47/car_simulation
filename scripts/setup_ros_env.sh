#!/usr/bin/env bash
# Source this file in every terminal used by the car simulation.

# Humble's Python extensions require system Python 3.10 on Ubuntu 22.04.
while [[ ${CONDA_SHLVL:-0} -gt 0 ]]; do
    if [[ $(type -t conda) != function ]]; then
        printf '%s\n' 'Open a shell without Conda before sourcing setup_ros_env.sh.' >&2
        return 1
    fi
    conda deactivate || return 1
done

source /opt/ros/humble/setup.bash
source /home/wjg/projects/auto_driving/install/setup.bash
source /home/wjg/projects/car_simulation/install/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file:///home/wjg/projects/car_simulation/src/c305_car/config/cyclonedds_localhost.xml"
