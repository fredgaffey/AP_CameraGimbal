#!/bin/sh
# From the repository root: nice -n 10 sh gimbal_mcu/sim/build_audit_sim.sh
set -eu
cd "$(dirname "$0")"
export TMPDIR="$PWD"
exec clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fintegrated-cc1 \
    audit_sim.cpp gimbal_plant.cpp ../core/kinematics.cpp ../core/imu.cpp \
    ../core/estimator.cpp ../core/sensor_guard.cpp ../core/vehicle_aid.cpp \
    ../core/stabiliser.cpp -o audit_sim
