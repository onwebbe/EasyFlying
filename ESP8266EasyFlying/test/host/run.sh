#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
build_dir=$(mktemp -d "${TMPDIR:-/tmp}/easyflying-axes.XXXXXX")
trap 'rm -rf "$build_dir"' EXIT
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror \
    -Itest/host/stubs -Isrc \
    test/host/test_body_axes.cpp \
    src/sensors/imu_mpu6050.cpp \
    src/estimation/mahony_ahrs.cpp src/estimation/attitude.cpp \
    src/control/pid.cpp src/control/cascade.cpp src/config/params.cpp \
    src/mixer/mixer_quad.cpp src/rx/rx_mapping.cpp src/hal/storage.cpp \
    -o "$build_dir/test_body_axes"
"$build_dir/test_body_axes"
"${CXX:-c++}" -std=c++17 -O2 -ffast-math -Wall -Wextra -Werror \
    -DFRAME_QUAD '-DFRAME_NAME="quad"' -Itest/host/stubs -Isrc \
    test/host/test_flight_frame.cpp src/telemetry/flight_frame.cpp \
    src/control/pid.cpp src/hal/motor_pwm.cpp src/wifi/tx_telem.cpp \
    -o "$build_dir/test_flight_frame"
"$build_dir/test_flight_frame" > "$build_dir/frames.jsonl"
FC_FRAME_FIXTURE="$build_dir/frames.jsonl" \
    python3 -m unittest discover -s test/host -p test_logger.py -v
