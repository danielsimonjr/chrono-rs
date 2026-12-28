#!/usr/bin/env bash
# bash ros-imu.sh BUILD OUT. Compile the actual handler clock and message
# codec without ROS middleware. Feed synchronized inertial samples and use
# the IMU handler's field writes and the sensor handlers' covariance code.
# Rows: case, step, rate, time, dt, acceleration XYZ, gyro XYZ, ticks, CDR bytes.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
ros=$root/src/chrono_ros
sensor=$ros/handlers/sensor
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ros-imu.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
file=$tmp/reference.cpp
cat > "$file" <<'CPP'
#include "chrono_ros/ChROSHandler.h"
#include "chrono_ros/core/ChROSMessageCodec.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace chrono::ros {
// Expose only the manager's clock call in this middleware-free harness.
class ChROSManager {
  public:
    static void Advance(ChROSHandler& h, double t, double dt) { h.Advance(t, dt); }
};
class ChROSSensorHandlerUtilities {
  public:
CPP
sed -n '/static constexpr.*IMU_UNAVAILABLE/p; /template <typename T = double, unsigned long N = 3>/,/^    }$/p' \
    "$sensor/ChROSSensorHandlerUtilities.h" >> "$file"
cat >> "$file" <<'CPP'
};
}

using namespace chrono::ros;
using namespace chrono::ros::core;

std::shared_ptr<Schema> imu_schema() {
    using K = FieldKind;
    using A = ArrayKind;
    auto s = std::make_shared<Schema>();
    auto t = s->AddType("builtin_interfaces/msg/Time");
    s->AddField(t, {"sec", K::Int32, A::None, 0, -1});
    s->AddField(t, {"nanosec", K::UInt32, A::None, 0, -1});
    auto h = s->AddType("std_msgs/msg/Header");
    s->AddField(h, {"stamp", K::Message, A::None, 0, t});
    s->AddField(h, {"frame_id", K::String, A::None, 0, -1});
    auto v = s->AddType("geometry_msgs/msg/Vector3");
    auto q = s->AddType("geometry_msgs/msg/Quaternion");
    for (auto c : {"x", "y", "z"}) {
        s->AddField(v, {c, K::Float64, A::None, 0, -1});
        s->AddField(q, {c, K::Float64, A::None, 0, -1});
    }
    s->AddField(q, {"w", K::Float64, A::None, 0, -1});
    auto imu = s->AddType("sensor_msgs/msg/Imu");
    s->AddField(imu, {"header", K::Message, A::None, 0, h});
    for (std::string field : {"orientation", "angular_velocity", "linear_acceleration"}) {
        s->AddField(imu, {field, K::Message, A::None, 0, field == "orientation" ? q : v});
        s->AddField(imu, {field + "_covariance", K::Float64, A::FixedArray, 9, -1});
    }
    s->Finalize(imu);
    return s;
}

struct Reading {
    double X, Y, Z;
    double x() const { return X; }
    double y() const { return Y; }
    double z() const { return Z; }
};

struct Probe : ChROSHandler {
    Probe(double rate, std::string frame) : ChROSHandler(rate), m_frame_id(frame) {}
    bool Initialize(ChROSBridge&) override { return true; }
    std::string m_frame_id;
    Reading m_linear_acceleration, m_angular_velocity;
    std::array<double, 3> acceleration_mean{}, gyro_mean{};
    std::array<double, 9> m_linear_acceleration_covariance, m_angular_velocity_covariance;
    std::vector<uint8_t> bytes;
    std::array<double, 9> covariance(const Reading& data, std::array<double, 3>& m_running_average) {
CPP
sed -n '/std::array<double, 3> sample =/,/return ChROSSensorHandlerUtilities::CalculateCovariance/p' \
    "$sensor/ChROSAccelerometerHandler.cpp" >> "$file"
cat >> "$file" <<'CPP'
    }
    void Tick(double time) override {
        m_linear_acceleration_covariance = covariance(m_linear_acceleration, acceleration_mean);
        m_angular_velocity_covariance = covariance(m_angular_velocity, gyro_mean);
        auto m_accel_handler = this;
        auto m_gyro_handler = this;
        MessageBuilder msg(imu_schema());
CPP
sed -n '/msg.SetString("header.frame_id"/,/msg.SetBlobCopy("angular_velocity_covariance"/p' \
    "$sensor/ChROSIMUHandler.cpp" >> "$file"
cat >> "$file" <<'CPP'
        msg.SerializeTo(bytes);
    }
};

int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 3; ++id) {
        double rate = id == 0 ? 100 : id == 1 ? 0 : 125;
        Probe h(rate, id == 0 ? "imu" : id == 1 ? "base/link/imu" : "left_μ");
        double time = id == 1 ? 0.9969999998 : 0;
        for (int i = 1; i <= 24; ++i) {
            double dt = id == 2 ? (i % 4 == 0 ? 0.018 : 0.002) : 0.003;
            time += dt;
            h.m_linear_acceleration = {0.125 * i, -0.5 * (i % 5), 9.81 + 0.25 * (i % 3)};
            h.m_angular_velocity = {-0.25 * i, 0.5 * (i % 2), 0.125};
            h.bytes.clear();
            ChROSManager::Advance(h, time, dt);
            std::cout << id << ',' << i << ',' << rate << ',' << time << ',' << dt;
            for (const auto& v : {h.m_linear_acceleration, h.m_angular_velocity})
                std::cout << ',' << v.X << ',' << v.Y << ',' << v.Z;
            std::cout << ',' << h.GetTickCount();
            for (auto b : h.bytes)
                std::cout << ',' << static_cast<unsigned int>(b);
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -I"$root/src" -I"$build" "$file" "$ros/ChROSHandler.cpp" \
    "$ros/core/ChROSSchema.cpp" "$ros/core/ChROSMessageCodec.cpp" "$ros/core/ChROSCdr.cpp" -o "$tmp/reference"
"$tmp/reference" > "$out/ros-imu.csv"
