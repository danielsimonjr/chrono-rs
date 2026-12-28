#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-dynamics.sh BUILD OUT (shared Chrono_core)
# Compile the actual ChSensor, GPS, IMU and tachometer sensors, their update
# and access filters, the noise models and ChDynamicsManager. Three bodies of
# a ChSystemNSC move under gravity and the manager runs after each step. The
# clock-seeded generators are reseeded through -fno-access-control.
# Headerless cpp.csv rows:
#   0, step, time, body, position xyz, rotation wxyz, velocity xyz,
#      angular velocity xyz (world), acceleration xyz, angular acceleration xyz (world)
#   1, step, time, sensor, launched count, time stamp, has data, four values
#   2, sensor, initial launch count
#   3, model, call, last time, time, value xyz (noise models called directly)
# Sensor values: GPS longitude, latitude, altitude, time. Accelerometer,
# gyroscope and magnetometer xyz and 0. Tachometer rpm and three zeros.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sensor=$root/src/chrono_sensor
mkdir -p "$out/chrono_sensor"
# No optional sensor back-ends: only the dynamic sensors are compiled.
printf '#include "chrono/ChConfig.h"\n' > "$out/chrono_sensor/ChConfigSensor.h"
cat > "$out/dynamics.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_sensor/ChDynamicsManager.h"
#include "chrono_sensor/filters/ChFilterAccess.h"
#include "chrono_sensor/sensors/ChGPSSensor.h"
#include "chrono_sensor/sensors/ChIMUSensor.h"
#include "chrono_sensor/sensors/ChNoiseModel.h"
#include "chrono_sensor/sensors/ChTachometerSensor.h"

using namespace chrono;
using namespace chrono::sensor;

void Write(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

template <class N>
std::shared_ptr<N> Seeded(std::shared_ptr<N> noise, unsigned int seed) {
    noise->m_generator.seed(seed);  // private member, reached with -fno-access-control
    return noise;
}

struct Entry {
    std::shared_ptr<ChSensor> sensor;
    int kind;  // 0 GPS, 1 accelerometer, 2 gyroscope, 3 magnetometer, 4 tachometer
};

template <class B>
void Print(B buffer, int step, double time, int id) {
    std::cout << 1 << ',' << step << ',' << time << ',' << id << ',' << buffer->LaunchedCount << ','
              << buffer->TimeStamp << ',' << (buffer->Buffer ? 1 : 0);
}

#include "sensor-dynamics-checks.h"

int main() {
    sensor_checks::CheckMotion();
    sensor_checks::CheckField();
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0.3, -0.2, -9.81});
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (int i = 0; i < 3; i++) {
        auto b = chrono_types::make_shared<ChBody>();
        sys.AddBody(b);
        bodies.push_back(b);
    }
    bodies[0]->SetMass(2);
    bodies[0]->SetInertiaXX({0.1, 0.2, 0.3});
    bodies[0]->SetPos({1, 2, 3});
    bodies[0]->SetRot(QuatFromAngleAxis(0.7, ChVector3d(1, 2, 2).GetNormalized()));
    bodies[0]->SetPosDt({1, -0.5, 4});
    bodies[0]->SetAngVelLocal({1, 2, 3});
    bodies[1]->SetMass(5);
    bodies[1]->SetInertiaXX({0.5, 0.4, 0.3});
    bodies[1]->SetPos({-100, 50, 0});
    bodies[1]->SetRot(QuatFromAngleAxis(-1.1, ChVector3d(0, 1, 0)));
    bodies[1]->SetAngVelLocal({10, -4, 2});
    bodies[2]->SetFixed(true);

    ChDynamicsManager manager(&sys);
    std::vector<Entry> sensors;
    ChFrame<double> offset({0.1, 0.2, 0.3}, QuatFromAngleAxis(0.4, ChVector3d(0, 0, 1)));
    ChFrame<double> tilted({-0.3, 0, 0.5}, QuatFromAngleAxis(1.2, ChVector3d(1, 0, 0)));
    ChVector3d madison(-89.4, 43.07, 260), meridian(179.99, -33, 10), pole(-72.68, 80.65, 0);
    auto add = [&](std::shared_ptr<ChSensor> s, int kind, float window, float lag) {
        s->SetCollectionWindow(window);
        s->SetLag(lag);
        switch (kind) {
            case 0: s->PushFilter(chrono_types::make_shared<ChFilterGPSAccess>()); break;
            case 1: s->PushFilter(chrono_types::make_shared<ChFilterAccelAccess>()); break;
            case 2: s->PushFilter(chrono_types::make_shared<ChFilterGyroAccess>()); break;
            case 3: s->PushFilter(chrono_types::make_shared<ChFilterMagnetAccess>()); break;
            default: s->PushFilter(chrono_types::make_shared<ChFilterTachometerAccess>()); break;
        }
        std::cout << 2 << ',' << sensors.size() << ',' << s->GetNumLaunches() << '\n';
        manager.AssignSensor(s);
        sensors.push_back({s, kind});
    };
    auto walk4 = Seeded(chrono_types::make_shared<ChNoiseRandomWalks>(0.f, 0.5f, 100.f, meridian), 11);
    auto walk6 = Seeded(chrono_types::make_shared<ChNoiseRandomWalks>(0.f, 2.f, 230.f, 0.05, 0.4, madison), 12);
    auto normal = Seeded(chrono_types::make_shared<ChNoiseNormal>(ChVector3d(0.1, -0.2, 0.3), ChVector3d(0.01, 0.02, 0.04)), 13);
    auto drift = Seeded(chrono_types::make_shared<ChNoiseNormalDrift>(200., ChVector3d(0, 0, 0.01),
                                                                      ChVector3d(0.001, 0.003, 0.002), 0.01, 0.5), 14);
    auto still = Seeded(chrono_types::make_shared<ChNoiseNormalDrift>(77.7, ChVector3d(0.5, 0, 0),
                                                                      ChVector3d(0.1, 0.2, 0.3), 0.01, 0.), 15);
    auto field = Seeded(chrono_types::make_shared<ChNoiseNormal>(ChVector3d(0, 0, 0), ChVector3d(1e-3, 2e-3, 3e-3)), 16);
    using Axis = ChTachometerSensor::Axis;
    add(chrono_types::make_shared<ChGPSSensor>(bodies[0], 50.f, offset, madison, nullptr), 0, 0.f, 0.f);
    add(chrono_types::make_shared<ChGPSSensor>(bodies[1], 30.f, tilted, meridian, walk4), 0, 0.02f, 0.04f);
    add(chrono_types::make_shared<ChGPSSensor>(bodies[0], 1000.f, tilted, madison, walk6), 0, 0.005f, 0.f);
    add(chrono_types::make_shared<ChAccelerometerSensor>(bodies[0], 100.f, offset, normal), 1, 0.004f, 0.01f);
    add(chrono_types::make_shared<ChAccelerometerSensor>(bodies[1], 1500.f, tilted, nullptr), 1, 0.f, 0.f);
    add(chrono_types::make_shared<ChGyroscopeSensor>(bodies[1], 200.f, offset, drift), 2, 0.0035f, 0.f);
    add(chrono_types::make_shared<ChGyroscopeSensor>(bodies[0], 77.7f, tilted, still), 2, 0.f, 0.003f);
    add(chrono_types::make_shared<ChMagnetometerSensor>(bodies[0], 60.f, tilted, field, madison), 3, 0.01f, 0.f);
    add(chrono_types::make_shared<ChMagnetometerSensor>(bodies[2], 10.f, ChFrame<double>(), nullptr, pole), 3, 0.f, 0.f);
    add(chrono_types::make_shared<ChTachometerSensor>(bodies[1], 25.f, offset, Axis::X), 4, 0.f, 0.02f);
    add(chrono_types::make_shared<ChTachometerSensor>(bodies[1], 25.f, offset, Axis::Y), 4, 0.01f, 0.f);
    add(chrono_types::make_shared<ChTachometerSensor>(bodies[0], 400.f, tilted, Axis::Z), 4, 0.f, 0.f);

    const double dt = 1e-3;
    for (int step = 1; step <= 300; step++) {
        sys.DoStepDynamics(dt);
        const double t = sys.GetChTime();
        if (step == 123) {
            add(chrono_types::make_shared<ChAccelerometerSensor>(bodies[0], 40.f, offset, nullptr), 1, 0.f, 0.f);
            add(chrono_types::make_shared<ChGPSSensor>(bodies[1], 7.f, offset, meridian, nullptr), 0, 0.1f, 0.05f);
        }
        for (size_t i = 0; i < bodies.size(); i++) {
            auto& b = bodies[i];
            std::cout << 0 << ',' << step << ',' << t << ',' << i;
            Write(b->GetPos());
            auto q = b->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            Write(b->GetPosDt());
            Write(b->GetAngVelParent());
            Write(b->GetPosDt2());
            Write(b->GetAngAccParent());
            std::cout << '\n';
        }
        manager.UpdateSensors();
        for (size_t i = 0; i < sensors.size(); i++) {
            auto& s = sensors[i].sensor;
            switch (sensors[i].kind) {
                case 0: {
                    auto b = s->GetMostRecentBuffer<UserGPSBufferPtr>();
                    Print(b, step, t, i);
                    auto d = b->Buffer ? b->Buffer[0] : GPSData{0, 0, 0, 0};
                    std::cout << ',' << d.Longitude << ',' << d.Latitude << ',' << d.Altitude << ',' << d.Time << '\n';
                    break;
                }
                case 1: {
                    auto b = s->GetMostRecentBuffer<UserAccelBufferPtr>();
                    Print(b, step, t, i);
                    auto d = b->Buffer ? b->Buffer[0] : AccelData{0, 0, 0};
                    std::cout << ',' << d.X << ',' << d.Y << ',' << d.Z << ",0\n";
                    break;
                }
                case 2: {
                    auto b = s->GetMostRecentBuffer<UserGyroBufferPtr>();
                    Print(b, step, t, i);
                    auto d = b->Buffer ? b->Buffer[0] : GyroData{0, 0, 0};
                    std::cout << ',' << d.Roll << ',' << d.Pitch << ',' << d.Yaw << ",0\n";
                    break;
                }
                case 3: {
                    auto b = s->GetMostRecentBuffer<UserMagnetBufferPtr>();
                    Print(b, step, t, i);
                    auto d = b->Buffer ? b->Buffer[0] : MagnetData{0, 0, 0};
                    std::cout << ',' << d.X << ',' << d.Y << ',' << d.Z << ",0\n";
                    break;
                }
                default: {
                    auto b = s->GetMostRecentBuffer<UserTachometerBufferPtr>();
                    Print(b, step, t, i);
                    std::cout << ',' << (b->Buffer ? b->Buffer[0].rpm : 0.f) << ",0,0,0\n";
                    break;
                }
            }
        }
    }

    // Direct calls: per-axis order, cached variates, walk substeps and long gaps.
    std::vector<std::shared_ptr<ChNoiseModel>> models = {
        Seeded(chrono_types::make_shared<ChNoiseNormal>(ChVector3d(1, 2, 3), ChVector3d(0.1, 1, 10)), 21),
        Seeded(chrono_types::make_shared<ChNoiseNormalDrift>(10., ChVector3d(-1, 0, 1), ChVector3d(2, 0.5, 0.25), 3., 0.2), 22),
        Seeded(chrono_types::make_shared<ChNoiseRandomWalks>(5.f, 3.f, 7.f, 1.5, 2.5, madison), 23),
        Seeded(chrono_types::make_shared<ChNoiseRandomWalks>(0.f, 0.7f, 1000.f, madison), 24),
        Seeded(chrono_types::make_shared<ChNoiseNormal>(ChVector3d(0, 0, 0), ChVector3d(0, 0, 0)), 25),
        chrono_types::make_shared<ChNoiseNone>()};
    const float times[] = {0.f, 0.25f, 0.25f, 0.3f, 1.7f, 1.71f, 4.f};
    for (size_t m = 0; m < models.size(); m++) {
        float last = 0;
        for (int c = 0; c < 7; c++) {
            ChVector3d v(0.5 * c, -1. * c, 2.);
            models[m]->AddNoise(v, last, times[c]);
            std::cout << 3 << ',' << m << ',' << c << ',' << last << ',' << times[c];
            Write(v);
            std::cout << '\n';
            last = times[c];
        }
    }
}
CPP
srcs=()
for f in sensors/ChSensor sensors/ChNoiseModel sensors/ChGPSSensor sensors/ChIMUSensor \
    sensors/ChTachometerSensor filters/ChFilter filters/ChFilterAccess filters/ChFilterGPSUpdate \
    filters/ChFilterIMUUpdate filters/ChFilterTachometerUpdate utils/ChGPSUtils ChDynamicsManager; do
    srcs+=("$sensor/$f.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O2 -ffp-contract=off -g0 -DNDEBUG -DChApiEXPORT= -DChApiIMPORT= -fno-access-control \
    -I"$out" -I"$root/src/tests/rust" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$out/dynamics.cpp" "${srcs[@]}" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/dynamics"
"$out/dynamics" > "$out/cpp.csv"
