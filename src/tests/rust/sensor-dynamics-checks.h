// Dynamic-sensor regression checks for the host-only replay. No renderer or GPU required.
#pragma once
#include <stdexcept>

namespace sensor_checks {

inline void Check(bool ok, const char* label) {
    if (!ok)
        throw std::runtime_error(label);
}

inline void Near(const ChVector3d& actual, const ChVector3d& expected, const char* label) {
    Check((actual - expected).Length() <= 1e-11, label);
}

inline ChVector3d Project(const ChQuaternion<>& q, const ChVector3d& v) {
    return {v.Dot(q.GetAxisX()), v.Dot(q.GetAxisY()), v.Dot(q.GetAxisZ())};
}

inline void CheckMotion() {
    ChSystemNSC sys;
    const ChVector3d gravity(0, 0, -9.81);
    sys.SetGravitationalAcceleration(gravity);
    auto body = chrono_types::make_shared<ChBody>();
    sys.AddBody(body);
    ChDynamicsManager manager(&sys);
    const auto yaw = QuatFromAngleAxis(CH_PI_2, VECT_Z);
    const auto tilt = QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized());
    ChFrame<> mount(VECT_X, yaw);
    auto accel = chrono_types::make_shared<ChAccelerometerSensor>(body, 10.f, mount, nullptr);
    accel->SetCollectionWindow(0.01f);
    accel->PushFilter(chrono_types::make_shared<ChFilterAccelAccess>());
    manager.AssignSensor(accel);
    auto center = chrono_types::make_shared<ChAccelerometerSensor>(body, 100.f, ChFrame<>(), nullptr);
    center->PushFilter(chrono_types::make_shared<ChFilterAccelAccess>());
    manager.AssignSensor(center);
    std::vector<std::shared_ptr<ChGyroscopeSensor>> gyros;
    for (const auto& rotation : {QUNIT, yaw, yaw.GetConjugate(), tilt}) {
        auto gyro = chrono_types::make_shared<ChGyroscopeSensor>(body, 100.f, ChFrame<>(VECT_Y, rotation), nullptr);
        gyro->PushFilter(chrono_types::make_shared<ChFilterGyroAccess>());
        manager.AssignSensor(gyro);
        gyros.push_back(gyro);
    }
    const ChVector3d omega(1, 2, 3);
    const ChVector3d alpha(0, 1, 2);
    ChVector3d mean = VNULL;
    for (int i = 0; i < 2; ++i) {
        sys.SetChTime(i * 0.01);
        const auto orientation = i == 0 ? QUNIT : tilt;
        body->SetRot(orientation);
        body->SetPosDt2(i == 0 ? VNULL : gravity);
        body->SetAngVelLocal(omega);
        body->SetAngAccLocal(alpha);
        const auto arm = orientation.GetAxisX();
        const auto w = orientation.Rotate(omega);
        const auto point = body->GetPosDt2() + orientation.Rotate(alpha).Cross(arm) + w.Cross(w.Cross(arm));
        mean += 0.5 * Project(orientation * yaw, point - gravity);
        manager.UpdateSensors();
        auto c = center->GetMostRecentBuffer<UserAccelBufferPtr>();
        Check(c->Buffer && c->LaunchedCount == i + 1 && c->TimeStamp == float(i * 0.01), "accel metadata");
        auto a = c->Buffer[0];
        Near({a.X, a.Y, a.Z}, i == 0 ? -gravity : VNULL, "stationary and free-fall readings");
        for (auto& gyro : gyros) {
            auto g = gyro->GetMostRecentBuffer<UserGyroBufferPtr>();
            Check(g->Buffer && g->LaunchedCount == i + 1 && g->TimeStamp == float(i * 0.01), "gyro metadata");
            auto v = g->Buffer[0];
            Near({v.Roll, v.Pitch, v.Yaw}, Project(gyro->GetOffsetPose().GetRot(), omega), "gyro mount");
        }
    }
    auto b = accel->GetMostRecentBuffer<UserAccelBufferPtr>();
    Check(b->Buffer && b->LaunchedCount == 1 && b->TimeStamp == 0.01f, "window metadata");
    auto v = b->Buffer[0];
    Near({v.X, v.Y, v.Z}, mean, "lever arm and per-keyframe sensor projection");
}

inline void CheckField() {
    const ChVector3d pole(-72.68, 80.65, 0);
    auto radial = [](const ChVector3d& p) {
        double lon = p.x() * CH_DEG_TO_RAD;
        double lat = p.y() * CH_DEG_TO_RAD;
        return ChVector3d(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
    };
    const auto axis = radial(pole);
    const auto yaw = QuatFromAngleAxis(CH_PI_2, VECT_Z);
    const auto tilt = QuatFromAngleAxis(0.81, ChVector3d(2, -3, 1).GetNormalized());
    std::vector<ChVector3d> points = {pole, {107.32, -80.65, 0}, {17.32, 0, 0}, {-72.68, 0, 0},
                                      {107.32, 0, 0}, {-89.4, 43.07, 260}, {160, -33, 1000}};
    for (double delta : {-1e-4, -1e-8, 1e-8, 1e-4}) {
        points.push_back(pole + delta * VECT_X);
        points.push_back(pole + delta * VECT_Y);
    }
    for (const auto& p : points) {
        auto up = radial(p);
        auto east = VECT_Z.Cross(up).GetNormalized();
        auto north = up.Cross(east);
        auto magnitude = 0.305 * std::pow(6371000. / (6371000. + p.z()), 3);
        // The physical dipole moment points away from the northern magnetic pole.
        auto cartesian = magnitude * (axis - 3 * axis.Dot(up) * up);
        auto field = ChVector3d(cartesian.Dot(east), cartesian.Dot(north), cartesian.Dot(up));
        for (const auto& parent : {QUNIT, yaw}) {
            ChSystemNSC sys;
            auto body = chrono_types::make_shared<ChBody>();
            body->SetRot(parent);
            sys.AddBody(body);
            ChDynamicsManager manager(&sys);
            for (const auto& mount : {QUNIT, yaw, yaw.GetConjugate(), tilt}) {
                auto sensor = chrono_types::make_shared<ChMagnetometerSensor>(
                    body, 10.f, ChFrame<>(VNULL, mount), nullptr, p);
                sensor->PushFilter(chrono_types::make_shared<ChFilterMagnetAccess>());
                manager.AssignSensor(sensor);
                manager.UpdateSensors();
                auto b = sensor->GetMostRecentBuffer<UserMagnetBufferPtr>();
                Check(b->Buffer && b->LaunchedCount == 1 && b->TimeStamp == 0, "field metadata");
                auto v = b->Buffer[0];
                Near({v.X, v.Y, v.Z}, Project(parent * mount, field), "signed dipole projection");
            }
        }
    }
}

}  // namespace sensor_checks
