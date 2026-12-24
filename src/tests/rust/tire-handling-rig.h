// Prescribed-state rig shared by tire-handling.sh. A wheel with an imposed pose,
// velocity and spin sits on a flat terrain of imposed friction. Each row runs
// ChTire::Synchronize, Advance and ReportTireForce once, as the vehicle does.
//
// Sweep columns written for every row (headerless CSV, 17 significant digits):
//   variant, step, dt, height, camber, vx, vy, vz, spin, road mu, finite,
//   depth (zero without vertical load), force XYZ, moment XYZ (world axes, at
//   the wheel center), bristles XY, tire radius, then, when the vertical force is
//   positive, ChTire slip, slip angle, camber and the model's internal slip and
//   slip angle (zeros otherwise).
// A zero finite flag marks a row where the C++ tire produced a NaN or infinity;
// every value of such a row is written as zero.
#pragma once

#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"

namespace rig {
using namespace chrono;
using namespace chrono::vehicle;

class Rim : public ChWheel {
  public:
    Rim() : ChWheel("rim") {}
    double GetWheelMass() const override { return 1; }
    const ChVector3d& GetWheelInertia() const override {
        static ChVector3d i(1, 1, 1);
        return i;
    }
};

class Flat : public ChTerrain {
  public:
    float mu = 0.8f;
    double GetHeight(const ChVector3d&) const override { return 0; }
    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(), p.y(), 0}; }
    float GetCoefficientFriction(const ChVector3d&) const override { return mu; }
};

struct Row {
    double dt, z, camber, vx, vy, vz, spin;
    float mu;
};

// Linear ramps between key rows. Each call appends n rows from a up to, but
// not including, b.
inline void ramp(std::vector<Row>& rows, int n, const Row& a, const Row& b) {
    for (int i = 0; i < n; ++i) {
        const double t = double(i) / n;
        auto mix = [&](double p, double q) { return p + (q - p) * t; };
        rows.push_back({a.dt, mix(a.z, b.z), mix(a.camber, b.camber), mix(a.vx, b.vx), mix(a.vy, b.vy),
                        mix(a.vz, b.vz), mix(a.spin, b.spin), a.mu});
    }
}

// Maneuvers for a tire of unloaded radius r0. They cross zero slip, zero speed,
// reverse motion, lift-off, re-contact, road friction limits, camber beyond the
// handling limit and loads up to deep bottoming.
inline std::vector<Row> sweep(double r0) {
    std::vector<Row> rows;
    const double dt = 1e-3;
    const double roll = 1.0 / (0.95 * r0);  // about the rolling spin per m/s
    auto at = [&](double depth, double camber, double vx, double vy, double vz, double spin, float mu = 0.8f) {
        return Row{dt, r0 - depth, camber, vx, vy, vz, spin, mu};
    };
    // Flight, touchdown with sinking speed, then standstill.
    ramp(rows, 3, at(-0.06, 0, 2, 0, 0, 5), at(-0.01, 0, 2, 0, 0, 5));
    ramp(rows, 4, at(0.002, 0, 2, 0, -0.5, 5), at(0.03, 0, 2, 0, -0.5, 5));
    ramp(rows, 6, at(0.025, 0, 0, 0, 0, 0), at(0.025, 0, 0, 0, 0, 0));
    // Standing wheel pushed sideways and then forward, creeping on the bristles.
    ramp(rows, 8, at(0.025, 0, 0, 0, 0, 0), at(0.025, 0, 0, 0.08, 0, 0));
    ramp(rows, 8, at(0.025, 0, 0, -0.08, 0, 0), at(0.025, 0, 0.08, 0, 0, 0));
    ramp(rows, 6, at(0.025, 0, 0.1, 0, 0, 0.3), at(0.025, 0, 0.9, 0, 0, 3));
    // Slow rolling through the speed blend, then zero slip and the slip ratio sweep.
    ramp(rows, 8, at(0.025, 0, 0.9, 0, 0, 3), at(0.025, 0, 3.3, 0, 0, 3.3 * roll));
    for (int k = -6; k <= 6; ++k)
        rows.push_back(at(0.025, 0, 3, 0, 0, 3 * roll * (1 + 0.1 * k)));
    // Reverse motion and the change of direction at low speed.
    ramp(rows, 10, at(0.025, 0, 1, 0, 0, 0), at(0.025, 0, -1, 0, 0, 0));
    ramp(rows, 8, at(0.025, 0, -1, 0, 0, -1 * roll), at(0.025, 0, -3.3, 0, 0, -3.3 * roll));
    for (int k = -3; k <= 3; ++k)
        rows.push_back(at(0.025, 0, -3, 0, 0, -3 * roll * (1 + 0.15 * k)));
    // Slip angle sweep through zero, free rolling and with a locked wheel.
    ramp(rows, 14, at(0.025, 0, 5, -3, 0, 5 * roll), at(0.025, 0, 5, 3, 0, 5 * roll));
    ramp(rows, 6, at(0.025, 0, 5, 0, 0, 0), at(0.025, 0, 5, 0, 0, 3.0 * 5 * roll));
    rows.push_back(at(0.025, 0, 8, 2.5, 0, 1.2 * 8 * roll));
    rows.push_back(at(0.025, 0, 8, -2.5, 0, 0.7 * 8 * roll));
    rows.push_back(at(0.025, 0, 20, 4, 0, 20 * roll));
    // Wheel spinning in place.
    ramp(rows, 4, at(0.03, 0, 0, 0, 0, 4), at(0.03, 0, 0, 0, 0, 12));
    // Camber through and beyond the 3 degree limit, with and without side slip.
    ramp(rows, 9, at(0.03, -0.12, 4, 0, 0, 4 * roll), at(0.03, 0.12, 4, 0, 0, 4 * roll));
    ramp(rows, 5, at(0.03, -0.1, 4, 1, 0, 4 * roll), at(0.03, 0.1, 4, 1, 0, 4 * roll));
    // Vertical load from light to the bottoming range, then rolling at high load.
    ramp(rows, 14, at(0.004, 0, 4, 0.4, 0, 4 * roll), at(0.12, 0, 4, 0.4, 0, 4 * roll));
    ramp(rows, 5, at(0.12, 0, 4, 0.4, 0, 4 * roll), at(0.28, 0, 4, 0.4, 0, 4 * roll));
    // Fast unloading: geometric overlap with a negative damped load.
    rows.push_back(at(0.03, 0, 4, 0.4, 10, 4 * roll));
    rows.push_back(at(0.03, 0, 4, 0.4, 0, 4 * roll));
    rows.push_back(at(0.03, 0, 4, 0.4, 25, 4 * roll));
    rows.push_back(at(0.03, 0, 4, 0.4, 0, 4 * roll));
    // Lift off and touch down again.
    ramp(rows, 2, at(-0.05, 0, 4, 0.4, 0, 4 * roll), at(-0.05, 0, 4, 0.4, 0, 4 * roll));
    ramp(rows, 4, at(0.03, 0, 4, 0.4, 0, 4 * roll), at(0.03, 0, 4, 0.4, 0, 4 * roll));
    // Road friction below and above the tire limits, and between.
    for (float mu : {0.05f, 0.1f, 0.3f, 0.6f, 0.8f, 1.0f, 1.5f}) {
        rows.push_back(at(0.03, 0, 6, 1.5, 0, 1.15 * 6 * roll, mu));
        rows.push_back(at(0.03, 0, 6, 1.5, 0, 1.15 * 6 * roll, mu));
    }
    // Relaxation of the bristles at constant slip.
    ramp(rows, 8, at(0.03, 0, 0.6, 0.3, 0, 0.6 * roll), at(0.03, 0, 0.6, 0.3, 0, 0.6 * roll));
    return rows;
}

// Rolling with side slip at 0.5 to 0.7 of the radius r0 in depth, below the range of
// the sweep: past the vertical curve of a tire and onto its bottoming spring.
inline std::vector<Row> deep(double r0) {
    std::vector<Row> rows;
    const double spin = 4.4 / (0.95 * r0);
    ramp(rows, 12, {1e-3, 0.5 * r0, 0, 4, 0.4, 0, spin, 0.8f}, {1e-3, 0.3 * r0, 0, 4, 0.4, 0, spin, 0.8f});
    return rows;
}

// Run the rows on one tire. `internal` returns the model's bristles, then its
// internal slip and slip angle.
template <typename Bristles, typename Internal>
void run(std::ostream& out,
         int variant,
         std::shared_ptr<ChTire> tire,
         VehicleSide side,
         Bristles bristles,
         Internal internal,
         std::vector<Row> (*rows)(double) = sweep) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    Flat track;
    auto spindle = chrono_types::make_shared<ChSpindle>();
    sys.AddBody(spindle);
    auto rim = chrono_types::make_shared<Rim>();
    rim->Initialize(nullptr, spindle, side);
    tire->Initialize(rim);
    double time = 0;
    int step = 0;
    for (const Row& row : rows(tire->GetRadius())) {
        track.mu = row.mu;
        spindle->SetPos({0, 0, row.z});
        spindle->SetRot(QuatFromAngleX(row.camber));
        spindle->SetPosDt({row.vx, row.vy, row.vz});
        spindle->SetAngVelLocal({0, row.spin, 0});
        tire->SetStepsize(row.dt);
        tire->Synchronize(time, track);
        tire->Advance(row.dt);
        auto load = tire->ReportTireForce(&track);
        const bool loaded = load.force.z() > 0;
        const auto b = bristles();
        const auto in = internal();
        std::vector<double> v{loaded ? tire->GetDeflection() : 0.0,
                              load.force.x(),
                              load.force.y(),
                              load.force.z(),
                              load.moment.x(),
                              load.moment.y(),
                              load.moment.z(),
                              b[0],
                              b[1],
                              tire->GetRadius(),
                              loaded ? tire->GetLongitudinalSlip() : 0.0,
                              loaded ? tire->GetSlipAngle() : 0.0,
                              loaded ? tire->GetCamberAngle() : 0.0,
                              loaded ? in[0] : 0.0,
                              loaded ? in[1] : 0.0};
        bool finite = true;
        for (double x : v)
            finite = finite && std::isfinite(x);
        out << variant << ',' << step << ',' << row.dt << ',' << row.z << ',' << row.camber << ',' << row.vx << ','
            << row.vy << ',' << row.vz << ',' << row.spin << ',' << row.mu << ',' << (finite ? 1 : 0);
        for (double x : v)
            out << ',' << (finite ? x : 0.0);
        out << '\n';
        time += row.dt;
        ++step;
    }
}
}  // namespace rig
