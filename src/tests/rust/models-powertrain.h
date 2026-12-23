// Powertrain helpers shared by models-powertrain.sh and models-tracked-powertrain.sh: the EngineSimple,
// EngineSimpleMap, AutomaticTransmissionSimpleMap, EngineShafts and AutomaticTransmissionShafts descriptions of a
// class (the simple-map classes after Initialize), the numbers of a shaft class, and a ChPowertrainAssembly run on a
// sweep of drive mode, throttle and driveshaft speed. Built with -fno-access-control.
#pragma once

#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "models-doc.h"

#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionSimpleMap.h"
#include "chrono_vehicle/powertrain/ChEngineShafts.h"
#include "chrono_vehicle/powertrain/ChEngineSimple.h"
#include "chrono_vehicle/powertrain/ChEngineSimpleMap.h"

namespace modelpower {
using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

inline const double rpm = CH_RPM_TO_RAD_S;

inline std::vector<std::pair<double, double>> in_rpm(const ChFunctionInterp& f) {
    std::vector<std::pair<double, double>> p;
    for (auto& [x, y] : f.GetTable())
        p.push_back({x / rpm, y});
    return p;
}

inline Doc engine(const std::string& vehicle, const std::string& name, ChEngineSimpleMap& e) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Engine", "EngineSimpleMap");
    d.n("Maximal Engine Speed RPM", e.GetMaxEngineSpeed() / rpm);
    d.t("Map Full Throttle", in_rpm(e.m_full_throttle_map));
    d.t("Map Zero Throttle", in_rpm(e.m_zero_throttle_map));
    return d;
}

inline Doc transmission(const std::string& vehicle, const std::string& name, ChAutomaticTransmissionSimpleMap& t) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Transmission", "AutomaticTransmissionSimpleMap");
    const auto& g = t.m_gear_ratios;
    d.n("Gear Box|Reverse Gear Ratio", g[0]);
    d.v("Gear Box|Forward Gear Ratios", std::vector<double>(g.begin() + 1, g.end()));
    std::vector<std::pair<double, double>> shifts;
    for (auto& [down, up] : t.m_shift_points)
        shifts.push_back({down / rpm, up / rpm});
    d.t("Gear Box|Shift Points Map RPM", shifts);
    return d;
}

inline Doc engine(const std::string& vehicle, const std::string& name, ChEngineSimple& e) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Engine", "EngineSimple");
    d.n("Maximum Engine Torque", e.GetMaxTorque());
    d.n("Maximum Engine Power", e.GetMaxPower());
    d.n("Maximum Engine Speed", e.GetMaxSpeed());
    return d;
}

using Values = std::vector<double>;

// The points of a map that a class fills in a setter, speeds in rad/s.
template <typename F>
std::vector<std::pair<double, double>> table(F fill) {
    auto map = chrono_types::make_shared<ChFunctionInterp>();
    fill(map);
    std::vector<std::pair<double, double>> p;
    for (auto& [x, y] : map->GetTable())
        p.push_back({x, y});
    return p;
}
inline std::vector<std::pair<double, double>> scaled(std::vector<std::pair<double, double>> p, double s) {
    for (auto& q : p)
        q.first /= s;
    return p;
}
inline void put_table(Values& v, const std::vector<std::pair<double, double>>& p) {
    v.push_back(p.size());
    for (auto& [x, y] : p)
        v.insert(v.end(), {x, y});
}

// Motor block and motorshaft inertias [kg.m2], then the torque and losses maps as a point count and points (speed
// [rad/s], torque [N.m]).
inline Values engine_values(ChEngineShafts& e) {
    Values v{e.GetMotorBlockInertia(), e.GetMotorshaftInertia()};
    put_table(v, table([&](auto& m) { e.SetEngineTorqueMap(m); }));
    put_table(v, table([&](auto& m) { e.SetEngineLossesMap(m); }));
    return v;
}

inline Doc shafts_engine(const std::string& vehicle, const std::string& name, ChEngineShafts& e) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Engine", "EngineShafts");
    d.n("Motor Block Inertia", e.GetMotorBlockInertia());
    d.n("Motorshaft Inertia", e.GetMotorshaftInertia());
    d.t("Torque Map", scaled(table([&](auto& m) { e.SetEngineTorqueMap(m); }), rpm));
    d.t("Losses Map", scaled(table([&](auto& m) { e.SetEngineLossesMap(m); }), rpm));
    return d;
}

// Block, input shaft, motorshaft and driveshaft inertias [kg.m2], the reverse ratio, the forward ratio count and
// ratios, the upshift and downshift speeds [RPM], the shift latency [s], and the torque converter capacity factor
// and torque ratio maps as counts and points.
// `capacity`, when given, replaces the capacity factor map of the class.
inline Values transmission_values(ChAutomaticTransmissionShafts& t,
                                  const std::vector<std::pair<double, double>>* capacity = nullptr) {
    std::vector<double> fwd;
    double rev = 0;
    t.SetGearRatios(fwd, rev);
    Values v{t.GetTransmissionBlockInertia(), t.GetIngearShaftInertia(), t.GetMotorshaftInertia(), t.GetDriveshaftInertia(),
             rev, double(fwd.size())};
    v.insert(v.end(), fwd.begin(), fwd.end());
    v.insert(v.end(), {t.GetUpshiftRPM(), t.GetDownshiftRPM(), t.m_gear_shift_latency});
    put_table(v, capacity ? *capacity : table([&](auto& m) { t.SetTorqueConverterCapacityFactorMap(m); }));
    put_table(v, table([&](auto& m) { t.SetTorqeConverterTorqueRatioMap(m); }));
    return v;
}

// `capacity`, when given, replaces the capacity factor map of the class, whose map then goes into a compiled row.
inline Doc shafts_transmission(const std::string& vehicle, const std::string& name, ChAutomaticTransmissionShafts& t,
                               const std::vector<std::pair<double, double>>* capacity = nullptr) {
    std::vector<double> fwd;
    double rev = 0;
    t.SetGearRatios(fwd, rev);
    Doc d;
    modeldoc::header(d, vehicle, name, "Transmission", "AutomaticTransmissionShafts");
    d.n("Transmission Block Inertia", t.GetTransmissionBlockInertia());
    d.n("Input Shaft Inertia", t.GetIngearShaftInertia());
    d.n("Motorshaft Inertia", t.GetMotorshaftInertia());
    d.n("Driveshaft Inertia", t.GetDriveshaftInertia());
    const auto own = table([&](auto& m) { t.SetTorqueConverterCapacityFactorMap(m); });
    d.t("Torque Converter|Capacity Factor Map", capacity ? *capacity : own);
    if (capacity) {
        std::vector<double> flat;
        for (auto& p : own)
            flat.insert(flat.end(), {p.first, p.second});
        d.compiled("Torque Converter|Capacity Factor Map", 't', flat);
    }
    d.t("Torque Converter|Torque Ratio Map", table([&](auto& m) { t.SetTorqeConverterTorqueRatioMap(m); }));
    d.n("Gear Box|Reverse Gear Ratio", rev);
    d.v("Gear Box|Forward Gear Ratios", fwd);
    d.n("Gear Box|Upshift RPM", t.GetUpshiftRPM());
    d.n("Gear Box|Downshift RPM", t.GetDownshiftRPM());
    d.n("Gear Box|Shift Latency", t.m_gear_shift_latency);
    return d;
}

inline double values_difference(const Values& a, const Values& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

struct Row {
    int mode;
    double throttle, speed;
};

// Up through every gear at full throttle, coasting down, a stop, reverse,
// neutral, negative driveshaft speed and the return to forward. `top` is the
// driveshaft speed that puts the engine at its maximum speed in top gear.
inline std::vector<Row> sweep(double top) {
    std::vector<Row> rows;
    auto ramp = [&](int n, int mode, double t0, double t1, double s0, double s1) {
        for (int i = 0; i < n; i++) {
            const double a = double(i) / n;
            rows.push_back({mode, t0 + (t1 - t0) * a, s0 + (s1 - s0) * a});
        }
    };
    ramp(120, 0, 1, 1, 0, 1.1 * top);
    ramp(40, 0, 1, 0, 1.1 * top, 0.6 * top);
    ramp(100, 0, 0, 0.3, 0.6 * top, 0);
    ramp(6, 0, 0.5, 0.5, 0, 0);
    ramp(20, 2, 0.8, 0.8, 0, -0.2 * top);
    ramp(10, 1, 0.4, 0.4, -0.2 * top, 0.3 * top);
    ramp(30, 0, 0.7, 0.7, 0.3 * top, 0.9 * top);
    ramp(10, 0, 0.2, 0.2, -0.1 * top, -0.1 * top);
    ramp(20, 0, 1, 0.6, 0.5 * top, 0.2 * top);
    return rows;
}

// Two rows on each side of every shift point. The gearbox compares the engine
// speed of the row before, so the second row past a point has the new gear.
inline std::vector<Row> probe(const ChAutomaticTransmissionSimpleMap& t) {
    std::vector<Row> rows;
    const int gears = int(t.m_shift_points.size());
    auto hold = [&](int gear, double speed) {
        for (int i = 0; i < 2; i++)
            rows.push_back({0, 0.5, t.m_gear_ratios[gear] * speed});
    };
    for (int g = 1; g < gears; g++) {
        hold(g, t.m_shift_points[g - 1].second * (1 - 1e-9));
        hold(g, t.m_shift_points[g - 1].second * (1 + 1e-9));
    }
    for (int g = gears; g > 1; g--) {
        hold(g, t.m_shift_points[g - 1].first * (1 + 1e-9));
        hold(g, t.m_shift_points[g - 1].first * (1 - 1e-9));
    }
    return rows;
}

inline std::string run(int variant,
                       std::shared_ptr<ChEngine> e,
                       std::shared_ptr<ChAutomaticTransmission> t,
                       const std::vector<Row>& rows) {
    auto p = chrono_types::make_shared<ChPowertrainAssembly>(e, t);
    p->Initialize(nullptr);
    std::ostringstream o;
    o << std::setprecision(17);
    int step = 0;
    for (const Row& r : rows) {
        t->SetDriveMode(r.mode == 0   ? ChAutomaticTransmission::DriveMode::FORWARD
                        : r.mode == 1 ? ChAutomaticTransmission::DriveMode::NEUTRAL
                                      : ChAutomaticTransmission::DriveMode::REVERSE);
        DriverInputs in{0, r.throttle, 0, 0};
        p->Synchronize(0.01 * step, in, r.speed);
        o << variant << ',' << step++ << ',' << r.mode << ',' << r.throttle << ',' << r.speed << ','
          << t->GetCurrentGear() << ',' << t->m_current_gear_ratio << ',' << t->GetOutputMotorshaftSpeed()
          << ',' << e->GetOutputMotorshaftTorque() << ',' << t->GetOutputDriveshaftTorque() << '\n';
    }
    return o.str();
}

inline double difference(const std::string& a, const std::string& b) {
    std::istringstream x(a), y(b);
    double worst = 0;
    std::string p, q;
    while (std::getline(x, p, ',') && std::getline(y, q, ','))
        worst = std::max(worst, std::abs(std::stod(p) - std::stod(q)) / std::max(1.0, std::abs(std::stod(q))));
    return (x.good() || y.good()) ? 1e300 : worst;
}

}  // namespace modelpower
