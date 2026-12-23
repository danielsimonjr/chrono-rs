#!/usr/bin/env bash
# Usage: bash src/tests/rust/smc-physical.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, one ChContactForcePhysicalSMC::CalculateForceTorque call
# per row: law (0 Hooke, 1 Hertz, 2 invalid), tangential model (0 None,
# 1 OneStep, 2 MultiStep), slip threshold given to SetSlipVelocityThreshold,
# step, composite kn gn kt gt mu adhesion DMT Perko rolling spinning (the
# values assigned to the float fields), delta, normal xyz, vel1 xyz, vel2 xyz,
# status (0 ok, 1 mu_eff, 2 kn, 3 gn, 4 kt, 5 gt, 6 unsupported option,
# 7 unsupported law), force xyz and torque xyz (zero after a throw).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/physical.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;
using Law = ChContactForcePhysicalSMC::Law;

struct Material {
    double kn, gn, kt, gt, mu, adhesion = 0, dmt = 0, perko = 0, roll = 0, spin = 0;
};

static void Write(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

static int Classify(const std::string& what) {
    for (auto [key, code] : std::vector<std::pair<std::string, int>>{
             {"mu_eff=", 1}, {"kn=", 2}, {"gn=", 3}, {"kt=", 4}, {"gt=", 5}, {"has adhesion", 6}, {"law", 7}})
        if (what.find(key) != std::string::npos)
            return code;
    return 99;
}

static void Row(int law, int model, double threshold, double step, const Material& m, double delta,
                const ChVector3d& n, const ChVector3d& v1, const ChVector3d& v2) {
    ChSystemSMC sys;
    sys.SetTangentialDisplacementModel(ChSystemSMC::TangentialDisplacementModel(model));
    sys.SetSlipVelocityThreshold(threshold);
    sys.DoStepDynamics(step);
    ChContactMaterialCompositeSMC mat;
    mat.kn = m.kn, mat.gn = m.gn, mat.kt = m.kt, mat.gt = m.gt, mat.mu_eff = m.mu;
    mat.adhesion_eff = m.adhesion, mat.adhesionMultDMT_eff = m.dmt, mat.adhesionSPerko_eff = m.perko;
    mat.muRoll_eff = m.roll, mat.muSpin_eff = m.spin;
    int status = 0;
    ChWrenchd w{VNULL, VNULL};
    try {
        ChContactForcePhysicalSMC algorithm{Law(law)};
        // Positions, radius and masses are not read by the law; pass values that would change any result.
        w = algorithm.CalculateForceTorque(sys, n, ChVector3d(1, 2, 3), ChVector3d(-4, 5, 6), v1, v2, mat, delta,
                                           0.37, 2.5, 7.5, nullptr, nullptr);
    } catch (const std::invalid_argument& e) {
        status = Classify(e.what());
    }
    std::cout << law << ',' << model << ',' << threshold << ',' << step;
    for (double x : {m.kn, m.gn, m.kt, m.gt, m.mu, m.adhesion, m.dmt, m.perko, m.roll, m.spin, delta})
        std::cout << ',' << x;
    Write(n);
    Write(v1);
    Write(v2);
    std::cout << ',' << status;
    Write(w.force);
    Write(w.torque);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
    const Material base{1.234567e5, 40.3, 3.3e4, 20.7, 0.3};
    const Material soft{2.1e3, 0.7, 0., 0., 0.85};
    const ChVector3d z(0, 0, 1), tilted(1. / 3, 2. / 3, 2. / 3), wide(0, 2, 0);
    struct Motion {
        double delta;
        ChVector3d v1, v2;
    };
    const std::vector<Motion> motions{
        {-1e-3, ChVector3d(0.1, 0.2, 0.3), ChVector3d(-0.4, 0.5, 0.9)},  // separated
        {0., ChVector3d(0.1, 0.2, 0.3), ChVector3d(-0.4, 0.5, 0.9)},     // touching
        {1e-3, ChVector3d(0, 0, 0), ChVector3d(0, 0, 0)},                 // static
        {2.5e-3, ChVector3d(0.2, -0.1, 0.05), ChVector3d(0.2, -0.1, 0.05)},  // rigid motion
        {1e-3, ChVector3d(0, 0, -5), ChVector3d(0, 0, 5)},                // separating fast: damping clamps
        {1e-3, ChVector3d(0, 0, 2), ChVector3d(0, 0, -1)},                // approaching: damping adds
        {4e-3, ChVector3d(0.3, -0.7, 0.1), ChVector3d(-0.2, 0.4, -0.3)},  // sliding
        {1e-2, ChVector3d(0, 0, 0), ChVector3d(3e-5, -2e-5, 0)},          // slip below threshold on z
        {7e-4, ChVector3d(0.5, 0, 0), ChVector3d(0, 0, 0)},               // slip exactly 0.5 on z
        {3e-3, ChVector3d(0, 0, 0), ChVector3d(40, -25, 1)},              // fast slip: Coulomb cap
        {nan, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0)},                  // NaN overlap passes the test
    };
    for (int law : {0, 1})
        for (int model : {0, 1})
            for (const auto& m : {base, soft})
                for (const auto& n : {z, tilted, wide})
                    for (const auto& c : motions)
                        Row(law, model, 1e-4, 1e-3, m, c.delta, n, c.v1, c.v2);
    // Slip threshold: the exact edge, the epsilon floor and a negative request; two steps.
    for (int law : {0, 1}) {
        Row(law, 1, 0.5, 1. / 128, base, 7e-4, z, ChVector3d(0.5, 0, 0), ChVector3d(0, 0, 0));
        Row(law, 1, 0.5000000001, 1. / 128, base, 7e-4, z, ChVector3d(0.5, 0, 0), ChVector3d(0, 0, 0));
        Row(law, 1, 0., 1. / 128, base, 7e-4, z, ChVector3d(0, 0, 0), ChVector3d(1e-17, 0, 0));
        Row(law, 1, -3., 1. / 128, base, 7e-4, z, ChVector3d(0, 0, 0), ChVector3d(3e-16, 0, 0));
        Row(law, 1, 0., 0.25, base, 7e-4, z, ChVector3d(0, 0, 0), ChVector3d(0.02, 0, 0));
        Row(law, 0, 0., 0.25, base, 7e-4, z, ChVector3d(0, 0, 0), ChVector3d(0.02, 0, 0));
    }
    // Zero friction, zero tangential coefficients, values that round in float.
    Row(1, 1, 1e-4, 1e-3, Material{0.1, 0.2, 0.3, 0.7, 0.}, 3e-2, tilted, ChVector3d(0, 1, 0), ChVector3d(1, 0, 2));
    Row(0, 1, 1e-4, 1e-3, Material{1e-30, 0., 0., 0., 1e-30}, 3e-2, tilted, ChVector3d(0, 1, 0), ChVector3d(1, 0, 2));
    Row(0, 1, 1e-4, 1e-3, Material{3.4e38, 3e38, 3e38, 3e38, 0.9}, 1e-3, z, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
    // Each rejection, also without overlap: validation comes first.
    const std::vector<Material> bad{
        {1e5, 1, 1, 1, -0.1}, {1e5, 1, 1, 1, nan}, {1e5, 1, 1, 1, inf}, {0, 1, 1, 1, 0.3}, {-1, 1, 1, 1, 0.3},
        {1e39, 1, 1, 1, 0.3}, {1e-46, 1, 1, 1, 0.3}, {nan, 1, 1, 1, 0.3}, {1e5, -1, 1, 1, 0.3},
        {1e5, 1, -1e-3, 1, 0.3}, {1e5, 1, inf, 1, 0.3}, {1e5, 1, 1, -0.5, 0.3}, {1e5, 1, 1, nan, 0.3},
        {1e5, -1, -1, -1, -1}, {1e5, 1, 1, 1, 0.3, 1.}, {1e5, 1, 1, 1, 0.3, 0, 0.5},
        {1e5, 1, 1, 1, 0.3, 0, 0, 0.2}, {1e5, 1, 1, 1, 0.3, 0, 0, 0, 0.1}, {1e5, 1, 1, 1, 0.3, 0, 0, 0, 0, 0.1},
        {1e5, 1, 1, 1, 0.3, -1e-50}};
    for (const auto& m : bad)
        for (double delta : {1e-3, -1e-3})
            Row(1, 1, 1e-4, 1e-3, m, delta, z, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
    Row(0, 2, 1e-4, 1e-3, base, 1e-3, z, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
    Row(1, 2, 1e-4, 1e-3, base, -1e-3, z, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
    Row(2, 1, 1e-4, 1e-3, base, 1e-3, z, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/physical.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/physical"
"$out/physical" > "$out/cpp.csv"
