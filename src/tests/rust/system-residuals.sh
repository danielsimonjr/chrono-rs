#!/usr/bin/env bash
# Usage: bash system-residuals.sh BUILD OUT
# Model, update, scale, initial and final lumping error, x and v,
# initial residual, trial vector, force, applied-only, Mv and diagonal results.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/system.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkTSDA.h"

using namespace chrono;

void emit(ChVectorConstRef value) {
    for (int i = 0; i < value.size(); ++i)
        std::cout << ',' << value[i];
}

void run(int model) {
    ChSystemNSC sys;
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration({0.125, -3.5, 0.75});
    for (int i = 0; i < 3; ++i) {
        auto body = std::make_shared<ChBody>();
        body->SetFixed(i == 1);
        body->SetMass(1.25 + i);
        body->SetInertiaXX({0.75 + i, 1.5 + i, 2.25 + i});
        body->SetUseGyroTorque(model & 1);
        body->SetPos({1.25 * i, 0.125, -0.75});
        body->SetRot(QuatFromAngleX(0.5 * i) * QuatFromAngleZ(0.45));
        body->SetAngVelLocal({-1.25, 0.875 - i, 2.5});
        body->SetPosDt({-0.5, 0.25 * i, 0.125});
        body->AddAccumulator();
        body->AddAccumulator();
        sys.AddBody(body);
    }
    if (model & 2) {
        auto spring = std::make_shared<ChLinkTSDA>();
        spring->Initialize(sys.GetBodies()[0], sys.GetBodies()[2], true, {.25,.125,0}, {0,-.125,.25});
        spring->SetRestLength(1.375);
        spring->SetSpringCoefficient(12);
        spring->SetDampingCoefficient(2);
        sys.AddLink(spring);
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    // TSDA distributes loads through solver-variable offsets.
    sys.DescriptorPrepareInject();
    if (sys.GetBodies()[2]->Variables().GetOffset() != 6)
        throw std::runtime_error("inactive or unassigned solver variables");
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys);
    sys.StateSetup(x, v, a);
    double t = 0.;
    sys.StateGather(x, v, t);
    if (x.size() != 14 || v.size() != 12)
        throw std::runtime_error("unexpected dimensions");
    ChVectorDynamic<> r(12), w(12);
    for (int i = 0; i < 12; ++i) {
        r[i] = i * 0.125 - 0.75;
        w[i] = 0.5 - i * 0.25;
    }
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            auto body = sys.GetBodies()[i];
            if (j == 1) {
                body->AccumulateForce(0, {2.5,-0.25,0.75}, {0,1,-0.25}, i == 0);
                body->AccumulateTorque(1, {1,-1.25,0.5}, i != 0);
            }
            if (j == 2) {
                body->EmptyAccumulator(0);
                body->AccumulateTorque(1, {0.25,-0.5,0.125}, true);
            }
        }
        for (double scale : {1., -0.375, 0., 2.5}) {
            ChVectorDynamic<> force(r), applied(r), mv(r), md(r);
            double error = -1.125;
            sys.LoadResidual_F(force, scale);
            int off = 0;
            for (const auto& body : sys.GetBodies()) {
                if (body->IsFixed())
                    continue;
                static_cast<ChPhysicsItem&>(*body).IntLoadResidual_F_applied(off, applied, scale);
                off += 6;
            }
            sys.LoadResidual_Mv(mv, w, scale);
            sys.LoadLumpedMass_Md(md, error, scale);
            std::cout << model << ',' << j << ',' << scale << ',' << -1.125 << ',' << error;
            emit(x);
            emit(v);
            emit(r);
            emit(w);
            emit(force);
            emit(applied);
            emit(mv);
            emit(md);
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int model = 0; model < 4; ++model)
        run(model);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/system.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/system"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$out/system" > "$out/system-residuals.csv"
