#!/usr/bin/env bash
# bash spring-ode.sh BUILD OUT
# ChLinkTSDA with a force functor and an ODE of two states in the EULER_IMPLICIT_LINEARIZED steps of ChSystemNSC, 200
# steps of each scene. With u = (1, time, length - rest length, velocity) the law is y' = A y + B u, F = C y + D u.
# Scene 0: body 1 fixed, body 2 hangs from it. Scene 1: two free bodies, a law that reads the time, and a stiffer one.
# Headerless cpp.csv; the first two fields are the scene and the step, 0 for the start:
#   time, then position, rotation, velocity and local angular velocity (13) of each body, the two states, GetLength,
#   GetVelocity and GetForce
# cpp.txt: the ChCheckpointASCII file of scene 1 after step 100
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/spring-ode.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

struct Law {
    double y0[2], a[2][2], b[2][4], c[2], d[4];
};
const Law laws[2] = {{{0.01, -0.02}, {{-20, 5}, {3, -40}}, {{0.1, 0, 2, 0.5}, {0, 0, -1, 4}}, {300, -150}, {0, 0, -400, -8}},
                     {{0, 0.05}, {{-60, 0}, {10, -15}}, {{0, 0.3, 5, 1}, {0.2, -0.1, 0, 2}}, {-500, 200}, {2, 5, -900, -12}}};

double input(const double (&row)[4], double t, double x, double v) {
    double sum = 0;
    const double u[4] = {1, t, x, v};
    for (int i = 0; i < 4; i++)
        sum += row[i] * u[i];
    return sum;
}

struct Force : ChLinkTSDA::ForceFunctor {
    const Law& law;
    Force(const Law& l) : law(l) {}
    double evaluate(double t, double rest, double length, double vel, const ChLinkTSDA& link) override {
        double sum = input(law.d, t, length - rest, vel);
        for (int j = 0; j < 2; j++)
            sum += law.c[j] * link.GetStates()(j);
        return sum;
    }
};

struct Ode : ChLinkTSDA::ODE {
    const Law& law;
    Ode(const Law& l) : law(l) {}
    unsigned int GetNumStates() const override { return 2; }
    void SetInitialConditions(ChVectorDynamic<>& y, const ChLinkTSDA&) override { y(0) = law.y0[0], y(1) = law.y0[1]; }
    void CalculateRHS(double t, const ChVectorDynamic<>& y, ChVectorDynamic<>& f, const ChLinkTSDA& link) override {
        for (int i = 0; i < 2; i++) {
            f(i) = input(law.b[i], t, link.GetLength() - link.GetRestLength(), link.GetVelocity());
            for (int j = 0; j < 2; j++)
                f(i) += law.a[i][j] * y(j);
        }
    }
};

int main(int, char** argv) {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 2; scene++) {
        ChSystemNSC system;
        system.SetGravitationalAcceleration(ChVector3d(0, 0, scene ? -1.5 : -9.81));
        std::shared_ptr<ChBody> bodies[2];
        for (int i = 0; i < 2; i++) {
            auto body = bodies[i] = chrono_types::make_shared<ChBody>();
            body->SetMass(1.5 + i);
            body->SetInertiaXX(ChVector3d(0.02, 0.03 + 0.01 * i, 0.05));
            body->SetPos(ChVector3d(0.1 * i, -0.2 * i, 2 - i));
            body->SetRot(QuatFromAngleAxis(0.3 + 0.4 * i, ChVector3d(1, 2, -1).GetNormalized()));
            body->SetFixed(scene == 0 && i == 0);
            if (!body->IsFixed()) {
                body->SetPosDt(ChVector3d(0.2, -0.1 * i, 0.3));
                body->SetAngVelLocal(ChVector3d(1, -0.5, 0.7 * i));
            }
            system.AddBody(body);
        }
        auto force = chrono_types::make_shared<Force>(laws[scene]);
        auto ode = chrono_types::make_shared<Ode>(laws[scene]);
        auto link = chrono_types::make_shared<ChLinkTSDA>();
        link->SetRestLength(0.9);
        link->Initialize(bodies[0], bodies[1], true, ChVector3d(0.05, 0.02, -0.04), ChVector3d(-0.03, 0.06, 0.1));
        link->RegisterForceFunctor(force);
        link->RegisterODE(ode.get());
        system.AddLink(link);
        system.Update(0.0, UpdateFlags::UPDATE_ALL);
        for (int step = 0; step <= 200; step++) {
            if (step)
                system.DoStepDynamics(2e-3);
            std::cout << scene << ',' << step << ',' << system.GetChTime();
            for (auto& body : bodies) {
                auto p = body->GetPos(), v = body->GetPosDt(), w = body->GetAngVelLocal();
                auto q = body->GetRot();
                std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2()
                          << ',' << q.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y()
                          << ',' << w.z();
            }
            std::cout << ',' << link->GetStates()(0) << ',' << link->GetStates()(1) << ',' << link->GetLength() << ','
                      << link->GetVelocity() << ',' << link->GetForce() << '\n';
            if (scene == 1 && step == 100) {
                ChCheckpointASCII file(ChCheckpoint::Type::SYSTEM);
                file.Save(&system);
                file.WriteFile(argv[1]);
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/cpp.txt" > "$out/cpp.csv"
