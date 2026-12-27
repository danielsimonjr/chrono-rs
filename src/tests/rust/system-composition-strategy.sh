#!/usr/bin/env bash
# Usage: bash system-composition-strategy.sh BUILD OUT (shared Chrono_core)
# ChSystem::SetMaterialCompositionStrategy in steps, in system-composition-strategy.csv without a header. A ball of 0.5 m and
# 2 kg slides on a fixed box (top at z = 0) with two different surfaces: 60 steps of 1 ms. Columns: kind, laws, step, position[3],
# rotation[4], velocity[3], angular velocity in the body axes[3]. Kinds: 0 ChSystemNSC (PSOR, 50 iterations, tolerance 0) with
# compliant surfaces, cohesion, rolling and spinning friction and no bounce; 1 ChSystemSMC with given
# coefficients and the DMT adhesion;
# 2 ChSystemSMC with material properties and constant adhesion. Laws: 0 no call, 1 the larger value for each coefficient, 2 the
# sum, 3 the mean. The last row of a scene gives, for step 0, the eight values of GetMaterialCompositionStrategy() for 2 and 3.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-composition-strategy.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
using namespace chrono;

struct Laws : ChContactMaterialCompositionStrategy {
    explicit Laws(int code) : code(code) {}
    float f(float a, float b) const { return code == 1 ? std::max(a, b) : code == 2 ? a + b : (a + b) / 2; }
    float CombineFriction(float a, float b) const override { return f(a, b); }
    float CombineCohesion(float a, float b) const override { return f(a, b); }
    float CombineRestitution(float a, float b) const override { return f(a, b); }
    float CombineDamping(float a, float b) const override { return f(a, b); }
    float CombineCompliance(float a, float b) const override { return f(a, b); }
    float CombineAdhesionMultiplier(float a, float b) const override { return f(a, b); }
    float CombineStiffnessCoefficient(float a, float b) const override { return f(a, b); }
    float CombineDampingCoefficient(float a, float b) const override { return f(a, b); }
    int code;
};

int main() {
    std::cout << std::setprecision(17);
    for (int kind = 0; kind < 3; kind++) {
        for (int laws = 0; laws < 4; laws++) {
            std::unique_ptr<ChSystem> sys;
            std::shared_ptr<ChContactMaterial> surface[2];
            for (int i = 0; i < 2; i++) {
                if (kind == 0) {
                    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
                    m->SetCohesion(i ? 0.001f : 0.002f);
                    m->SetCompliance(i ? 1e-5f : 3e-5f);
                    m->SetComplianceT(i ? 4e-6f : 1e-6f);
                    m->SetDampingF(i ? 0.02f : 0.05f);
                    m->SetRollingFriction(i ? 0.02f : 0.01f);
                    m->SetSpinningFriction(i ? 0.004f : 0.03f);
                    surface[i] = m;
                } else {
                    auto m = chrono_types::make_shared<ChContactMaterialSMC>();
                    m->SetKn(i ? 3e4f : 1e4f);
                    m->SetKt(i ? 1e4f : 2e4f);
                    m->SetGn(i ? 40.f : 90.f);
                    m->SetGt(i ? 50.f : 20.f);
                    m->SetAdhesion(i ? 3.f : 1.f);
                    m->SetAdhesionMultDMT(i ? 5.f : 9.f);
                    m->SetYoungModulus(i ? 2e5f : 5e5f);
                    m->SetPoissonRatio(i ? 0.3f : 0.2f);
                    surface[i] = m;
                }
                surface[i]->SetFriction(i ? 0.1f : 0.3f);
                surface[i]->SetRestitution(i ? 0.2f : 0.4f);
            }
            if (kind == 0) {
                sys = std::make_unique<ChSystemNSC>();
                static_cast<ChSystemNSC&>(*sys).SetMinBounceSpeed(10);
                sys->SetSolverType(ChSolver::Type::PSOR);
                sys->GetSolver()->AsIterative()->SetMaxIterations(50);
                sys->GetSolver()->AsIterative()->SetTolerance(0);
            } else {
                auto smc = std::make_unique<ChSystemSMC>();
                smc->UseMaterialProperties(kind == 2);
                smc->SetAdhesionForceModel(kind == 1 ? ChSystemSMC::AdhesionForceModel::DMT : ChSystemSMC::AdhesionForceModel::Constant);
                sys = std::move(smc);
            }
            sys->SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
            sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            if (laws > 0)
                sys->SetMaterialCompositionStrategy(std::make_unique<Laws>(laws));
            auto ball = chrono_types::make_shared<ChBodyEasySphere>(0.5, 1000, false, true, surface[0]);
            ball->SetMass(2);
            ball->SetInertiaXX(ChVector3d(0.2, 0.2, 0.2));
            ball->SetPos(ChVector3d(0, 0, 0.499));
            ball->SetPosDt(ChVector3d(1, 0.3, -1));
            ball->SetAngVelLocal(ChVector3d(0.5, 1, 3));
            sys->AddBody(ball);
            auto floor = chrono_types::make_shared<ChBodyEasyBox>(20, 20, 1, 1000, false, true, surface[1]);
            floor->SetPos(ChVector3d(0, 0, -0.5));
            floor->SetFixed(true);
            sys->AddBody(floor);
            for (int step = 1; step <= 60; step++) {
                sys->DoStepDynamics(1e-3);
                const auto &p = ball->GetPos(), &v = ball->GetPosDt(), w = ball->GetAngVelLocal();
                const auto& q = ball->GetRot();
                std::cout << kind << ',' << laws << ',' << step;
                for (double x : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()})
                    std::cout << ',' << x;
                std::cout << '\n';
            }
            const auto& s = sys->GetMaterialCompositionStrategy();
            std::cout << kind << ',' << laws << ",0," << s.CombineFriction(2, 3) << ',' << s.CombineCohesion(2, 3) << ','
                      << s.CombineRestitution(2, 3) << ',' << s.CombineDamping(2, 3) << ',' << s.CombineCompliance(2, 3) << ','
                      << s.CombineAdhesionMultiplier(2, 3) << ',' << s.CombineStiffnessCoefficient(2, 3) << ','
                      << s.CombineDampingCoefficient(2, 3) << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" \
    -isystem "$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/system-composition-strategy.csv"
