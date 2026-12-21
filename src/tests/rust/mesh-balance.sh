#!/usr/bin/env bash
# bash mesh-balance.sh BUILD OUT [--trace] (shared Chrono_core, default float Bullet)
# Dynamic floor, compound middle and driver. World forces at fixed offsets
# from each COM. Repeat all six insertion permutations of the three roles.
# Row: insertion order (3), step, push, three post-step states (position,
# quaternion wxyz, velocity, world spin), then two contacts (bottom first)
# as gap, normal, lower and upper points, force and direct couple on upper.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ $(setting CH_USE_BULLET_DOUBLE) != OFF ]]; then
    echo 'Use a build with CH_USE_BULLET_DOUBLE=OFF' >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-balance.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
case ${3:-} in
    ""|--trace) ;;
    *) echo "Unknown mode $3" >&2; exit 1 ;;
esac
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include <fstream>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace chrono;
void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

using V = ChVector3d;
constexpr double dt = 1./1024;
struct Pair {
    bool present = false;
    double gap;
    V n, lower, upper, force, torque;
};

struct Report : ChContactContainer::ReportContactCallback {
    std::array<std::shared_ptr<ChBody>,3> body;
    std::array<Pair,2> pairs;
    int role(ChContactable* c) const {
        for (int i=0; i<3; i++) if (body[i].get()==c) return i;
        throw std::runtime_error("unknown contact body");
    }
    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane,
                         double gap, double radius, const V& force, const V& couple,
                         ChContactable* first, ChContactable* second, int) override {
        int i=role(first), j=role(second);
        if (std::abs(i-j) != 1) throw std::runtime_error("nonadjacent contacts");
        auto& p = pairs[std::min(i,j)];
        if (p.present) throw std::runtime_error("unexpected extra witness");
        double sign=i<j ? 1. : -1.;
        p={true,gap,sign*plane.GetAxisX(),i<j?a:b,i<j?b:a,sign*(plane*force),sign*(plane*couple)};
        return true;
    }
};

void run(const std::array<int,3>& order, std::ofstream* trace=nullptr,
         int budget=300, int steps=16, bool perturb=false) {
    ChSystemNSC sys;
    sys.SetMaxPenetrationRecoverySpeed(.002);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(budget);
    auto record = std::dynamic_pointer_cast<ChIterativeSolverVI>(sys.GetSolver());
    if (trace) record->SetRecordViolation(true);
    solver->SetTolerance(1e-11);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration({0,0,-9.81});
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(.0625f);
    material->SetRestitution(0);
    material->SetRollingFriction(1.f/128);
    material->SetSpinningFriction(1.f/256);
    auto report=std::make_shared<Report>();
    auto& bodies=report->body;
    for (int i: order) {
        auto body = std::make_shared<ChBody>();
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        body->SetMass(i==1 && perturb ? std::nextafter(4.,5.) : 5.-i);
        body->SetPos({0.,0.,i*(.1875-dt)});
        if (i==0) {
            body->SetInertiaXX({1.5,2,2.25});
            body->SetInertiaXY({-.125,.25,.0625});
            mesh->GetCoordsVertices() = {{-1,-1,0},{1,-1,0},{0,1,0}};
            body->SetAngVelParent({-.00125,.0025,-.005});
            body->SetPosDt({-.0005,.001,.1});
        } else if (i==1) {
            body->SetInertiaXX({1.5,1.875,2});
            body->SetInertiaXY({.125,-.0625,.125});
            mesh->GetCoordsVertices() = {
                {.0625,0,-.125},{-.2,.2,0},{.2,.2,0},
                {-.5,-.5,.125},{.5,-.5,.125},{0,.5,.125}};
            body->SetAngVelParent({.00125,-.00125,.005});
            body->SetPosDt({.0008,-.0004,0});
        } else {
            body->SetInertiaXX({1.25,1.5,2});
            body->SetInertiaXY({.125,.0625,-.125});
            mesh->GetCoordsVertices() = {{-.0625,0,0},{-.2,.2,.25},{.2,.2,.25}};
            body->SetAngVelParent({.005,.01,.02});
            body->SetPosDt({.001,.0002,-.125});
        }
        mesh->GetIndicesVertices()={{0,1,2}};
        if (i==1) mesh->GetIndicesVertices().push_back({3,4,5});
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,false,false,1./32));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        sys.AddBody(body);
        bodies[i]=body;
    }
    auto lower = bodies[0]->AddAccumulator();
    auto upper = bodies[2]->AddAccumulator();
    for (int step=1; step<=steps; ++step) {
        double push = 64 + 8*((step-1)/4);
        V load(push/8,-push/16,push);
        V arm(.125,-.0625,0.);
        bodies[0]->EmptyAccumulator(lower);
        bodies[2]->EmptyAccumulator(upper);
        bodies[0]->AccumulateForce(lower,load,bodies[0]->GetPos()+arm,false);
        bodies[2]->AccumulateForce(upper,-load,bodies[2]->GetPos()-arm,false);
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("step failed");
        if (trace) {
            auto& history=record->GetViolationHistory();
            auto& deltas=record->GetDeltalambdaHistory();
            int count=record->GetIterations();
            if (count!=budget) throw std::runtime_error("unexpected early convergence");
            int best=1+int(std::min_element(history.begin(),history.begin()+count)-history.begin());
            std::cout << budget << ',' << perturb << ',' << best << ',' << history.at(count-1) << ',';
            if (budget<=50 || step==21) {
                for (int k=0; k<count; ++k)
                    *trace << budget << ',' << perturb << ',' << step << ',' << k+1 << ','
                           << history.at(k) << ',' << deltas.at(k) << '\n';
            }
        }
        std::cout << order[0] << ',' << order[1] << ',' << order[2] << ',' << step << ',' << push;
        for (const auto& body : bodies) {
            xyz(body->GetPos());
            auto q=body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
        }
        report->pairs={};
        sys.GetContactContainer()->ReportAllContacts(report);
        for (const auto& p : report->pairs) {
            if (!p.present) throw std::runtime_error("missing contact");
            std::cout << ',' << p.gap;
            xyz(p.n); xyz(p.lower); xyz(p.upper); xyz(p.force); xyz(p.torque);
        }
        std::cout << '\n';
    }
}
int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc==2) {
        std::ofstream trace(argv[1]);
        trace.exceptions(std::ios::failbit | std::ios::badbit);
        trace << std::setprecision(17);
        run({0,1,2}, &trace, 50, 24);
        run({0,1,2}, &trace, 20, 48);
        run({0,1,2}, &trace, 300, 21);
        run({0,1,2}, &trace, 300, 21, true);
        return 0;
    }
    std::array<int,3> order{0,1,2};
    do { run(order); } while (std::next_permutation(order.begin(),order.end()));
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
if [[ ${3:-} == --trace ]]; then
    "$tmp/reference" "$out/history.csv" > "$out/cpp.csv"
else
    "$tmp/reference" > "$out/cpp.csv"
fi
