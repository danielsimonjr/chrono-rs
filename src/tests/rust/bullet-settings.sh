#!/usr/bin/env bash
# bash bullet-settings.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/bullet-settings.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Settings of ChCollisionSystemBullet on a sphere that rests on a box, both
# with an envelope of 0.03 m and a margin of 0.01 m. The first value is the
# kind:
#   0 threshold; from, to, color (one line of the bounding boxes) after
#     SetContactBreakingThreshold
#   1 threshold; contacts, points on both, distance of the first contact
#   2 seconds of both timers after ResetTimers, 1 if both are positive after
#     a collision run
#   3 number of contacts after a run on two threads
#   4 number of contacts after RemoveBody of the sphere (Remove), after it
#     is added and bound again (Add) and after ChSystem::Clear (Clear)
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
using namespace chrono;
using V = ChVector3d;
static void p(double x) { std::cout << ',' << x; }
static void p(const V& v) { p(v.x()), p(v.y()), p(v.z()); }
struct Draw : ChCollisionSystem::VisualizationCallback {
    double threshold = 0;
    void DrawLine(const V& a, const V& b, const ChColor& c) override {
        std::cout << 0;
        p(threshold), p(a), p(b), p(c.R), p(c.G), p(c.B);
        std::cout << '\n';
    }
};
struct Report : ChContactContainer::ReportContactCallback {
    std::vector<double> first;
    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>&, double d, double, const V&, const V&, ChContactable*,
                         ChContactable*, int) override {
        first = {a.x(), a.y(), a.z(), b.x(), b.y(), b.z(), d};
        return false;
    }
};
int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto m = std::make_shared<ChContactMaterialNSC>();
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(m, 2., 2., .5));
    auto ball = std::make_shared<ChBody>();
    ball->SetPos({.1, .2, .5});
    ball->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(m, .25));
    for (auto& b : {floor, ball}) {
        b->EnableCollision(true);
        sys.AddBody(b);
    }
    auto engine = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto draw = std::make_shared<Draw>();
    engine->RegisterVisualizationCallback(draw);
    for (double threshold : {.004, 0., .1, 1.}) {
        ChCollisionSystemBullet::SetContactBreakingThreshold(threshold);
        draw->threshold = threshold;
        sys.ComputeCollisions();
        engine->Visualize(ChCollisionSystem::VIS_Aabb);
        auto report = std::make_shared<Report>();
        sys.GetContactContainer()->ReportAllContacts(report);
        std::cout << 1;
        p(threshold), p(sys.GetNumContacts());
        for (double x : report->first)
            p(x);
        std::cout << '\n';
    }
    const double positive = engine->GetTimerCollisionBroad() > 0 && engine->GetTimerCollisionNarrow() > 0;
    engine->ResetTimers();
    std::cout << 2;
    p(engine->GetTimerCollisionBroad()), p(engine->GetTimerCollisionNarrow()), p(positive);
    std::cout << '\n';
    engine->SetNumThreads(2);
    sys.ComputeCollisions();
    std::cout << 3;
    p(sys.GetNumContacts());
    std::cout << '\n' << 4;
    sys.RemoveBody(ball);
    p(sys.ComputeCollisions());
    sys.AddBody(ball);
    engine->BindItem(ball);
    p(sys.ComputeCollisions());
    sys.Clear();
    p(sys.ComputeCollisions());
    std::cout << '\n';
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/bullet-settings.csv"
