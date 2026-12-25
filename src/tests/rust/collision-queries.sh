#!/usr/bin/env bash
# bash collision-queries.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/collision-queries.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The queries of ChCollisionSystemMulticore on one scene of eleven shapes on
# two bodies, and the archive of the class. collision-queries.csv (the first
# value is the kind):
#   0 body, position, rotation wxyz
#   1 body, type, position, rotation, count, parameters (one shape, as in
#     collision-system.csv)
#   2 shape; the accessors of ConvexShape after a run: Type, A, R, Size, then
#     Radius, Box, Rbox, Capsule, Triangles or Convex as the type stores
#   3 flags, normal scale; from, to, color (one line of Visualize)
#   4 start, end; hit, shape, GetNumBinTests, GetNumShapeTests (ChRayTest)
#   5 GetActiveBoundingBox: flag, corners, before and after the box is set
#     (before, C++ leaves the corners unset: printed as zero)
#   6 GetBoundingBox of the model of a body after the run: inverted flag
#   7 contacts of the run, of a run after the family of a body is changed so
#     that it meets nothing, and of a run after Clear; 1 if Remove throws
#   8 broadphase and narrowphase seconds after ResetTimers, and 1 if both are
#     positive after a run
#   9 GetType, number of contacts that ReportProximities adds
# collision-system-archive.txt: the class and its ChArchiveOutJSON document.
cat >"$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <fstream>
#include <sstream>
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/collision/multicore/ChCollisionModelMulticore.h"
#include "chrono/collision/multicore/ChCollisionSystemMulticore.h"
#include "chrono/collision/multicore/ChConvexShape.h"
#include "chrono/collision/multicore/ChRayTest.h"
#include "chrono/multicore_math/utility.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChProximityContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;

static void p(double x) { std::cout << ',' << x; }
static void p(const real3& v) { p(v.x), p(v.y), p(v.z); }
static void p(const quaternion& q) { p(q.w), p(q.x), p(q.y), p(q.z); }

struct Lines : public ChCollisionSystem::VisualizationCallback {
    int flags = 0;
    void DrawLine(const ChVector3d& from, const ChVector3d& to, const ChColor& c) override {
        std::cout << 3;
        p(flags), p(0.5), p(FromChVector(from)), p(FromChVector(to)), p(c.R), p(c.G), p(c.B);
        std::cout << '\n';
    }
    double GetNormalScale() const override { return 0.5; }
};

struct Near : public ChProximityContainer {
    int n = 0;
    int GetNproximities() const override { return n; }
    void RemoveAllProximities() override { n = 0; }
    void BeginAddProximities() override {}
    void AddProximity(ChCollisionModel*, ChCollisionModel*) override { n++; }
    void EndAddProximities() override {}
    void ReportAllProximities(ReportProximityCallback*) override {}
};

template <class T>
static void archive(std::ostream& out, const char* name) {
    T sys;
    std::stringstream text;
    {
        ChArchiveOutJSON json(text);
        json << CHNVP(sys, "collision_system");
    }
    std::string line, all;
    while (std::getline(text, line)) {
        const auto at = line.find_first_not_of(" \t");
        if (at != std::string::npos)
            all += line.substr(at);
    }
    out << name << '\t' << all << '\n';
}

struct Probe : public ChCollisionSystemMulticore {
    std::shared_ptr<ChCollisionData> data() { return cd_data; }
};

int main(int, char** argv) {
    std::cout << std::setprecision(17);
    std::ofstream text(argv[1]);
    archive<ChCollisionSystemBullet>(text, "ChCollisionSystemBullet");
    archive<ChCollisionSystemMulticore>(text, "ChCollisionSystemMulticore");
    ChSystemNSC sys;
    auto probe = chrono_types::make_shared<Probe>();
    sys.SetCollisionSystem(probe);
    auto lines = chrono_types::make_shared<Lines>();
    probe->RegisterVisualizationCallback(lines);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto body = [&](const ChVector3d& at, const ChQuaterniond& q) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetPos(at);
        b->SetRot(q);
        b->AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
        b->EnableCollision(true);
        std::cout << 0;
        p((double)sys.GetBodies().size()), p(FromChVector(at)), p(FromChQuaternion(q));
        std::cout << '\n';
        return b;
    };
    auto add = [&](std::shared_ptr<ChBody> b, int t, std::shared_ptr<ChCollisionShape> s, const ChFrame<>& f, const std::vector<double>& v) {
        b->AddCollisionShape(s, f);
        std::cout << 1;
        p((double)sys.GetBodies().size()), p(t), p(FromChVector(f.GetPos())), p(FromChQuaternion(f.GetRot())), p((double)v.size());
        for (double x : v)
            p(x);
        std::cout << '\n';
    };
    const ChFrame<> f(ChVector3d(0.1, 0.2, -0.1), QuatFromAngleX(0.4)), g(ChVector3d(-0.2, 0, 0.3), QuatFromAngleZ(-0.7));
    auto a = body(ChVector3d(0.5, 0, 0.1), QuatFromAngleY(0.5));
    add(a, 0, chrono_types::make_shared<ChCollisionShapeSphere>(mat, 0.25), f, {0.25});
    add(a, 1, chrono_types::make_shared<ChCollisionShapeEllipsoid>(mat, ChVector3d(0.5, 1, 1.5)), g, {0.25, 0.5, 0.75});
    add(a, 2, chrono_types::make_shared<ChCollisionShapeBox>(mat, 0.5, 1, 1.5), f, {0.25, 0.5, 0.75});
    add(a, 3, chrono_types::make_shared<ChCollisionShapeRoundedBox>(mat, 0.5, 1, 1.5, 0.125), g, {0.25, 0.5, 0.75, 0.125});
    add(a, 4, chrono_types::make_shared<ChCollisionShapeCylinder>(mat, 0.25, 1.5), f, {0.25, 1.5});
    sys.AddBody(a);
    auto b = body(ChVector3d(0.9, 0.3, -0.2), QuatFromAngleZ(1.1));
    add(b, 5, chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(mat, 0.25, 1.5, 0.125), g, {0.25, 1.5, 0.125});
    add(b, 6, chrono_types::make_shared<ChCollisionShapeCapsule>(mat, 0.25, 1.5), f, {0.25, 1.5});
    add(b, 14, chrono_types::make_shared<ChCollisionShapeCone>(mat, 0.25, 1.5), g, {0.25, 1.5});
    const std::vector<double> hull = {0, 0, 0, 0.5, 0, 0, 0, 0.5, 0, 0, 0, 0.5, 0.25, 0.25, 0.25};
    std::vector<ChVector3d> points;
    for (size_t i = 0; i < hull.size(); i += 3)
        points.push_back(ChVector3d(hull[i], hull[i + 1], hull[i + 2]));
    add(b, 7, chrono_types::make_shared<ChCollisionShapeConvexHull>(mat, points), f, hull);
    add(b, 12, chrono_types::make_shared<ChCollisionShapeTriangle>(mat, points[1], points[2], points[3]), g,
        {0.5, 0, 0, 0, 0.5, 0, 0, 0, 0.5});
    std::reverse(points.begin(), points.end());
    std::vector<double> back;
    for (auto& x : points)
        back.insert(back.end(), {x.x(), x.y(), x.z()});
    add(b, 7, chrono_types::make_shared<ChCollisionShapeConvexHull>(mat, points), g, back);
    sys.AddBody(b);
    sys.ComputeCollisions();
    auto& data = probe->data()->shape_data;
    for (int i = 0; i < (int)probe->data()->num_rigid_shapes; i++) {
        ConvexShape s(i, &data);
        std::cout << 2;
        p(i), p(s.Type()), p(s.A()), p(s.R()), p(s.Size());
        switch (s.Type()) {
            case 0: p(s.Radius()); break;
            case 1: case 2: case 4: case 14: p(s.Box()); break;
            case 3: case 5: p(s.Rbox().x), p(s.Rbox().y), p(s.Rbox().z), p(s.Rbox().w); break;
            case 6: p(s.Capsule().x), p(s.Capsule().y); break;
            case 12: p(s.Triangles()[0]), p(s.Triangles()[1]), p(s.Triangles()[2]); break;
            case 7: for (int k = 0; k < s.Size(); k++) p(s.Convex()[k]); break;
        }
        std::cout << '\n';
    }
    for (int flags : {1, 2, 4}) {
        lines->flags = flags;
        probe->Visualize(flags);
    }
    std::vector<std::pair<real3, real3>> rays = {{{2, 0.2, 0}, {-2, 0.2, 0}}, {{-1, -1, -1}, {2, 1.5, 1.2}}, {{0.5, 0, 3}, {0.5, 0.1, -3}},
        {{0.9, 0.3, 3}, {0.7, 0.3, -3}}, {{5, 5, 5}, {6, 6, 6}}, {{0.5, 0, 0.1}, {3, 0.1, 0.2}}, {{-3, 1.4, 0.1}, {3, 1.4, 0.1}},
        {{1.2, -3, -0.3}, {1.1, 3, 0.4}}};
    for (auto& [from, to] : rays) {
        ChRayTest tester(probe->data());
        ChRayTest::RayHitInfo info;
        info.shapeID = 0;
        const bool hit = tester.Check(from, to, info);
        std::cout << 4;
        p(from), p(to), p(hit), p(hit ? info.shapeID : 0), p(tester.GetNumBinTests()), p(tester.GetNumShapeTests());
        std::cout << '\n';
    }
    ChVector3d lo, hi;
    std::cout << 5;
    p(probe->GetActiveBoundingBox(lo, hi)), p(real3(0)), p(real3(0));
    std::cout << '\n';
    for (auto& x : sys.GetBodies()) {
        const ChAABB box = static_cast<ChCollisionModelMulticore*>(x->GetCollisionModel()->GetImplementation())->GetBoundingBox();
        std::cout << 6;
        p(x->GetIndex()), p(box.IsInverted());
        std::cout << '\n';
    }
    const double positive = probe->GetTimerCollisionBroad() > 0 && probe->GetTimerCollisionNarrow() > 0;
    probe->ResetTimers();
    std::cout << 8;
    p(probe->GetTimerCollisionBroad()), p(probe->GetTimerCollisionNarrow()), p(positive);
    std::cout << '\n';
    Near near;
    probe->ReportProximities(&near);
    std::cout << 9;
    p((int)probe->GetType()), p(near.GetNproximities());
    std::cout << '\n';
    const double first = sys.GetNumContacts();
    b->GetCollisionModel()->SetFamily(3);
    for (int k = 0; k < 15; k++)
        b->GetCollisionModel()->DisallowCollisionsWith(k);
    sys.ComputeCollisions();
    const double second = sys.GetNumContacts();
    b->GetCollisionModel()->AllowCollisionsWith(0);
    probe->Clear();
    // ReportContacts would read the models that Clear has freed.
    probe->PreProcess();
    probe->Run();
    const double third = probe->data()->num_rigid_contacts;
    bool thrown = false;
    try {
        probe->Remove(b->GetCollisionModel());
    } catch (const std::runtime_error&) {
        thrown = true;
    }
    std::cout << 7;
    p(first), p(second), p(third), p(thrown);
    std::cout << '\n';
    probe->EnableActiveBoundingBox(ChVector3d(-1, -2, -3), ChVector3d(4, 5, 6));
    const bool on = probe->GetActiveBoundingBox(lo, hi);
    std::cout << 5;
    p(on), p(FromChVector(lo)), p(FromChVector(hi));
    std::cout << '\n';
}
CPP
"$compiler" -std=c++17 -O2 -DNDEBUG -ffp-contract=off -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_CPP \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_CPP -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono/collision/multicore/"{ChRayTest,ChCollisionUtilsPRIMS}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" "$out/collision-system-archive.txt" >"$out/collision-queries.csv" 2>"$tmp/log"
