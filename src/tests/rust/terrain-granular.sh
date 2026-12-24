#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-granular.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-granular.csv from GranularTerrain.cpp, and the verbose
# messages of scene 2 in terrain-granular.txt. Each row starts with the scene and
# a kind:
#   0: front, rear, left, right, bottom, number of particles, envelope;
#   1: particle, tag, position, velocity, mass, moment of inertia, after Initialize;
#   2: visual shape of the ground body: 0 (sphere) or 1 (box), position, then the
#      radius or the three lengths;
#   3: query: location, GetPoint, GetHeight, GetNormal, GetCoefficientFriction;
#   4: contact of the custom collision callback: probe, body, normal, point on the
#      ground, point on the body, distance, effective radius;
#   5: step, PatchMoved, front, rear, after Synchronize at the start of the step;
#   6: step, particle, position, velocity of a particle that Synchronize relocated;
#   7: step, particle, position, velocity, rotation (w, x, y, z), angular velocity
#      in world axes, after the step.
# Bodies are numbered in the order of the system: 0 is the ground, then the
# particles, then the bodies of the scene.
# Scene 0: NSC, default material and envelope, at least 90 particles, boundary
#   visualization. Probe 0 moves six particles to the walls and adds a body with
#   tag 150 at the bottom. The last query has every particle below the bottom.
# Scene 1: NSC, 4 x 3 spheres fixed to the bottom, envelope 4 mm, friction
#   functor. Probe 0 places particles between the fixed spheres; probe 1 past the
#   rear and front walls, where the compiled lattice goes on without spheres.
# Scene 2: SMC, set material, moving patch behind a body at 4 m/s, 300 steps of
#   0.2 ms.
# Scene 3: NSC, one layer thrown at the bottom and two walls, 100 steps of 2 ms.
set -euo pipefail
if (( $# != 2 )); then
    echo "usage: $0 BUILD OUT" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
cat > "$out/terrain-granular.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
// The envelope has no getter: read it through the class layout.
#define private public
#include "chrono_vehicle/terrain/GranularTerrain.h"
#undef private
#include "chrono_vehicle/terrain/GranularTerrain.cpp"

using namespace chrono;
using namespace chrono::vehicle;

std::ofstream out;

struct Friction : public ChTerrain::FrictionFunctor {
    float operator()(const ChVector3d& loc) override { return float(0.5 + 0.1 * loc.x() - 0.2 * loc.y()); }
};

void Put(const ChVector3d& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

struct Contacts : public ChContactContainer::ReportContactCallback {
    int scene, probe;
    ChSystem* sys;
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance,
                         double eff_radius, const ChVector3d&, const ChVector3d&, ChContactable* a, ChContactable* b,
                         int) override {
        if (a != sys->GetBodies()[0].get())
            return true;
        int index = 0;
        while (sys->GetBodies()[index].get() != b)
            index++;
        out << scene << ",4," << probe << ',' << index;
        Put(plane.GetAxisX());
        Put(pA);
        Put(pB);
        out << ',' << distance << ',' << eff_radius << '\n';
        return true;
    }
};

void Query(int scene, const GranularTerrain& terrain, const ChVector3d& loc) {
    out << scene << ",3";
    Put(loc);
    Put(terrain.GetPoint(loc));
    out << ',' << terrain.GetHeight(loc);
    Put(terrain.GetNormal(loc));
    out << ',' << double(terrain.GetCoefficientFriction(loc)) << '\n';
}

void Probe(int scene, int probe, ChSystem* sys) {
    sys->ComputeCollisions();
    auto report = chrono_types::make_shared<Contacts>();
    report->scene = scene;
    report->probe = probe;
    report->sys = sys;
    sys->GetContactContainer()->ReportAllContacts(report);
}

void Run(int scene) {
    std::shared_ptr<ChSystem> sys;
    if (scene == 2)
        sys = chrono_types::make_shared<ChSystemSMC>();
    else
        sys = chrono_types::make_shared<ChSystemNSC>();
    sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys->SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    GranularTerrain terrain(sys.get());
    ChVector3d center(1, 2, 0.5), vel(0, 0, 0);
    double length = 0.4, width = 0.3, radius = 0.03, density = 2000;
    int layers = 2;
    std::shared_ptr<ChBody> tracked;
    if (scene == 0) {
        terrain.SetMinNumParticles(90);
        terrain.EnableVisualization(true);
    } else if (scene == 1) {
        terrain.EnableRoughSurface(4, 3);
        terrain.SetCollisionEnvelope(0.004);
        terrain.RegisterFrictionFunctor(chrono_types::make_shared<Friction>());
        vel = ChVector3d(0.1, 0.2, -0.3);
    } else if (scene == 2) {
        ChContactMaterialData m;
        m.mu = 0.5f;
        m.cr = 0.25f;
        m.Y = 1e6f;
        terrain.SetContactMaterial(m.CreateMaterial(ChContactMethod::SMC));
        terrain.SetCollisionEnvelope(0.01);
        tracked = chrono_types::make_shared<ChBody>();
        tracked->SetPos(ChVector3d(0.9, 2, 1));
        tracked->SetPosDt(ChVector3d(4, 0, 0));
        terrain.EnableMovingPatch(tracked, 0.25, 0.15, ChVector3d(0, 0.2, -3));
        terrain.EnableVerbose(true);
        vel = ChVector3d(0.4, 0.2, -2);
    } else {
        length = 0.6;
        width = 0.5;
        layers = 1;
        vel = ChVector3d(1.5, 1, -1);
    }
    std::ofstream text;
    std::streambuf* screen = std::cout.rdbuf();
    if (scene == 2) {
        text.open("terrain-granular.txt");
        std::cout.rdbuf(text.rdbuf());
    }
    terrain.Initialize(center, length, width, layers, radius, density, vel);
    int particles = terrain.GetNumParticles();
    if (scene == 2)
        sys->AddBody(tracked);
    if (scene == 0) {
        auto extra = chrono_types::make_shared<ChBody>();
        extra->SetTag(150);
        extra->SetPos(ChVector3d(0.5, 0.5, 0.52));
        extra->AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
        sys->AddBody(extra);
    }
    const auto& bodies = sys->GetBodies();
    out << scene << ",0," << terrain.GetPatchFront() << ',' << terrain.GetPatchRear() << ',' << terrain.GetPatchLeft()
        << ',' << terrain.GetPatchRight() << ',' << terrain.GetPatchBottom() << ',' << particles << ','
        << terrain.m_envelope << '\n';
    for (int i = 1; i <= particles; i++) {
        out << scene << ",1," << i << ',' << bodies[i]->GetTag();
        Put(bodies[i]->GetPos());
        Put(bodies[i]->GetPosDt());
        out << ',' << bodies[i]->GetMass() << ',' << bodies[i]->GetInertiaXX().x() << '\n';
    }
    for (const auto& s : terrain.GetGroundBody()->GetVisualModel()->GetShapeInstances()) {
        auto box = std::dynamic_pointer_cast<ChVisualShapeBox>(s.shape);
        out << scene << ",2," << (box ? 1 : 0);
        Put(s.frame.GetPos());
        if (box)
            Put(box->GetLengths());
        else
            out << ',' << std::dynamic_pointer_cast<ChVisualShapeSphere>(s.shape)->GetRadius();
        out << '\n';
    }
    Query(scene, terrain, ChVector3d(1.1, 1.95, 3));
    Query(scene, terrain, ChVector3d(-20, 7, 0));

    const double bottom = 0.5;
    if (scene == 0) {
        bodies[1]->SetPos(ChVector3d(1, 2, bottom + 0.02));                    // bottom
        bodies[2]->SetPos(ChVector3d(0.95, 2.125, bottom + 0.2));              // left
        bodies[3]->SetPos(ChVector3d(0.95, 1.875, bottom + 0.2));              // right
        bodies[4]->SetPos(ChVector3d(1.175, 2, bottom + 0.2));                 // front
        bodies[5]->SetPos(ChVector3d(0.825, 2, bottom + 0.2));                 // rear
        bodies[6]->SetPos(ChVector3d(1.18, 2.13, bottom + 0.0325));            // corner, bottom within the envelope
        Probe(scene, 0, sys.get());
        for (int i = 1; i <= particles; i++)
            bodies[i]->SetPos(ChVector3d(1, 2, bottom - 0.1 * i));
        bodies[particles + 1]->SetPos(ChVector3d(0, 0, -99));
        Query(scene, terrain, ChVector3d(1, 2, 1));
    } else if (scene == 1) {
        // Fixed spheres at x = 0.8 + 0.4/3 i, y = 1.85 + 0.15 j, z = 0.53.
        bodies[1]->SetPos(ChVector3d(0.94, 2.01, bottom + 0.085));
        bodies[2]->SetPos(ChVector3d(1.0, 1.93, bottom + 0.035));
        bodies[3]->SetPos(ChVector3d(1.195, 2.145, bottom + 0.08));
        bodies[4]->SetPos(ChVector3d(0.805, 1.855, bottom + 0.0899));
        bodies[5]->SetPos(ChVector3d(0.81, 1.86, bottom + 0.0901));
        Probe(scene, 0, sys.get());
        bodies[1]->SetPos(ChVector3d(0.7, 2.0, bottom + 0.05));
        bodies[2]->SetPos(ChVector3d(1.31, 2.0, bottom + 0.05));
        bodies[3]->SetPos(ChVector3d(1.0, 2.31, bottom + 0.05));
        Probe(scene, 1, sys.get());
    }

    int steps = scene == 2 ? 300 : scene == 3 ? 100 : 0;
    double dt = scene == 2 ? 2e-4 : 2e-3;
    for (int s = 1; s <= steps; s++) {
        std::vector<ChVector3d> before;
        for (const auto& b : bodies)
            before.push_back(b->GetPos());
        terrain.Synchronize(sys->GetChTime());
        if (terrain.PatchMoved() || s == 1)
            out << scene << ",5," << s << ',' << terrain.PatchMoved() << ',' << terrain.GetPatchFront() << ','
                << terrain.GetPatchRear() << '\n';
        for (int i = 1; i <= particles; i++) {
            if ((bodies[i]->GetPos() - before[i]).Length() > 0) {
                out << scene << ",6," << s << ',' << i;
                Put(bodies[i]->GetPos());
                Put(bodies[i]->GetPosDt());
                out << '\n';
            }
        }
        if (!sys->DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        if (s % (steps / 10) != 0)
            continue;
        for (int i = 1; i <= particles; i++) {
            out << scene << ",7," << s << ',' << i;
            Put(bodies[i]->GetPos());
            Put(bodies[i]->GetPosDt());
            auto q = bodies[i]->GetRot();
            out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            Put(bodies[i]->GetAngVelParent());
            out << '\n';
        }
    }
    std::cout.rdbuf(screen);
}

int main() {
    out.open("terrain-granular.csv");
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << std::setprecision(17);
    for (int scene = 0; scene < 4; scene++)
        Run(scene);
    return 0;
}
CPP
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
"${CXX:-$compiler}" "${flags[@]}" "$out/terrain-granular.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/terrain-granular"
(cd "$out" && timeout 300 "$out/terrain-granular")
