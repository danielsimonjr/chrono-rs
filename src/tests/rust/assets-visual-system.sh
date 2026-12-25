#!/usr/bin/env bash
# Usage: bash assets-visual-system.sh BUILD OUT
# The state of the real ChVisualSystem over three attached systems. clock_gettime of the program
# replaces that of the C library, so the wall clock of ChTimer is a given number. Lines of
# cpp.txt, 17 digits:
#   type NAME VALUE and sky NAME VALUE of the enumerations
#   image_dir of the default settings
#   defaults INITIALIZED CAMERA(-1 of AddCamera) MODEL(-1) SHAPE(-1) RUN POSITION TARGET
#   empty TIME RTF RTF0 then the seven counts without a system
#   system I TIME RTF then the seven counts of system I alone: active bodies, active links,
#     meshes, active shafts, velocity coordinates, constraints, contacts
#   attach N after each AttachSystem, the last one a repeated system
#   total TIME then the seven counts of the visual system and the RTF of the systems 0 to 3
#   rtf A|B CLOCK TIME0 RTF: GetRTF after Render of two visual systems, at a wall clock time
#     and a time of the first system
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-visual-system.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <ctime>
#include <iomanip>
#include <iostream>
#include "chrono/assets/ChVisualModel.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

static double wall = 100;
extern "C" int clock_gettime(clockid_t, struct timespec* t) noexcept {
    t->tv_sec = static_cast<time_t>(std::floor(wall));
    t->tv_nsec = std::lround((wall - std::floor(wall)) * 1e9);
    return 0;
}

struct Visual : ChVisualSystem {};

template <class T>
static void Counts(T& s) {
    std::cout << ' ' << s.GetNumBodies() << ' ' << s.GetNumLinks() << ' ' << s.GetNumMeshes() << ' ' << s.GetNumShafts()
              << ' ' << s.GetNumStates() << ' ' << s.GetNumConstraints() << ' ' << s.GetNumContacts() << '\n';
}

static std::shared_ptr<ChBody> Box(ChSystemNSC& sys, double x, double z, bool fixed) {
    auto body = chrono_types::make_shared<ChBodyEasyBox>(1, 1, 1, 1000, false, true, chrono_types::make_shared<ChContactMaterialNSC>());
    body->SetPos(ChVector3d(x, 0, z));
    body->SetFixed(fixed);
    sys.AddBody(body);
    return body;
}

int main() {
    std::cout << std::setprecision(17);
    using Type = ChVisualSystem::Type;
    std::cout << "type IRRLICHT " << int(Type::IRRLICHT) << "\ntype VSG " << int(Type::VSG) << "\ntype OptiX "
              << int(Type::OptiX) << "\ntype NONE " << int(Type::NONE) << '\n';
    std::cout << "sky DOME " << int(SkyMode::DOME) << "\nsky BOX " << int(SkyMode::BOX) << "\nsky NONE " << int(SkyMode::NONE) << '\n';
    std::cout << "image_dir " << ChVisualSystem::Settings().image_dir << '\n';

    Visual vis;
    auto shape = chrono_types::make_shared<ChVisualShapeBox>(1, 1, 1);
    auto model = chrono_types::make_shared<ChVisualModel>();
    std::cout << "defaults " << vis.IsInitialized() << ' ' << vis.AddCamera(ChVector3d(1, 2, 3)) << ' '
              << vis.AddVisualModel(model, ChFrame<>()) << ' ' << vis.AddVisualModel(shape, ChFrame<>()) << ' ' << vis.Run()
              << ' ' << vis.GetCameraPosition() << ' ' << vis.GetCameraTarget() << '\n';
    std::cout << "empty " << vis.GetSimulationTime() << ' ' << vis.GetRTF() << ' ' << vis.GetSimulationRTF(0);
    Counts(vis);

    // Two active bodies, one asleep and one fixed; a distance link, a disabled spring-damper and
    // two shafts, one of them fixed.
    ChSystemNSC one;
    one.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto a = Box(one, 0, 10, false), b = Box(one, 5, 10, false);
    Box(one, 10, 10, false)->SetSleeping(true);
    Box(one, 15, 10, true);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(a, b, true, VNULL, VNULL, true);
    one.AddLink(rod);
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(a, b, true, VNULL, VNULL);
    one.AddLink(spring);
    for (bool fixed : {false, true}) {
        auto shaft = chrono_types::make_shared<ChShaft>();
        shaft->SetFixed(fixed);
        one.AddShaft(shaft);
    }
    // A box that rests on a fixed box, so that the step creates contacts.
    ChSystemNSC two;
    two.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    two.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    Box(two, 0, 0, true);
    Box(two, 0, 0.99, false);
    // An empty finite element mesh.
    ChSystemNSC three;
    three.AddMesh(chrono_types::make_shared<fea::ChMesh>());

    ChSystemNSC* systems[] = {&one, &two, &three};
    double steps[] = {1e-3, 1e-3, 2e-3};
    double rtf[] = {0.5, 2.25, 0.125};
    for (int i = 0; i < 3; i++) {
        systems[i]->DoStepDynamics(steps[i]);
        systems[i]->SetRTF(rtf[i]);
        Visual alone;
        alone.AttachSystem(systems[i]);
        std::cout << "system " << i << ' ' << alone.GetSimulationTime() << ' ' << alone.GetSimulationRTF(0);
        Counts(alone);
    }
    for (auto sys : {&one, &two, &three, &two}) {
        vis.AttachSystem(sys);
        std::cout << "attach " << vis.GetSystems().size() << '\n';
    }
    std::cout << "total " << vis.GetSimulationTime();
    Counts(vis);
    std::cout << "rtfs";
    for (double v : vis.GetSimulationRTFs())
        std::cout << ' ' << v;
    std::cout << ' ' << vis.GetSimulationRTF(3) << '\n';

    ChSystemNSC clock;
    Visual va, vb;
    va.AttachSystem(&clock);
    vb.AttachSystem(&clock);
    struct Row {
        char name;
        double wall, time;
    };
    // The first call, an advance, a pause, a step back, an advance from the earlier time, then
    // the second visual system: its first call, and an advance that the first one already saw.
    for (Row r : {Row{'A', 100, 0.5}, {'A', 100.25, 1}, {'A', 101, 1}, {'A', 101.5, 0.75}, {'A', 103.5, 1.25},
                  {'B', 104, 1.25}, {'A', 105, 2}, {'B', 106, 2}, {'B', 108, 3}, {'A', 109, 3.5}}) {
        wall = r.wall;
        clock.SetChTime(r.time);
        auto& v = r.name == 'A' ? va : vb;
        v.Render();
        std::cout << "rtf " << r.name << ' ' << r.wall << ' ' << r.time << ' ' << v.GetRTF() << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.txt"
