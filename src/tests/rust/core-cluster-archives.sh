#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-cluster-archives.sh BUILD OUT (shared Chrono_core)
# ChArchiveOutJSON documents of ChParticleCloud and ChConveyor. Each line of core-cluster-archives.txt is a name, a tab and
# the text without tabs and line breaks. SI units. Rows:
#   cloud-sphere     two particles with a sphere of radius 0.25 m and an NSC surface, 3 kg, inertia (1, 2, 3) with the
#                    products (0.1, 0.2, 0.3) kg m^2, after one step of 0.0078125 s under gravity: speeds, accelerations and
#                    a user force and torque on the second one.
#   cloud-box        three particles with a box of 0.5 x 0.25 x 0.125 m and an SMC surface, no step, every flag changed.
#   cloud-plain      one particle without a collision shape; cloud-empty: no particle.
#   NAME-copy        the copy constructor of cloud-sphere and cloud-box; the copies are not in a system.
#   NAME-reread      what a fresh cloud writes after ArchiveIn of the text.
#   conveyor         a belt of 2 x 0.0625 x 1 m that moves with 0.5 m/s, its truss at (1, 2, 3) m turned a quarter about Z,
#                    after ChSystem::Update at 0.25 s with gravity (0, 0, -10) m/s^2: an update sets every value of the text.
#   conveyor-stepped the same after two steps of 0.125 s; the plate has the accelerations that the lock gave it.
#   conveyor-copy    speed, pose and lengths of the plate of a copy of conveyor-stepped, separated by commas.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
cat > "$tmp/clusters.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChConveyor.h"
#include "chrono/physics/ChParticleCloud.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveJSON.h"

using namespace chrono;
using V = ChVector3d;

template <class T>
std::string write(T& value) {
    std::stringstream s;
    {
        ChArchiveOutJSON archive(s);
        archive << CHNVP(value, "value");
    }
    std::string text;
    for (char c : s.str())
        if (c != '\t' && c != '\n' && c != '\r')
            text += c;
    return text;
}

template <class T>
std::string row(const std::string& name, T& value) {
    std::string text = write(value);
    std::cout << name << '\t' << text << '\n';
    return text;
}

void cloud(const std::string& name, ChParticleCloud& value) {
    std::stringstream s(row("cloud-" + name, value));
    ChParticleCloud fresh;
    ChArchiveInJSON archive(s);
    archive >> CHNVP(fresh, "value");
    row("cloud-" + name + "-reread", fresh);
}

int main() {
    {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration(V(0, 0, -9.81));
        auto c = chrono_types::make_shared<ChParticleCloud>();
        c->SetName("gravel");
        c->SetTag(5);
        c->SetMass(3);
        c->SetInertiaXX(V(1, 2, 3));
        c->SetInertiaXY(V(0.1, 0.2, 0.3));
        auto surface = chrono_types::make_shared<ChContactMaterialNSC>();
        surface->SetFriction(0.75f);
        c->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(surface, 0.25));
        c->EnableCollision(true);
        c->AddParticle(ChCoordsys<>(V(1, 2, 3)));
        c->AddParticle(ChCoordsys<>(V(4, 2, 3), QuatFromAngleX(0.5)));
        sys.Add(c);
        c->Particle(1).SetPosDt(V(1, 0, 2));
        c->Particle(1).SetAngVelParent(V(0.5, 1, 2));
        c->GetParticles()[1]->UserForce = V(1, 2, 3);
        c->GetParticles()[1]->UserTorque = V(-0.5, 0.25, 0.125);
        sys.DoStepDynamics(0.0078125);
        cloud("sphere", *c);
        ChParticleCloud copy(*c);
        row("cloud-sphere-copy", copy);
    }
    {
        ChParticleCloud c;
        c.SetName("bricks");
        c.SetTag(-9);
        auto surface = chrono_types::make_shared<ChContactMaterialSMC>();
        surface->SetKn(1.5e5f);
        c.AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(surface, 0.5, 0.25, 0.125));
        for (int i = 0; i < 3; i++)
            c.AddParticle(ChCoordsys<>(V(i, -1, 0.5), QuatFromAngleZ(0.25 * i)));
        c.SetLimitSpeed(true);
        c.SetMaxLinVel(7.5f);
        c.SetMaxAngVel(8.5f);
        c.SetSleepTime(1.5f);
        c.SetSleepMinLinVel(0.3f);
        c.SetSleepMinAngVel(0.2f);
        cloud("box", c);
        ChParticleCloud copy(c);
        row("cloud-box-copy", copy);
    }
    {
        ChParticleCloud c, empty;
        c.AddParticle(ChCoordsys<>(V(1, 2, 3)));
        cloud("plain", c);
        cloud("empty", empty);
    }
    for (bool stepped : {false, true}) {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetMinBounceSpeed(0.15);
        sys.SetGravitationalAcceleration(V(0, 0, -10));
        auto c = chrono_types::make_shared<ChConveyor>(2, 0.0625, 1);
        c->SetName("belt");
        c->SetTag(3);
        c->SetFixed(true);
        c->SetConveyorSpeed(0.5);
        c->SetCoordsys(ChCoordsys<>(V(1, 2, 3), QuatFromAngleZ(CH_PI_2)));
        sys.Add(c);
        if (stepped) {
            sys.DoStepDynamics(0.125);
            sys.DoStepDynamics(0.125);
        } else {
            sys.SetChTime(0.25);
            sys.Update(UpdateFlags::UPDATE_ALL);
        }
        std::string name = stepped ? "conveyor-stepped" : "conveyor";
        std::stringstream s(row(name, *c));
        ChConveyor fresh(1, 1, 1);
        ChArchiveInJSON archive(s);
        archive >> CHNVP(fresh, "value");
        row(name + "-reread", fresh);
        if (stepped) {
            ChConveyor copy(*c);
            auto x = copy.GetCoordsys();
            auto box = std::static_pointer_cast<ChCollisionShapeBox>(
                copy.GetPlate()->GetCollisionModel()->GetShapeInstance(0).shape);
            auto l = box->GetLengths();
            std::cout << std::setprecision(17) << "conveyor-copy\t" << copy.GetConveyorSpeed();
            for (double v : {x.pos.x(), x.pos.y(), x.pos.z(), x.rot.e0(), x.rot.e1(), x.rot.e2(), x.rot.e3(), l.x(), l.y(),
                             l.z()})
                std::cout << ',' << v;
            std::cout << '\n' << std::flush;
            // The destructor of a copy deletes a link whose markers belong to the first conveyor.
            std::_Exit(0);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/clusters.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/clusters"
"$tmp/clusters" > "$out/core-cluster-archives.txt"
