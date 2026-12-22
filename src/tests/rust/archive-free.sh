#!/usr/bin/env bash
# bash archive-free.sh [--moving] BUILD OUT [REWRITTEN_CHECKPOINT_DIR]
# Free rigid assemblies: one rotating body, a spring-only pair, one and
# two floating spherical joints. All cases include gravity and an off-center
# force. The last three add a nonstiff TSDA between the first and last COMs.
# Rows: case, restart, step, time, then one 13-value block per body
# (position, WXYZ, world velocity and angular velocity), followed by
# last body's ChForce (world force, local torque), TSDA length, rate and
# force if present, then GetReaction2 (local force, torque) per joint.
# --moving starts all bodies in a common rigid velocity field and adds a
# nonzero spin without calling Update. The TSDA-only pair also stretches.
set -euo pipefail
name=archive-free
if [[ ${1:-} == --moving ]]; then
    name=archive-moving
    shift
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChForce.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
constexpr double dt = 1. / 128.;

void save(ChSystemNSC& sys, const std::string& file) {
    std::ofstream out(file);
    {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(sys);
    }
    out.close();
    if (!out) throw std::runtime_error("failed export");
}

void setup(ChSystemNSC& sys, int id, bool moving) {
    const int count[] = {1, 2, 2, 3};
    sys.SetGravitationalAcceleration({.25, -.5, -2.});
    for (int i = 0; i < count[id]; ++i) {
        auto body = std::make_shared<ChBody>();
        body->SetPos({double(i), 0., .25 * i});
        body->SetRot(QuatFromAngleY(.375) * QuatFromAngleX(.25 * (i+1)));
        body->SetMass(i + 2.);
        body->SetInertiaXX({.5, .75, 1.});
        if (moving) {
            const ChVector3d spin(.75, -1.25, .5);
            body->SetPosDt(ChVector3d(.5 + (id == 1 ? .125 * i : 0.), .25, -.125) + Vcross(spin, body->GetPos()));
            body->SetAngVelParent(spin);
        }
        sys.AddBody(body);
    }
    const auto& bodies = sys.GetBodies();
    auto force = std::make_shared<ChForce>();
    bodies.back()->AddForce(force);
    force->SetFrame(ChForce::BODY);
    force->SetAlignment(ChForce::WORLD_DIR);
    force->SetApplicationPointRel({.375,-.25,.125});
    force->SetMagnitudeModulation(std::make_shared<ChFunctionRamp>(1., -4.));
    force->SetDirAbs(VECT_Y);
    force->SetForceMagnitude(12.);
    if (id == 0) return;
    auto spring = std::make_shared<ChLinkTSDA>();
    spring->Initialize(bodies.front(), bodies.back(), true, VNULL, VNULL);
    spring->SetSpringCoefficient(24.);
    spring->SetDampingCoefficient(2.);
    spring->SetRestLength(.875 * (count[id]-1));
    sys.AddLink(spring);
    for (int j = 1; j < id; ++j) {
        auto joint = std::make_shared<ChLinkLockSpherical>();
        ChFrame<> frame({j-.5,.125,.25*(j-.5)}, QuatFromAngleX(.31));
        joint->Initialize(bodies[j-1], bodies[j], frame);
        sys.AddLink(joint);
    }
}

void replay(int id, const std::string& file, const std::string& checkpoint, bool resume) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    std::ifstream in(file);
    if (!in) throw std::runtime_error("missing input " + file);
    ChArchiveInJSON archive(in);
    archive >> CHNVP(sys);
    auto field = [](double x) {
        if (!std::isfinite(x)) throw std::runtime_error("nonfinite trajectory");
        std::cout << ',' << x;
    };
    auto vec = [&](const ChVector3d& v) { field(v.x()); field(v.y()); field(v.z()); };
    for (int step = resume ? 9 : 1; step <= 16; ++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (!resume && step == 8) save(sys, checkpoint);
        std::cout << id << ',' << resume << ',' << step;
        field(sys.GetChTime());
        for (const auto& body : sys.GetBodies()) {
            vec(body->GetPos());
            auto q = body->GetRot();
            field(q.e0()); field(q.e1()); field(q.e2()); field(q.e3());
            vec(body->GetPosDt());
            vec(body->GetAngVelParent());
        }
        ChVector3d force, torque;
        sys.GetBodies().back()->GetForces().at(0)->GetBodyForceTorque(force, torque);
        vec(force);
        vec(torque);
        for (const auto& link : sys.GetLinks()) {
            if (auto spring = std::dynamic_pointer_cast<ChLinkTSDA>(link)) {
                field(spring->GetLength());
                field(spring->GetVelocity());
                field(spring->GetForce());
            } else {
                auto reaction = link->GetReaction2();
                vec(reaction.force);
                vec(reaction.torque);
            }
        }
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    const std::string name(argv[2]);
    std::cout << std::setprecision(17);
    for (int id = 0; id < 4; ++id) {
        ChSystemNSC sys;
        setup(sys, id, name == "archive-moving");
        const auto suffix = std::to_string(id) + ".json";
        const auto initial = argv[1] + ("/" + name + "-" + suffix);
        const auto checkpoint = "/" + name + "-resume-" + suffix;
        save(sys, initial);
        replay(id, initial, argv[1] + checkpoint, false);
        replay(id, (argc == 4 ? argv[3] : argv[1]) + checkpoint, "", true);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$name" "${@:3}" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//' "$out/$name"-{,resume-}{0..3}.json
