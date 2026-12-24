#!/usr/bin/env bash
# Usage: bash precice-mbs.sh BUILD OUT
# The real ChPreciceAdapterMbs.cpp and ChPreciceAdapter.cpp compiled against the
# in-memory precice::Participant of precice-mock.hpp (the scripted partner of
# precice-adapter.sh). Two ChBodyAuxRef bodies in a ChSystemNSC are coupled
# through rigid-body reference and point meshes; inputs are
# rust/tests/precice/mbs*. Each CSV row is case, event code, then numbers
# (see rust/tests/precice_mbs.rs). Events: 2 before a step (time, then per
# body the force in world axes and the torque in body axes of the coupling
# accumulator), 5 after a step (time, step, then per body the reference
# position, rotation, COM velocity and angular velocity in world axes),
# 11-16 the partner calls, 99 an exception.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-mbs.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/precice"
cp "$root/src/tests/rust/precice-mock.hpp" "$tmp/precice/precice.hpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_precice/ChPreciceAdapterMbs.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/functions/ChFunctionRamp.h"
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
using namespace chrono::ch_precice;
using mock::row;

struct Options {
    std::string yaml = "mbs-3d.yaml";
    double step = 0.05;
    bool points = true;
    bool frame = false;
};

class Mbs : public ChPreciceAdapterMbs {
  public:
    Mbs(const std::string& xml, std::shared_ptr<ChSystem> sys, double step, const std::string& yaml)
        : ChPreciceAdapterMbs(xml, sys, step) {
        ReadParticipantConfigurationYAML(yaml);
    }
};

static void push(std::vector<double>& v, const ChVector3d& a) {
    v.insert(v.end(), {a.x(), a.y(), a.z()});
}

struct Before : public ChPreciceAdapterMbs::BeforeStepDynamicsCallback {
    std::vector<std::shared_ptr<ChBodyAuxRef>> bodies;
    void OnStepDynamics(double time, double) override {
        std::vector<double> v = {time};
        for (const auto& b : bodies) {
            push(v, b->GetAccumulatedForce(0));
            push(v, b->GetAccumulatedTorque(0));
        }
        row(2, v);
    }
};

struct After : public ChPreciceAdapterMbs::AfterStepDynamicsCallback {
    std::vector<std::shared_ptr<ChBodyAuxRef>> bodies;
    void OnStepDynamics(double time, double step) override {
        std::vector<double> v = {time, step};
        for (const auto& b : bodies) {
            const auto& ref = b->GetFrameRefToAbs();
            push(v, ref.GetPos());
            const auto& q = ref.GetRot();
            v.insert(v.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
            push(v, b->GetPosDt());
            push(v, b->GetAngVelParent());
        }
        row(5, v);
    }
};

// Body 0: COM offset and rotation relative to REF. Body 1: COM offset only.
static std::vector<std::shared_ptr<ChBodyAuxRef>> make_bodies(ChSystem& sys) {
    auto b0 = chrono_types::make_shared<ChBodyAuxRef>();
    b0->SetMass(400);
    b0->SetInertiaXX({200, 250, 300});
    b0->SetFrameCOMToRef(ChFramed(ChVector3d(0.1, -0.2, 0.3), QuatFromAngleZ(0.4)));
    b0->SetFrameRefToAbs(ChFramed(ChVector3d(0.5, 1, -0.25), QuatFromAngleX(0.3)));
    b0->SetLinVel({0.2, -0.1, 0.05});
    b0->SetAngVelParent({0.1, 0.3, -0.2});
    // SetAngVelParent leaves the second quaternion derivative zero, which is
    // an angular acceleration; state zero angular acceleration instead.
    b0->SetAngAccParent(VNULL);
    auto b1 = chrono_types::make_shared<ChBodyAuxRef>();
    b1->SetMass(250);
    b1->SetInertiaXX({150, 180, 120});
    b1->SetFrameCOMToRef(ChFramed(ChVector3d(-0.2, 0.1, 0), QUNIT));
    b1->SetFrameRefToAbs(ChFramed(ChVector3d(1.5, 0.5, -0.3), QuatFromAngleAxis(0.6, ChVector3d(1, 1, 0).GetNormalized())));
    b1->SetLinVel({-0.3, 0, 0.1});
    b1->SetAngVelParent({0, -0.2, 0.4});
    b1->SetAngAccParent(VNULL);
    sys.AddBody(b0);
    sys.AddBody(b1);
    return {b0, b1};
}

static void run(int id, const std::string& dir, const Options& o, mock::Script s) {
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    try {
        auto sys = chrono_types::make_shared<ChSystemNSC>();
        sys->SetGravitationalAcceleration({0, -9.81, 0});
        auto bodies = make_bodies(*sys);
        Mbs mbs(dir + "/mbs.xml", sys, o.step, dir + "/" + o.yaml);
        mbs.AddCouplingBody(bodies[0], {{0.5, 0, 0}, {0, 0.4, 0.1}, {-0.3, -0.2, 0.6}});
        if (o.points)
            mbs.AddCouplingBody(bodies[1], {{0.2, 0.2, 0}, {0, -0.5, 0.25}});
        else
            mbs.AddCouplingBody(bodies[1], {});
        if (o.frame)
            mbs.SetFrameAcceleration(ChVector3d(1, 0, 1), chrono_types::make_shared<ChFunctionRamp>(0.5, 4.0));
        auto before = chrono_types::make_shared<Before>();
        auto after = chrono_types::make_shared<After>();
        before->bodies = bodies;
        after->bodies = bodies;
        mbs.RegisterBeforeStepDynamicsCallback(before);
        mbs.RegisterAfterStepDynamicsCallback(after);
        mbs.InitializeSimulation();
        mbs.RunSimulation();
        mbs.FinalizeSimulation();
    } catch (const std::exception&) {
        row(99, {});
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    mock::script.csv = &csv;
    std::string dir = argv[2];
    // Explicit coupling, one step per window, with initial data.
    run(0, dir, {}, {0.05, 0.2, 1, true});
    // Implicit coupling, one step per window, three passes per window.
    run(1, dir, {}, {0.05, 0.15, 3, false});
    // 2D meshes, two steps per window, frame acceleration.
    Options plane;
    plane.yaml = "mbs-2d.yaml";
    plane.step = 0.025;
    plane.frame = true;
    run(2, dir, plane, {0.05, 0.15, 1, false});
    // A solver step longer than the window.
    Options longer;
    longer.step = 0.08;
    run(3, dir, longer, {0.05, 0.1, 1, false});
    // Implicit coupling with two steps per window: OnReadCheckpoint gets the
    // start time of the last step and its assertion throws.
    Options split;
    split.step = 0.025;
    run(4, dir, split, {0.05, 0.1, 2, false});
    // Rejected configurations.
    int id = 5;
    for (const char* yaml : {"mbs-bad-read.yaml", "mbs-bad-write.yaml", "mbs-fea-torque.yaml", "mbs-fea-nodes.yaml",
                             "mbs-fea-points.yaml", "mbs-points-rotation.yaml", "mbs-dims.yaml"}) {
        Options bad;
        bad.yaml = yaml;
        run(id++, dir, bad, {0.05, 0.1, 1, false});
    }
    Options bare;
    bare.points = false;
    run(id++, dir, bare, {0.05, 0.1, 1, false});
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE \
    -I"$tmp" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" $(pkg-config --cflags hdf5) \
    "$tmp/reference.cpp" "$root/src/chrono_precice/ChPreciceAdapterMbs.cpp" "$root/src/chrono_precice/ChPreciceAdapter.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lyaml-cpp $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o "$tmp/reference"
"$tmp/reference" "$out/precice-mbs.csv" "$root/rust/tests/precice"
