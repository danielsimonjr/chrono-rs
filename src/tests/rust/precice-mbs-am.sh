#!/usr/bin/env bash
# Usage: bash precice-mbs-am.sh BUILD OUT
# The added mass of the real ChPreciceAdapterMbs.cpp (SetAddedMassBlocks,
# SetAddedMassFrame, SetAddedMassReferencePoints, OnReadDataAM) compiled
# against the in-memory precice::Participant of precice-mock.hpp. The two
# ChBodyAuxRef bodies of precice-mbs.sh in a ChSystemNSC, coupled through
# their reference frames; inputs are rust/tests/precice/mbs-am*. The baseline
# blocks are block(r, c) of the program: not symmetric, so a transposed
# assembly shows. Headerless rows as in precice-mbs.csv (case, event,
# numbers); the read added-mass increments are events 13 of the meshes 3, 4.
# Cases: 0 fixed blocks in inertial axes; 1 body axes and reference points;
# 2 increments without a baseline; 3 increments on a baseline with reference
# points, three passes per window; 4 as 0 with the Barzilai-Borwein solver,
# which uses the inverse of the total mass; 5 as 0 with a revolute joint; 6 the blocks of
# data/fsi-tdpf/sphere_5.0/sphere.h5 with a reference point, one body; 7 the
# same file with body axes (throws); 8 one reference point for two bodies
# (throws); 9 one block for two bodies (throws); 10 blocks without an
# added-mass mesh in the preCICE file (ignored).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-mbs-am.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/precice"
cp "$root/src/tests/rust/precice-mock.hpp" "$tmp/precice/precice.hpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_precice/ChPreciceAdapterMbs.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkLock.h"
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
using namespace chrono::ch_precice;
using mock::row;

using Frame = ChLoadHydrodynamics::AddedMassFrame;

struct Options {
    std::string xml = "mbs-am-static.xml";
    double step = 0.05;
    ChSolver::Type solver = ChSolver::Type::SPARSE_LU;
    int blocks = 2;  // baseline blocks, 0 for none
    Frame frame = Frame::INERTIAL;
    std::vector<ChVector3d> points;
    bool joint = false;
    bool file = false;
};

// Row r (6 per body) and column c of the baseline added mass, in kg, kg m and kg m^2.
static double block(int r, int c) {
    double off = 8.0 * ((3 * r + 5 * c) % 7) - 20.0;
    return r == c ? 300.0 + 25.0 * r : off;
}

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

static void run(int id, const std::string& dir, const std::string& data, const Options& o, mock::Script s) {
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    try {
        auto sys = chrono_types::make_shared<ChSystemNSC>();
        sys->SetGravitationalAcceleration({0, -9.81, 0});
        sys->SetSolverType(o.solver);
        auto bodies = make_bodies(*sys);
        if (o.joint) {
            auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
            joint->Initialize(bodies[0], bodies[1], ChFramed(ChVector3d(1, 0.75, -0.25), QuatFromAngleX(0.5)));
            sys->AddLink(joint);
        }
        Mbs mbs(dir + "/" + o.xml, sys, o.step, dir + "/mbs-am.yaml");
        mbs.AddCouplingBody(bodies[0], {});
        if (!o.file)
            mbs.AddCouplingBody(bodies[1], {});
        if (o.file)
            mbs.SetAddedMassBlocks(data + "/fsi-tdpf/sphere_5.0/sphere.h5");
        else if (o.blocks > 0) {
            std::vector<ChMatrixDynamic<>> blocks(o.blocks, ChMatrixDynamic<>(6, 12));
            for (int b = 0; b < o.blocks; b++)
                for (int r = 0; r < 6; r++)
                    for (int c = 0; c < 12; c++)
                        blocks[b](r, c) = block(6 * b + r, c);
            mbs.SetAddedMassBlocks(blocks);
        }
        mbs.SetAddedMassFrame(o.frame);
        mbs.SetAddedMassReferencePoints(o.points);
        auto before = chrono_types::make_shared<Before>();
        auto after = chrono_types::make_shared<After>();
        before->bodies = bodies;
        after->bodies = bodies;
        if (o.file)
            before->bodies.pop_back();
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
    std::string dir = argv[2], data = argv[3];
    const std::vector<ChVector3d> points = {{0.3, -0.1, 0.2}, {-0.15, 0.25, 0.4}};
    const mock::Script window = {0.05, 0.2, 1, false};
    std::vector<Options> o(11);
    o[1].frame = Frame::BODY;
    o[1].points = points;
    o[2].xml = "mbs-am.xml";
    o[2].blocks = 0;
    o[3].xml = "mbs-am.xml";
    o[3].points = points;
    o[4].solver = ChSolver::Type::BARZILAIBORWEIN;
    o[5].joint = true;
    o[6].file = true;
    o[6].points = {points[0]};
    o[7].file = true;
    o[7].frame = Frame::BODY;
    o[8].points = {points[0]};
    o[9].blocks = 1;
    o[10].xml = "mbs-am-none.xml";
    for (int id = 0; id < 11; id++)
        run(id, dir, data, o[id], id == 3 ? mock::Script{0.05, 0.15, 3, false} : window);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE \
    -I"$tmp" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" $(pkg-config --cflags hdf5) \
    "$tmp/reference.cpp" "$root/src/chrono_precice/ChPreciceAdapterMbs.cpp" "$root/src/chrono_precice/ChPreciceAdapter.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lyaml-cpp $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o "$tmp/reference"
"$tmp/reference" "$out/precice-mbs-am.csv" "$root/rust/tests/precice" "$root/data"
