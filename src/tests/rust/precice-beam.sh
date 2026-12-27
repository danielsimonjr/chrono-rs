#!/usr/bin/env bash
# Usage: bash precice-beam.sh BUILD OUT (FEA-enabled shared Chrono_core)
# The FEA meshes of the real ChPreciceAdapterMbs.cpp around a ChSystemNSC that the program makes: AddCouplingFEAMesh,
# ReadFeaNodeData, WriteFeaNodeData, RegisterFeaMeshEdges and the checkpoint, against the in-memory precice::Participant
# of precice-mock.hpp with rust/tests/precice/cable.xml and the interfaces of yaml-cable.yaml. ChSolverSparseLU,
# EULER_IMPLICIT_LINEARIZED, gravity (0, 0, -9.81), steps of 0.001 s in windows of 0.002 s, read values scaled by 1e-3.
#   mesh 0  three ChElementBeamEuler (ChBuilderBeamEuler, from (0, 0, 1) to (0.9, 0, 1), Y direction (0, 1, 0),
#           ChBeamSectionEulerSimple 0.02 x 0.03, density 1000, E 1e8, G 4e7, Rayleigh alpha 0.05 and beta 0.002) on four
#           ChNodeFEAxyzrot nodes, the first fixed; a ChLinkMateFix holds a ChBodyAuxRef of the mass 0.5 and the inertia
#           diag(0.002, 0.003, 0.004) at the last node (0.9, 0, 1), with the velocity (0, 0.2, 0.1);
#   mesh 1  two ChElementBar (area 1e-4, density 1000, E 1e7, Rayleigh damping 0.001) on three ChNodeFEAxyz nodes from
#           (0, 0.5, 1) to (0.4, 0.5, 1), the first fixed.
# Headerless OUT/precice-beam.csv: rows as in precice-mbs.csv (case, event, values), 17 the vertex ids of the registered
# edges, 18 after each step: time, then the quaternion and the local angular velocity of each node of mesh 0.
# Cases: 0 both meshes, with edges and initial data, 0.01 s; 1 two passes per window of one step of 0.002 s, so that each
# window reads the checkpoint, with mesh 1 before mesh 0; 2 a frame acceleration 0.5 + 40 t along (1, 0, 1), without the
# body; 3 no coupling mesh (throws); 4 the frame acceleration of case 2 with the body, whose weight is one step late.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-beam.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/precice"
yaml="$root/src/chrono_thirdparty/yaml-cpp"
cp "$root/src/tests/rust/precice-mock.hpp" "$tmp/precice/precice.hpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_precice/ChPreciceAdapterMbs.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace chrono;
using namespace chrono::ch_precice;
using namespace chrono::fea;
using mock::row;

class Mbs : public ChPreciceAdapterMbs {
  public:
    Mbs(const std::string& xml, std::shared_ptr<ChSystem> sys, double step, const std::string& yaml)
        : ChPreciceAdapterMbs(xml, sys, step) {
        ReadParticipantConfigurationYAML(yaml);
    }
};

struct After : public ChPreciceAdapterMbs::AfterStepDynamicsCallback {
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    void OnStepDynamics(double time, double) override {
        std::vector<double> v = {time};
        for (const auto& n : nodes) {
            const auto q = n->GetRot();
            const auto w = n->GetAngVelLocal();
            v.insert(v.end(), {q.e0(), q.e1(), q.e2(), q.e3(), w.x(), w.y(), w.z()});
        }
        row(18, v);
    }
};

static void run(int id, const std::string& dir, double step, mock::Script s) {
    s.id = id;
    s.csv = mock::script.csv;
    s.scale = 1e-3;
    mock::script = s;
    try {
        auto sys = chrono_types::make_shared<ChSystemNSC>();
        sys->SetGravitationalAcceleration({0, 0, -9.81});
        sys->SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        auto section = chrono_types::make_shared<ChBeamSectionEulerSimple>();
        section->SetAsRectangularSection(0.02, 0.03);
        section->SetDensity(1000.);
        section->SetYoungModulus(1e8);
        section->SetShearModulus(4e7);
        section->SetRayleighDampingAlpha(0.05);
        section->SetRayleighDampingBeta(0.002);
        auto beam = chrono_types::make_shared<ChMesh>();
        ChBuilderBeamEuler builder;
        builder.BuildBeam(beam, section, 3, ChVector3d(0, 0, 1), ChVector3d(0.9, 0, 1), ChVector3d(0, 1, 0));
        auto nodes = builder.GetLastBeamNodes();
        nodes[0]->SetFixed(true);
        sys->Add(beam);
        auto chain = chrono_types::make_shared<ChMesh>();
        std::shared_ptr<ChNodeFEAxyz> last;
        for (int i = 0; i < 3; i++) {
            auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0.2 * i, 0.5, 1));
            node->SetFixed(i == 0);
            chain->AddNode(node);
            if (last) {
                auto bar = chrono_types::make_shared<ChElementBar>();
                bar->SetNodes(last, node);
                bar->SetArea(1e-4);
                bar->SetDensity(1000);
                bar->SetYoungModulus(1e7);
                bar->SetRayleighDamping(0.001);
                chain->AddElement(bar);
            }
            last = node;
        }
        sys->Add(chain);
        if (id != 2) {
            auto body = chrono_types::make_shared<ChBodyAuxRef>();
            body->SetMass(0.5);
            body->SetInertiaXX({0.002, 0.003, 0.004});
            body->SetPos({0.9, 0, 1});
            body->SetLinVel({0, 0.2, 0.1});
            sys->AddBody(body);
            auto mate = chrono_types::make_shared<ChLinkMateFix>();
            mate->Initialize(nodes.back(), body);
            sys->Add(mate);
        }
        Mbs mbs(dir + "/cable.xml", sys, step, dir + "/yaml-cable.yaml");
        if (id == 1)
            mbs.AddCouplingFEAMesh(chain);
        if (id != 3)
            mbs.AddCouplingFEAMesh(beam);
        if (id == 0 || id == 2 || id == 4)
            mbs.AddCouplingFEAMesh(chain);
        if (id == 2 || id == 4)
            mbs.SetFrameAcceleration(ChVector3d(1, 0, 1), chrono_types::make_shared<ChFunctionRamp>(0.5, 40.0));
        auto after = chrono_types::make_shared<After>();
        after->nodes = nodes;
        mbs.RegisterAfterStepDynamicsCallback(after);
        mbs.InitializeSimulation();
        mbs.RunSimulation();
        mbs.FinalizeSimulation();
    } catch (const std::exception& e) {
        std::cerr << "case " << id << ": " << e.what() << std::endl;
        row(99, {});
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    mock::script.csv = &csv;
    const std::string dir = argv[2];
    mock::Script script = {0.002, 0.01, 1, true};
    script.connectivity = true;
    run(0, dir, 0.001, script);
    script.iterations = 2;
    run(1, dir, 0.002, script);
    run(2, dir, 0.001, {0.002, 0.01, 1, false});
    run(3, dir, 0.001, {0.002, 0.01, 1, false});
    run(4, dir, 0.001, {0.002, 0.01, 1, false});
    csv.close();
    return csv ? 0 : 1;
}
CPP
cd "$tmp"
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp & jobs=($!)
for source in reference.cpp "$root/src/chrono_precice/ChPreciceAdapterMbs.cpp" "$root/src/chrono_precice/ChPreciceAdapter.cpp"; do
    "$compiler" -std=c++17 -O0 -g0 -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE -I"$tmp" -I"$root/src" \
        -I"$yaml/include" -I"$build" -isystem "$eigen" $(pkg-config --cflags hdf5) -c "$source" & jobs+=($!)
done
for job in "${jobs[@]}"; do wait "$job"; done
"$compiler" ./*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o reference
./reference "$out/precice-beam.csv" "$root/rust/tests/precice"
