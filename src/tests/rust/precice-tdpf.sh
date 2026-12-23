#!/usr/bin/env bash
# Usage: bash precice-tdpf.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_FSI=ON, CH_ENABLE_HDF5=ON and the
# Chrono_fsitdpf library (see tdpf-hydro.sh). The real ChPreciceAdapterTdpf.cpp and
# ChPreciceAdapter.cpp compiled against the in-memory precice::Participant of
# precice-mock.hpp: the TDPF fluid of the two-body OSWEC (data/fsi-tdpf/oswec) in a
# regular wave reads the body states the scripted partner sends and writes the loads.
# Inputs: rust/tests/precice/tdpf*. Each CSV row is case, event code, then numbers (see
# rust/tests/precice_tdpf.rs): 11-16 the partner calls, 99 an exception.
#
# The constructor that takes a fluid system leaves the FSI system null, which
# AddCouplingBody dereferences; the probe creates it as the YAML constructor does
# (ChParserTdpfYAML::CreateFsiSystemTDPF, then ChFsiSystem::Initialize).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sea=$(setting CH_SEASTACK_DIR)
hdf5=$(setting HDF5_INCLUDE_DIR)
if [[ ! -f "$build/lib/libChrono_fsitdpf.so" ]]; then
    echo "Build Chrono_fsitdpf in $build first." >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-tdpf.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/precice"
cp "$root/src/tests/rust/precice-mock.hpp" "$tmp/precice/precice.hpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
// The FSI system of the adapter is private; open it to create it.
#define private public
#include "chrono_precice/ChPreciceAdapterTdpf.h"
#undef private
using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::tdpf;
using namespace chrono::ch_precice;
using mock::row;

class Tdpf : public ChPreciceAdapterTdpf {
  public:
    Tdpf(const std::string& xml, std::shared_ptr<ChFsiFluidSystemTDPF> fluid, ChSystem* mbs, const std::string& yaml)
        : ChPreciceAdapterTdpf(xml, fluid, 0.1) {
        m_sysFSI = chrono_types::make_shared<ChFsiSystemTDPF>(mbs, fluid.get());
        ReadParticipantConfigurationYAML(yaml);
    }
};

static void run(int id, const std::string& data, const std::string& dir, const std::string& yaml, mock::Script s) {
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    try {
        ChSystemNSC mbs;
        auto fluid = chrono_types::make_shared<ChFsiFluidSystemTDPF>();
        fluid->SetHydroFilename(data + "/fsi-tdpf/oswec/oswec.h5");
        ChTdpfSeaState sea;
        sea.type = "regular";
        sea.amplitude = 0.8;
        sea.omega = 0.9;
        sea.direction_deg = 30;
        sea.phase_rad = -0.4;
        fluid->SetSeaState(sea);
        fluid->SetStepSize(s.window);
        Tdpf tdpf(dir + "/tdpf.xml", fluid, &mbs, dir + "/" + yaml);
        tdpf.AddCouplingBody("flap", ChFramed(ChVector3d(0, 0, -3.9), QuatFromAngleY(0.2)));
        tdpf.AddCouplingBody("base", ChFramed(ChVector3d(0, 0, -10.9), QUNIT));
        tdpf.m_sysFSI->ChFsiSystem::Initialize();
        tdpf.InitializeSimulation();
        tdpf.RunSimulation();
        tdpf.FinalizeSimulation();
    } catch (const std::exception&) {
        row(99, {});
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    mock::script.csv = &csv;
    std::string data = argv[2], dir = argv[3];
    // All states read, forces and torques written, initial data.
    run(0, data, dir, "tdpf.yaml", {0.1, 0.5, 1, true});
    // Velocities only: positions zero and rotations identity at every read.
    run(1, data, dir, "tdpf-vel.yaml", {0.1, 0.3, 1, false});
    // Implicit coupling: no checkpoints.
    run(2, data, dir, "tdpf.yaml", {0.1, 0.3, 2, false});
    // No reference mesh: the first step uses the initial frames, the second
    // finds the states not refreshed.
    run(3, data, dir, "tdpf-generic.yaml", {0.1, 0.3, 1, false});
    // Dynamic added mass sent to the solid.
    run(4, data, dir, "tdpf-am.yaml", {0.1, 0.2, 1, false});
    int id = 5;
    for (const char* yaml : {"tdpf-bad-read.yaml", "tdpf-bad-write.yaml", "tdpf-points.yaml", "tdpf-plane.yaml"})
        run(id++, data, dir, yaml, {0.1, 0.2, 1, false});
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE \
    -I"$tmp" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -I"$build/src" \
    -isystem "$eigen" -isystem "$hdf5" -I"$sea/libs/core/include" -I"$sea/libs/hydro/include" \
    -I"$sea/libs/hydro_io/include" -I"$sea/libs/infrastructure/include" \
    "$tmp/reference.cpp" "$root/src/chrono_precice/ChPreciceAdapterTdpf.cpp" "$root/src/chrono_precice/ChPreciceAdapter.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsitdpf -lChrono_fsi -lChrono_core -lyaml-cpp -o "$tmp/reference"
"$tmp/reference" "$out/precice-tdpf.csv" "$root/data" "$root/rust/tests/precice"
