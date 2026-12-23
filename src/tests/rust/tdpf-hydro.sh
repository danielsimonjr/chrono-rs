#!/usr/bin/env bash
# Usage: bash src/tests/rust/tdpf-hydro.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_FSI=ON, CH_ENABLE_HDF5=ON and the
# Chrono_fsitdpf library (SEA-Stack c02556b563fa7f52209afca38f350637edd57848 from the
# submodule or CH_SEASTACK_DIR). Writes OUT/tdpf-hydro.csv.
#
# The real ChFsiFluidSystemTDPF reads the BEMIO files of data/fsi-tdpf and evaluates the
# hydrodynamic loads for prescribed six-axis motions of its bodies, as ChFsiSystem drives
# it (LoadSolidStates, OnExchangeSolidStates, OnDoStepDynamics, StoreSolidForces). Rows:
#   0,scene,body,<36 values of GetInfiniteFrequencyAddedMass, row-major>
#   1,scene,step,time,body,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,fx,fy,fz,tx,ty,tz
#   2,scene,step,time,elevation,u,v,w    (GetWaveElevation and GetWaveVelocity at (1.5,-2,-1))
#   3,scene,time,elevation               (the elevation record of scene 6, "time : elevation")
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tdpf-hydro.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <Eigen/Dense>
// The exchange functions of the fluid system are reserved for ChFsiSystem; open them to
// drive the solver with prescribed motions.
#define private public
#define protected public
#include "chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h"
#include "chrono_fsi/tdpf/impl/ChFsiFluidSystemTDPF_impl.h"
#undef private
#undef protected
using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::tdpf;

struct Scene {
    std::string file;
    int bodies;
    ChTdpfSeaState sea;
    ChTdpfRadiationKernelProcessing kernel;
    ChTdpfExcitationMethod excitation = ChTdpfExcitationMethod::AUTO;
    ChTdpfExcitationInterpolation interpolation = ChTdpfExcitationInterpolation::CARTESIAN;
    double ramp = 0, radiation_cut = 0, excitation_cut = 0;
    bool gravity = false;
    double dt = 0.1;
    int steps = 300;
    double motion = 1;
};

void run(const std::string& data, int index, const Scene& s, std::ostream& csv) {
    ChFsiFluidSystemTDPF sys;
    sys.SetHydroFilename(data + s.file);
    for (int b = 0; b < s.bodies; ++b)
        sys.OnAddRigidBody(nullptr, false);
    sys.SetSeaState(s.sea);
    sys.SetRadiationKernelProcessing(s.kernel);
    sys.SetExcitationMethod(s.excitation);
    sys.SetExcitationInterpolation(s.interpolation);
    if (s.ramp > 0) sys.SetRampDuration(s.ramp);
    if (s.radiation_cut > 0) sys.SetRadiationTruncationTime(s.radiation_cut);
    if (s.excitation_cut > 0) sys.SetExcitationTruncationTime(s.excitation_cut);
    if (s.gravity) sys.SetGravitationalAcceleration(ChVector3d(0.1, -0.2, -9.81));
    std::vector<FsiBodyState> states(s.bodies);
    sys.Initialize(states);
    auto added = sys.GetInfiniteFrequencyAddedMass();
    for (int b = 0; b < s.bodies; ++b) {
        csv << 0 << ',' << index << ',' << b;
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j) csv << ',' << added[b](i, j);
        csv << '\n';
    }
    const auto& info = sys.m_impl->GetHydroData().GetBodyInfos();
    std::vector<FsiBodyForce> forces(s.bodies);
    for (int step = 0; step < s.steps; ++step) {
        const double t = step * s.dt;
        for (int b = 0; b < s.bodies; ++b) {
            const double m = s.motion, p = 0.7 * b;
            ChVector3d cg(info[b].cg[0], info[b].cg[1], info[b].cg[2]);
            ChVector3d angles(0.05 * m * std::sin(0.9 * t + p), 0.04 * m * std::sin(0.6 * t + 0.2 + p), 0.1 * m * std::sin(0.3 * t));
            states[b].pos = cg + m * ChVector3d(0.3 * std::sin(0.7 * t + p), 0.2 * std::sin(0.5 * t + 0.3), 0.5 * std::sin(1.1 * t + p));
            states[b].rot.SetFromCardanAnglesXYZ(angles);
            states[b].lin_vel = m * ChVector3d(0.21 * std::cos(0.7 * t + p), 0.1 * std::cos(0.5 * t + 0.3), 0.55 * std::cos(1.1 * t + p));
            states[b].ang_vel = m * ChVector3d(0.045 * std::cos(0.9 * t + p), 0.024 * std::cos(0.6 * t + 0.2 + p), 0.03 * std::cos(0.3 * t));
        }
        sys.m_time = t;
        sys.LoadSolidStates(states);
        sys.OnExchangeSolidStates();
        sys.OnDoStepDynamics(t, s.dt);
        sys.StoreSolidForces(forces);
        if (step < 6 || step % 4 == 0 || step == s.steps - 1) {
            for (int b = 0; b < s.bodies; ++b) {
                const auto& st = states[b];
                csv << 1 << ',' << index << ',' << step << ',' << t << ',' << b << ',' << st.pos.x() << ',' << st.pos.y() << ',' << st.pos.z()
                    << ',' << st.rot.e0() << ',' << st.rot.e1() << ',' << st.rot.e2() << ',' << st.rot.e3()
                    << ',' << st.lin_vel.x() << ',' << st.lin_vel.y() << ',' << st.lin_vel.z()
                    << ',' << st.ang_vel.x() << ',' << st.ang_vel.y() << ',' << st.ang_vel.z();
                for (int i = 0; i < 3; ++i) csv << ',' << forces[b].force[i];
                for (int i = 0; i < 3; ++i) csv << ',' << forces[b].torque[i];
                csv << '\n';
            }
            ChVector3d at(1.5, -2, -1);
            auto u = sys.GetWaveVelocity(at);
            csv << 2 << ',' << index << ',' << step << ',' << t << ',' << sys.GetWaveElevation(at) << ',' << u.x() << ',' << u.y() << ',' << u.z() << '\n';
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::string data = argv[1];
    std::vector<Scene> scenes;
    {   // 0: data/yaml/fsi/sphere_regular_waves (height 3 m, period 5 s, heading 0).
        Scene s{"fsi-tdpf/sphere_5.0/sphere.h5", 1};
        s.sea.type = "regular";
        s.sea.amplitude = 1.5;
        s.sea.omega = CH_2PI / 5.0;
        scenes.push_back(s);
    }
    {   // 1: still water, ramp ignored, gravity of the fluid system, kernel taper.
        Scene s{"fsi-tdpf/sphere_5.0/sphere.h5", 1};
        s.gravity = true;
        s.kernel.taper_enabled = true;
        s.kernel.taper_start_fraction = 0.3;
        s.kernel.taper_end_fraction = 0.6;
        s.kernel.taper_final_amplitude = 0.25;
        s.radiation_cut = 12;
        scenes.push_back(s);
    }
    {   // 2: irregular JONSWAP, one heading: AUTO selects the excitation IRF; 150 components.
        Scene s{"fsi-tdpf/sphere_5.0/sphere.h5", 1};
        s.sea.type = "irregular";
        ChTdpfSeaStatePartition p;
        p.spectrum.Hs = 2.5;
        p.spectrum.Tp = 8;
        p.spectrum.gamma = 2.1;
        p.spreading.mean_direction_deg = 20;
        s.sea.partitions = {p};
        s.sea.n_omega = 150;
        s.sea.seed = 7;
        s.ramp = 4;
        s.excitation_cut = 15;
        s.kernel.smoothing_type = "sg";
        s.dt = 0.08;
        scenes.push_back(s);
    }
    {   // 3: two Pierson-Moskowitz partitions with cos-2s spreading: several headings, frequency
        //    domain with polar interpolation, moving-average kernels, explicit depth and range.
        Scene s{"fsi-tdpf/sphere_5.0/sphere.h5", 1};
        s.sea.type = "irregular";
        ChTdpfSeaStatePartition a, b;
        a.spectrum.type = "pierson_moskowitz";
        a.spectrum.Hs = 1.5;
        a.spectrum.Tp = 6;
        a.spreading.type = "cos2s";
        a.spreading.mean_direction_deg = -30;
        a.spreading.s = 4;
        b.spectrum.Hs = 1;
        b.spectrum.Tp = 11;
        b.spreading.type = "cos2s";
        b.spreading.mean_direction_deg = 75;
        b.spreading.s = 180;
        s.sea.partitions = {a, b};
        s.sea.n_omega = 20;
        s.sea.n_theta = 5;
        s.sea.omega_min = 0.3;
        s.sea.omega_max = 2.2;
        s.sea.depth = 40;
        s.sea.seed = 1234;
        s.interpolation = ChTdpfExcitationInterpolation::POLAR;
        s.kernel.smoothing_type = "moving_average";
        s.kernel.smoothing_window = 4;
        s.ramp = 2.5;
        scenes.push_back(s);
    }
    {   // 4: OSWEC flap and base: two bodies, coupled radiation, regular wave at 30 degrees.
        Scene s{"fsi-tdpf/oswec/oswec.h5", 2};
        s.sea.type = "regular";
        s.sea.amplitude = 0.8;
        s.sea.omega = 0.9;
        s.sea.direction_deg = 30;
        s.sea.phase_rad = -0.4;
        s.motion = 0.3;
        s.steps = 200;
        scenes.push_back(s);
    }
    {   // 5: OSWEC in spread irregular waves forced to the frequency domain; headings around 200
        //    degrees wrap past the last heading of the file.
        Scene s{"fsi-tdpf/oswec/oswec.h5", 2};
        s.sea.type = "irregular";
        ChTdpfSeaStatePartition p;
        p.spectrum.Hs = 1.2;
        p.spectrum.Tp = 9;
        p.spreading.type = "cos2s";
        p.spreading.mean_direction_deg = 200;
        p.spreading.s = 6;
        s.sea.partitions = {p};
        s.sea.n_omega = 40;
        s.sea.n_theta = 3;
        s.excitation = ChTdpfExcitationMethod::FREQUENCY_DOMAIN;
        s.motion = 0.2;
        s.steps = 120;
        scenes.push_back(s);
    }
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    {   // 6: components from an elevation record (DFT), gravity 9.5 for the wave numbers, 25 m.
        std::string eta = std::string(argv[2]) + ".eta.txt";
        std::ofstream record(eta);
        record << std::setprecision(17);
        for (int j = 0; j < 400; ++j) {
            const double t = 3 + 0.25 * j;
            const double e = 0.6 * std::cos(0.9 * t + 0.2) + 0.25 * std::sin(1.7 * t) - 0.1 * std::cos(0.45 * t - 1);
            record << t << " : " << e << '\n';
            csv << 3 << ',' << 6 << ',' << t << ',' << e << '\n';
        }
        Scene s{"fsi-tdpf/sphere_5.0/sphere.h5", 1};
        s.sea.type = "irregular";
        s.sea.eta_file_path = eta;
        s.sea.n_omega = 30;
        s.sea.omega_min = 0.4;
        s.sea.omega_max = 2.5;
        s.sea.direction_deg = 10;
        s.sea.g = 9.5;
        s.sea.depth = 25;
        s.excitation = ChTdpfExcitationMethod::FREQUENCY_DOMAIN;
        s.steps = 120;
        scenes.push_back(s);
    }
    for (size_t i = 0; i < scenes.size(); ++i) run(data, (int)i, scenes[i], csv);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$build/src" -isystem "$eigen" -isystem "$hdf5" \
    -I"$sea/libs/core/include" -I"$sea/libs/hydro/include" -I"$sea/libs/hydro_io/include" \
    -I"$sea/libs/infrastructure/include" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsitdpf -lChrono_fsi -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root/data/" "$out/tdpf-hydro.csv"
rm -f "$out/tdpf-hydro.csv.eta.txt"
