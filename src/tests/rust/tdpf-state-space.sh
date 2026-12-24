#!/usr/bin/env bash
# Usage: bash src/tests/rust/tdpf-state-space.sh BUILD OUT
# BUILD as for tdpf-hydro.sh (Chrono_fsitdpf with SEA-Stack). Writes OUT/tdpf-state-space.csv.
#
# State-space radiation (ChTdpfRadiationMethod::STATE_SPACE) of the real ChFsiFluidSystemTDPF:
# SEA-Stack's RadiationStateSpaceFitter on every nonzero kernel of the BEMIO file, and the loads
# of the fluid system under prescribed six-axis motions, driven as tdpf-hydro.sh drives them.
# Rows:
#   0,scene,i,j,order,r2,K(0),K(0.3),K(1),K(2.5),K(6)   (fit of kernel i <- j, K(t) = C exp(A t) B
#                                                       of the fit; independent of the state basis)
#   1,scene,step,time,body,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,fx,fy,fz,tx,ty,tz
#   2,case,order,r2,K(0),K(0.3),K(1),K(2.5),K(6)        (RadiationStateSpaceFitter::FitKernel on a
#                                                       synthetic kernel, see below)
# Scenes: 0 sphere in still water, default options; 1 sphere in regular waves with max_order 6,
# max_hankel_size 120, r2_num_samples 30; 2 OSWEC flap and base in still water, default options;
# 3 sphere in still water with max_hankel_size 500 and r2_num_samples 800 (above the sample count).
# Synthetic cases (301 samples at dt = 0.05 s, max_order 10): kernel 0 = 3 exp(-0.8 t) (rank 1,
# so the singular-value cutoff skips every higher order), 1 = exp(-0.3 t) cos(1.7 t) (rank 2),
# 2 = exp(-0.5 t)(cos 2.3 t + 0.4 sin 2.3 t) + 0.7 exp(-0.2 t) cos(0.6 t) - 0.2 exp(-2 t);
# case = 3 kernel + option, options 0: hankel 120, r2 samples 50; 1: hankel 500 (capped at
# 300), r2 samples 1000 (above the 301 samples); 2: hankel 40, r2 samples 7.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tdpf-state-space.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include <unsupported/Eigen/MatrixFunctions>
#define private public
#define protected public
#include "chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h"
#include "chrono_fsi/tdpf/impl/ChFsiFluidSystemTDPF_impl.h"
#undef private
#undef protected
#include <seastack/hydro/radiation/radiation_ss_fitter.h>
using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::tdpf;

struct Scene {
    std::string file;
    int bodies;
    ChTdpfSeaState sea;
    ChTdpfStateSpaceOptions ss;
    int steps = 300;
};

void run(const std::string& data, int index, const Scene& s, std::ostream& csv) {
    ChFsiFluidSystemTDPF sys;
    sys.SetHydroFilename(data + s.file);
    for (int b = 0; b < s.bodies; ++b)
        sys.OnAddRigidBody(nullptr, false);
    sys.SetSeaState(s.sea);
    sys.SetRadiationMethod(ChTdpfRadiationMethod::STATE_SPACE);
    sys.SetStateSpaceOptions(s.ss);
    std::vector<FsiBodyState> states(s.bodies);
    sys.Initialize(states);
    // The fits of the component, repeated with the public fitter on the same kernels.
    const auto& hd = sys.m_impl->GetHydroData();
    int steps = hd.GetRIRFDims(2);
    Eigen::VectorXd rt = hd.GetRIRFTimeVector();
    double dt = (rt(steps - 1) - rt(0)) / (steps - 1);
    seastack::hydro::StateSpaceOptions o;
    o.max_order = s.ss.max_order;
    o.r2_threshold = s.ss.r2_threshold;
    o.max_hankel_size = s.ss.max_hankel_size;
    o.r2_num_samples = s.ss.r2_num_samples;
    seastack::hydro::RadiationStateSpaceFitter fitter(o);
    for (int i = 0; i < 6 * s.bodies; ++i)
        for (int j = 0; j < 6 * s.bodies; ++j) {
            Eigen::VectorXd K(steps);
            for (int k = 0; k < steps; ++k) K(k) = hd.GetRIRFVal(i / 6, i % 6, j, k);
            if (K.norm() < 1e-10) continue;
            auto fit = fitter.FitKernel(K, dt);
            if (!fit.IsValid()) continue;
            csv << 0 << ',' << index << ',' << i << ',' << j << ',' << fit.order << ',' << fit.r2;
            for (double t : {0.0, 0.3, 1.0, 2.5, 6.0}) {
                Eigen::MatrixXd e = (fit.A * t).exp();
                csv << ',' << (fit.C * e * fit.B)(0, 0);
            }
            csv << '\n';
        }
    const auto& info = hd.GetBodyInfos();
    std::vector<FsiBodyForce> forces(s.bodies);
    const double step_size = 0.1;
    for (int step = 0; step < s.steps; ++step) {
        const double t = step * step_size;
        for (int b = 0; b < s.bodies; ++b) {
            const double p = 0.7 * b;
            ChVector3d cg(info[b].cg[0], info[b].cg[1], info[b].cg[2]);
            ChVector3d angles(0.05 * std::sin(0.9 * t + p), 0.04 * std::sin(0.6 * t + 0.2 + p), 0.1 * std::sin(0.3 * t));
            states[b].pos = cg + ChVector3d(0.3 * std::sin(0.7 * t + p), 0.2 * std::sin(0.5 * t + 0.3), 0.5 * std::sin(1.1 * t + p));
            states[b].rot.SetFromCardanAnglesXYZ(angles);
            states[b].lin_vel = ChVector3d(0.21 * std::cos(0.7 * t + p), 0.1 * std::cos(0.5 * t + 0.3), 0.55 * std::cos(1.1 * t + p));
            states[b].ang_vel = ChVector3d(0.045 * std::cos(0.9 * t + p), 0.024 * std::cos(0.6 * t + 0.2 + p), 0.03 * std::cos(0.3 * t));
        }
        sys.m_time = t;
        sys.LoadSolidStates(states);
        sys.OnExchangeSolidStates();
        sys.OnDoStepDynamics(t, step_size);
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
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::string data = argv[1];
    std::vector<Scene> scenes;
    scenes.push_back({"fsi-tdpf/sphere_5.0/sphere.h5", 1});
    {
        Scene s{"fsi-tdpf/sphere_5.0/sphere.h5", 1};
        s.sea.type = "regular";
        s.sea.amplitude = 1.5;
        s.sea.omega = CH_2PI / 5.0;
        s.ss.max_order = 6;
        s.ss.max_hankel_size = 120;
        s.ss.r2_num_samples = 30;
        scenes.push_back(s);
    }
    {
        Scene s{"fsi-tdpf/oswec/oswec.h5", 2};
        s.steps = 200;
        scenes.push_back(s);
    }
    {
        Scene s{"fsi-tdpf/sphere_5.0/sphere.h5", 1};
        s.ss.max_hankel_size = 500;
        s.ss.r2_num_samples = 800;
        scenes.push_back(s);
    }
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    for (size_t i = 0; i < scenes.size(); ++i) run(data, (int)i, scenes[i], csv);
    const double dt = 0.05;
    const int n = 301;
    const int hankel[3] = {120, 500, 40};
    const int samples[3] = {50, 1000, 7};
    for (int kernel = 0; kernel < 3; ++kernel)
        for (int option = 0; option < 3; ++option) {
            Eigen::VectorXd K(n);
            for (int k = 0; k < n; ++k) {
                const double t = k * dt;
                K(k) = kernel == 0   ? 3.0 * std::exp(-0.8 * t)
                       : kernel == 1 ? std::exp(-0.3 * t) * std::cos(1.7 * t)
                                     : std::exp(-0.5 * t) * (std::cos(2.3 * t) + 0.4 * std::sin(2.3 * t)) +
                                           0.7 * std::exp(-0.2 * t) * std::cos(0.6 * t) - 0.2 * std::exp(-2.0 * t);
            }
            seastack::hydro::StateSpaceOptions o;
            o.max_order = 10;
            o.max_hankel_size = hankel[option];
            o.r2_num_samples = samples[option];
            seastack::hydro::RadiationStateSpaceFitter fitter(o);
            auto fit = fitter.FitKernel(K, dt);
            csv << 2 << ',' << 3 * kernel + option << ',' << fit.order << ',' << fit.r2;
            for (double t : {0.0, 0.3, 1.0, 2.5, 6.0}) {
                double v = 0;
                if (fit.IsValid()) {
                    Eigen::MatrixXd e = (fit.A * t).exp();
                    v = (fit.C * e * fit.B)(0, 0);
                }
                csv << ',' << v;
            }
            csv << '\n';
        }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$build/src" -isystem "$eigen" -isystem "$hdf5" \
    -I"$sea/libs/core/include" -I"$sea/libs/hydro/include" -I"$sea/libs/hydro_io/include" \
    -I"$sea/libs/infrastructure/include" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsitdpf -lChrono_fsi -lChrono_core -lseastack_hydro -lseastack_infra -o "$tmp/reference"
"$tmp/reference" "$root/data/" "$out/tdpf-state-space.csv"
