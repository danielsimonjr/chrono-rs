#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-mesh-proxy.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# The moving mesh interface of ChVehicleCosimTerrainNodeGranularOMP
# (CreateMeshProxy, UpdateMeshProxy): a 0.4 m square mesh of 3 x 3 vertices
# (8 triangles), one proxy body per triangle (family 1, no collision with
# family 1), with three spheres of radius 0.05 falling onto it. Before
# every step each vertex rises at its own speed, 0.1 + 0.05 i m/s for
# vertex i (z = speed t), and each proxy takes the centroid of its triangle
# as position, the identity rotation, the mean vertex velocity, zero angular
# velocity and the vertices relative to the centroid, written into
# shape_data.triangle_rigid. 60 compiled DoStepDynamics of 1 ms:
#   0  ChSystemMulticoreNSC, free proxies of 0.25 kg (SLIDING, 50 sliding
#      iterations, envelope 0.005)
#   1  ChSystemMulticoreSMC, fixed proxies (Hertz, OneStep)
# Rows (no header): scene,step,contacts, then 13 values per body (proxies
# first): position(3), rotation wxyz(4), linear velocity(3), angular
# velocity in the body frame (3), after the step. Row 0 of each scene holds
# the state after the first mesh update.
set -euo pipefail
build=$(realpath "${1:?Chrono build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
thrust=${THRUST_INCLUDE_DIR:-$(setting THRUST_INCLUDE_DIR)}
module=${CHRONO_MULTICORE_BUILD:-$build/lib}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iomanip>
#include <memory>
using namespace chrono;
static_assert(sizeof(real) == 8);

static const int faces[8][3] = {{0, 1, 4}, {0, 4, 3}, {1, 2, 5}, {1, 5, 4}, {3, 4, 7}, {3, 7, 6}, {4, 5, 8}, {4, 8, 7}};

static ChVector3d vertex(int i, double t) {
    return ChVector3d(-0.2 + 0.2 * (i % 3), -0.2 + 0.2 * (i / 3), (0.1 + 0.05 * i) * t);
}

static ChVector3d speed(int i) {
    return ChVector3d(0, 0, 0.1 + 0.05 * i);
}

// UpdateMeshProxy for all faces.
template <class S>
static void update(S& sys, double t) {
    auto& shape_data = sys.data_manager->cd_data->shape_data.triangle_rigid;
    for (int it = 0; it < 8; ++it) {
        const ChVector3d pA = vertex(faces[it][0], t), pB = vertex(faces[it][1], t), pC = vertex(faces[it][2], t);
        ChVector3d pos = (pA + pB + pC) * CH_1_3;
        auto body = sys.GetBodies()[it];
        body->SetPos(pos);
        body->SetRot(ChQuaternion<>(1, 0, 0, 0));
        ChVector3d vel = (speed(faces[it][0]) + speed(faces[it][1]) + speed(faces[it][2])) * CH_1_3;
        body->SetPosDt(vel);
        body->SetAngVelLocal(ChVector3d(0, 0, 0));
        shape_data[3 * it + 0] = real3(pA.x() - pos.x(), pA.y() - pos.y(), pA.z() - pos.z());
        shape_data[3 * it + 1] = real3(pB.x() - pos.x(), pB.y() - pos.y(), pB.z() - pos.z());
        shape_data[3 * it + 2] = real3(pC.x() - pos.x(), pC.y() - pos.y(), pC.z() - pos.z());
    }
}

template <class S>
static void row(std::ofstream& out, S& sys, int scene, int step) {
    const uint nc = step ? sys.data_manager->cd_data->num_rigid_contacts : 0;
    out << scene << ',' << step << ',' << nc;
    for (auto& b : sys.GetBodies()) {
        const ChVector3d p = b->GetPos();
        const ChQuaterniond q = b->GetRot();
        const ChVector3d v = b->GetPosDt();
        const ChVector3d w = b->GetAngVelLocal();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
            << v.x() << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z();
    }
    out << '\n';
}

template <class S, class M>
static void run(std::ofstream& out, S& sys, int scene, std::shared_ptr<M> proxy_mat, std::shared_ptr<M> ball_mat, bool fixed) {
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    auto& cfg = *sys.GetSettings();
    cfg.collision.collision_envelope = 0.005;
    cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
    cfg.collision.bins_per_axis = vec3(4, 4, 2);
    const double mass_p = 2.0 / 8;
    for (int it = 0; it < 8; ++it) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(mass_p);
        body->SetInertiaXX(1e-3 * mass_p * ChVector3d(0.1, 0.1, 0.1));
        body->SetFixed(fixed);
        body->EnableCollision(true);
        const double len = 0.1;
        utils::AddTriangleGeometry(body.get(), proxy_mat, ChVector3d(len, 0, 0), ChVector3d(0, len, 0), ChVector3d(0, 0, len), "tri");
        body->GetCollisionModel()->SetFamily(1);
        body->GetCollisionModel()->DisallowCollisionsWith(1);
        sys.AddBody(body);
    }
    const ChVector3d start[3] = {{-0.07, -0.05, 0.051}, {0.11, 0.02, 0.056}, {0.01, 0.12, 0.062}};
    for (int k = 0; k < 3; ++k) {
        auto ball = chrono_types::make_shared<ChBody>();
        ball->SetMass(0.4);
        ball->SetInertiaXX({4e-4, 4e-4, 4e-4});
        ball->SetPos(start[k]);
        ball->SetPosDt({0.1 * k, -0.05, -0.3});
        ball->EnableCollision(true);
        utils::AddSphereGeometry(ball.get(), ball_mat, 0.05);
        sys.AddBody(ball);
    }
    // Bind the collision models, so that shape_data exists before the first
    // update.
    sys.GetCollisionSystem()->Initialize();
    const double step = 1e-3;
    update(sys, 0.0);
    row(out, sys, scene, 0);
    for (int k = 1; k <= 60; ++k) {
        sys.DoStepDynamics(step);
        update(sys, k * step);
        row(out, sys, scene, k);
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    {
        ChSystemMulticoreNSC sys;
        auto& cfg = *sys.GetSettings();
        cfg.solver.solver_mode = SolverMode::SLIDING;
        cfg.solver.max_iteration_normal = 0;
        cfg.solver.max_iteration_sliding = 50;
        cfg.solver.max_iteration_spinning = 0;
        cfg.solver.max_iteration_bilateral = 0;
        cfg.solver.tolerance = 1e-4;
        auto pm = chrono_types::make_shared<ChContactMaterialNSC>();
        pm->SetFriction(0.6f);
        auto bm = chrono_types::make_shared<ChContactMaterialNSC>();
        bm->SetFriction(0.3f);
        run(out, sys, 0, pm, bm, false);
    }
    {
        ChSystemMulticoreSMC sys;
        auto& cfg = *sys.GetSettings();
        cfg.solver.contact_force_model = ChSystemSMC::ContactForceModel::Hertz;
        cfg.solver.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::OneStep;
        auto pm = chrono_types::make_shared<ChContactMaterialSMC>();
        pm->SetFriction(0.6f);
        pm->SetYoungModulus(1e7f);
        auto bm = chrono_types::make_shared<ChContactMaterialSMC>();
        bm->SetFriction(0.3f);
        bm->SetYoungModulus(2e7f);
        run(out, sys, 1, pm, bm, true);
    }
    out.close();
    return out ? 0 : 1;
}
CPP
# A system directory such as /usr/include (distribution Thrust) must not be
# passed with -isystem: it breaks the #include_next of the C++ headers.
system=()
for dir in "$eigen" "$thrust"; do
    case "$dir" in "" | /usr/include | /usr/include/) ;; *) system+=(-isystem "$dir") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" "${system[@]}" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-mesh-proxy.csv" >/dev/null
