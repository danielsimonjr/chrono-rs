#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-nsc.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# 50 compiled ChSystemMulticoreNSC::DoStepDynamics of two scenes:
#   0  a stack of three boxes and two spheres on a fixed floor that settles
#      (SLIDING layout, APGD, sliding stage only, default alpha and recovery)
#   1  a sphere with rolling and spinning friction, a box with a full inertia
#      tensor and a spin, and a second sphere on a fixed slope (SPINNING
#      layout, BB, normal, sliding and spinning stages)
# Rows (no header):
#   scene,step,contacts,iterations,residual,then 13 values per body:
#   position(3),rotation wxyz(4),linear velocity(3),angular velocity in the
#   body frame (GetAngVelLocal, 3), after the step.
# Row 0 of each scene (step 0) holds the initial state with zero contacts.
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

static std::shared_ptr<ChContactMaterialNSC> material(float mu, float coh, float compliance, float roll, float spin) {
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetFriction(mu);
    m->SetCohesion(coh);
    m->SetCompliance(compliance);
    m->SetComplianceT(compliance);
    m->SetRollingFriction(roll);
    m->SetSpinningFriction(spin);
    m->SetComplianceRolling(compliance);
    m->SetComplianceSpinning(compliance);
    return m;
}

static std::shared_ptr<ChBody> body(ChSystemMulticoreNSC& sys, double mass, ChVector3d inertia, ChVector3d xy, ChVector3d pos,
                                    ChQuaterniond rot, ChVector3d vel, ChVector3d omega) {
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(mass);
    b->SetInertiaXX(inertia);
    b->SetInertiaXY(xy);
    b->SetPos(pos);
    b->SetRot(rot);
    b->SetPosDt(vel);
    // SetRot keeps the quaternion derivative: set the spin after it.
    b->SetAngVelParent(omega);
    b->EnableCollision(true);
    sys.AddBody(b);
    return b;
}

static void row(std::ofstream& out, ChSystemMulticoreNSC& sys, int scene, int step) {
    auto* dm = sys.data_manager;
    const uint nc = step ? dm->cd_data->num_rigid_contacts : 0;
    const size_t iterations = step ? dm->measures.solver.maxd_hist.size() : 0;
    const double residual = step ? dm->measures.solver.residual : 0;
    out << scene << ',' << step << ',' << nc << ',' << iterations << ',' << residual;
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

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const ChQuaterniond unit(1, 0, 0, 0);
    for (int scene = 0; scene < 2; ++scene) {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        const double step = 0.005;
        if (scene == 0) {
            cfg.solver.solver_mode = SolverMode::SLIDING;
            cfg.solver.max_iteration_normal = 0;
            cfg.solver.max_iteration_sliding = 60;
            cfg.solver.max_iteration_spinning = 0;
            cfg.solver.max_iteration_bilateral = 0;
            auto floor_mat = material(0.6f, 0, 0, 0, 0);
            auto box_mat = material(0.5f, 0, 0, 0, 0);
            auto ball_mat = material(0.3f, 0, 1e-5f, 0, 0);
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            ground->EnableCollision(true);
            utils::AddBoxGeometry(ground.get(), floor_mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
            sys.AddBody(ground);
            const double h[3] = {0.101, 0.303, 0.506};
            const double dx[3] = {0, 0.012, -0.009};
            for (int k = 0; k < 3; ++k) {
                auto b = body(sys, 1.0 + 0.2 * k, {0.0067, 0.0067, 0.0067}, {0, 0, 0}, {dx[k], 0.004 * k, h[k]},
                              QuatFromAngleZ(0.05 * k), {0, 0, 0}, {0, 0, 0});
                utils::AddBoxGeometry(b.get(), box_mat, ChVector3d(0.2, 0.2, 0.2));
            }
            for (int k = 0; k < 2; ++k) {
                auto b = body(sys, 0.5, {0.002, 0.002, 0.002}, {0, 0, 0}, {0.4 + 0.25 * k, 0.1 * k, 0.1 + 0.02 * k},
                              unit, {-0.2 * k, 0, 0}, {0, 0, 0});
                utils::AddSphereGeometry(b.get(), ball_mat, 0.1);
            }
        } else {
            cfg.solver.solver_mode = SolverMode::SPINNING;
            // The settings field alone does not replace the solver object.
            sys.ChangeSolverType(SolverType::BB);
            cfg.solver.max_iteration_normal = 15;
            cfg.solver.max_iteration_sliding = 25;
            cfg.solver.max_iteration_spinning = 25;
            cfg.solver.max_iteration_bilateral = 0;
            cfg.solver.alpha = 0;
            cfg.solver.contact_recovery_speed = 0.3;
            const ChQuaterniond tilt = QuatFromAngleY(0.3);
            auto slope_mat = material(0.4f, 0, 0, 0.03f, 0.02f);
            auto ball_mat = material(0.7f, 0, 0, 0.02f, 0.01f);
            auto box_mat = material(0.25f, 0, 2e-6f, 0, 0);
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            ground->EnableCollision(true);
            utils::AddBoxGeometry(ground.get(), slope_mat, ChVector3d(4, 2, 0.2), ChVector3d(0, 0, -0.1), tilt);
            sys.AddBody(ground);
            // Points on the slope surface: rotate (x, y, height) by the tilt.
            auto on = [&](double x, double y, double height) { return tilt.Rotate(ChVector3d(x, y, height)); };
            auto ball = body(sys, 0.8, {0.0032, 0.0032, 0.0032}, {0, 0, 0}, on(0, 0, 0.1005), tilt, {0, 0, 0}, {0, 0, 0});
            utils::AddSphereGeometry(ball.get(), ball_mat, 0.1);
            auto cube = body(sys, 1.5, {0.004, 0.005, 0.006}, {0.0004, -0.0002, 0.0003}, on(0.4, 0.2, 0.0805), tilt * QuatFromAngleZ(0.2),
                             {0, 0, 0}, {0, 0, 1.2});
            utils::AddBoxGeometry(cube.get(), box_mat, ChVector3d(0.16, 0.12, 0.16));
            auto small = body(sys, 0.3, {0.00048, 0.00048, 0.00048}, {0, 0, 0}, on(-0.5, -0.1, 0.0604), unit, {0.3, 0, 0}, {0, 2, 0});
            utils::AddSphereGeometry(small.get(), ball_mat, 0.06);
        }
        row(out, sys, scene, 0);
        for (int k = 1; k <= 50; ++k) {
            sys.DoStepDynamics(step);
            row(out, sys, scene, k);
        }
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-nsc.csv" >/dev/null
