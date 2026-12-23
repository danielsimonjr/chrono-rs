#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-settings.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# 50 compiled ChSystemMulticoreNSC steps with the solver settings that
# carry state between solves or change the arithmetic: cache_step_length
# (APGD, BB, SPGQP), use_power_iteration (APGD, BB, SPGQP), update_rhs
# (APGD) and compute_N (APGD, Gauss-Seidel), on the scenes of
# multicore-nsc.sh and on four spheres that keep their four contacts. Each
# scene runs in its own process: the flag of LargestEigenValue that marks
# its vector as set is global (ChSolverMulticore.cpp:52), and a power
# iteration after a size change would read uninitialized memory, so the
# generator refuses a change of the constraint count in those scenes. The
# compiled UpdateR dereferences a null pointer; scene 1 hands the solver
# the constraint object it never receives, for the documented update.
# Rows (no header): scene,step,contacts,iterations,residual,the four
# *_apgd_step_length of the measures (normal, sliding, spinning,
# bilateral),lambda_max, then per body position(3),rotation(4),velocity(3),
# angular velocity in the body frame(3).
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
#include "chrono_multicore/ChDataManager.h"
#include "chrono_multicore/solver/ChIterativeSolverMulticore.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <cstdlib>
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
    const auto& m = dm->measures.solver;
    const uint nc = step ? dm->cd_data->num_rigid_contacts : 0;
    const size_t iterations = step ? m.maxd_hist.size() : 0;
    const double residual = step ? m.residual : 0;
    out << scene << ',' << step << ',' << nc << ',' << iterations << ',' << residual << ',' << m.normal_apgd_step_length << ','
        << m.sliding_apgd_step_length << ',' << m.spinning_apgd_step_length << ',' << m.bilateral_apgd_step_length << ',' << m.lambda_max;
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

// The stack and balls of scene 0 of multicore-nsc.sh.
static void stack(ChSystemMulticoreNSC& sys) {
    const ChQuaterniond unit(1, 0, 0, 0);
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
}

// The slope of scene 1 of multicore-nsc.sh.
static void slope(ChSystemMulticoreNSC& sys) {
    const ChQuaterniond unit(1, 0, 0, 0);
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

// Four spheres that slide and roll apart on a floor, one contact each.
static void spheres(ChSystemMulticoreNSC& sys) {
    const ChQuaterniond unit(1, 0, 0, 0);
    auto floor_mat = material(0.5f, 0, 0, 0, 0);
    auto ball_mat = material(0.3f, 0, 1e-5f, 0, 0);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->EnableCollision(true);
    utils::AddBoxGeometry(ground.get(), floor_mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
    sys.AddBody(ground);
    for (int k = 0; k < 4; ++k) {
        auto b = body(sys, 0.5 + 0.1 * k, {0.002, 0.002, 0.002}, {0, 0, 0}, {-0.75 + 0.5 * k, 0.05 * k, 0.0996 + 0.0001 * k}, unit,
                      {0.3 - 0.2 * k, 0.1 * k, 0}, {2.0 * k, -1.0, 0.5 * k});
        utils::AddSphereGeometry(b.get(), ball_mat, 0.1);
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1], std::ios::app);
    out << std::setprecision(17);
    const int scene = std::atoi(argv[2]);
    ChSystemMulticoreNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    auto& cfg = *sys.GetSettings();
    cfg.collision.collision_envelope = 0.005;
    cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
    cfg.solver.max_iteration_bilateral = 0;
    const double step = 0.005;
    bool power = false;
    switch (scene) {
        case 0:  // APGD, cached step length, SLIDING with a NORMAL stage
        case 1:  // APGD, updated right-hand side
        case 6:  // SPGQP, cached step length
            stack(sys);
            if (scene == 6)
                sys.ChangeSolverType(SolverType::SPGQP);
            cfg.solver.solver_mode = SolverMode::SLIDING;
            cfg.solver.max_iteration_normal = 10;
            cfg.solver.max_iteration_sliding = 40;
            cfg.solver.max_iteration_spinning = 0;
            cfg.solver.cache_step_length = scene != 1;
            cfg.solver.update_rhs = scene == 1;
            break;
        case 2:  // APGD, stored N, SPINNING with NORMAL and SLIDING stages
        case 3:  // BB, cached step length
        case 8:  // Gauss-Seidel, stored N
            slope(sys);
            if (scene == 3)
                sys.ChangeSolverType(SolverType::BB);
            if (scene == 8)
                sys.ChangeSolverType(SolverType::GAUSS_SEIDEL);
            cfg.solver.solver_mode = SolverMode::SPINNING;
            cfg.solver.max_iteration_normal = 15;
            cfg.solver.max_iteration_sliding = 25;
            cfg.solver.max_iteration_spinning = 25;
            cfg.solver.alpha = 0;
            cfg.solver.contact_recovery_speed = 0.3;
            cfg.solver.compute_N = scene != 3;
            cfg.solver.cache_step_length = scene == 3;
            break;
        case 4:  // BB, power iteration
        case 5:  // APGD, power iteration
        case 7:  // SPGQP, power iteration
            spheres(sys);
            if (scene == 4)
                sys.ChangeSolverType(SolverType::BB);
            if (scene == 7)
                sys.ChangeSolverType(SolverType::SPGQP);
            cfg.solver.solver_mode = SolverMode::SLIDING;
            cfg.solver.max_iteration_normal = 10;
            cfg.solver.max_iteration_sliding = 30;
            cfg.solver.max_iteration_spinning = 0;
            cfg.solver.use_power_iteration = true;
            cfg.solver.max_power_iteration = 20;
            cfg.solver.power_iter_tolerance = 1e-6;
            power = true;
            break;
        default:
            return 2;
    }
    if (scene == 1) {
        // The solver object never receives the ChConstraintRigidRigid of the
        // data manager (ChSolverMulticore.cpp:34 leaves it NULL), so the
        // compiled UpdateR dereferences a null pointer. Setting it here gives
        // the documented update.
        auto iterative = std::static_pointer_cast<ChIterativeSolverMulticore>(sys.GetSolver());
        iterative->solver->rigid_rigid = sys.data_manager->rigid_rigid;
    }
    row(out, sys, scene, 0);
    for (int k = 1; k <= 50; ++k) {
        sys.DoStepDynamics(step);
        if (power && sys.data_manager->cd_data->num_rigid_contacts != 4)
            return 3;
        row(out, sys, scene, k);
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
rm -f "$out/multicore-settings.csv"
for scene in 0 1 2 3 4 5 6 7 8; do
    OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-settings.csv" "$scene" >/dev/null
done
