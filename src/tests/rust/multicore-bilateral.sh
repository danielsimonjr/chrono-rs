#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-bilateral.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# 50 compiled steps of four scenes of a chain hanging from a fixed body:
# a box on a spherical joint to the fixed body, a second box on a revolute
# joint initialized from the second box (the link body with the higher
# index first), and a sphere on a spherical joint created with a 1.1 cm gap,
# swinging over a floor that the sphere touches:
#   0  ChSystemMulticoreNSC, SLIDING, APGD, 10 normal and 30 sliding
#      iterations, 100 MINRES stabilization iterations, clamped recovery
#   1  ChSystemMulticoreNSC, SPINNING, BB, 5 + 10 + 10 iterations, no
#      stabilization, no clamp, rolling and spinning friction
#   2  ChSystemMulticoreNSC, SLIDING, Gauss-Seidel, 20 sliding and 20
#      stabilization iterations, diagonal inertia
#   3  ChSystemMulticoreSMC, Hertz, OneStep, 50 stabilization iterations
# Rows (no header):
#   scene,step,contacts,iterations,residual,constraint count n, then 14
#   values per body after the step: position(3), rotation wxyz(4), its
#   derivative GetRotDt wxyz(4), linear velocity(3); then n records of the
#   active link constraints of the step in descriptor order: index of the
#   body of Cq_a, index of the body of Cq_b, Cq_a(6), Cq_b(6), right-hand
#   side, Lagrange multiplier after the step.
# Row 0 of each scene (step 0) holds the initial state with n = 0.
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
#include "chrono/physics/ChLinkLock.h"
#include "chrono/solver/ChConstraintTwoBodies.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
using namespace chrono;
static_assert(sizeof(real) == 8);

static std::shared_ptr<ChBody> body(ChSystemMulticore& sys, double mass, ChVector3d inertia, ChVector3d xy, ChVector3d pos, ChQuaterniond rot) {
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(mass);
    b->SetInertiaXX(inertia);
    b->SetInertiaXY(xy);
    b->SetPos(pos);
    b->SetRot(rot);
    b->EnableCollision(true);
    sys.AddBody(b);
    return b;
}

static int index_of(ChVariables* v) {
    return ((ChBody*)((ChVariablesBody*)v)->GetUserData())->GetIndex();
}

static void row(std::ofstream& out, ChSystemMulticore& sys, int scene, int step) {
    auto* dm = sys.data_manager;
    const uint nc = step ? dm->cd_data->num_rigid_contacts : 0;
    const size_t iterations = step ? dm->measures.solver.maxd_hist.size() : 0;
    const double residual = step ? dm->measures.solver.residual : 0;
    std::vector<ChConstraintTwoBodies*> rows;
    if (step) {
        for (auto* c : sys.GetSystemDescriptor()->GetConstraints())
            if (c->IsActive())
                rows.push_back((ChConstraintTwoBodies*)c);
    }
    out << scene << ',' << step << ',' << nc << ',' << iterations << ',' << residual << ',' << rows.size();
    for (auto& b : sys.GetBodies()) {
        const ChVector3d p = b->GetPos();
        const ChQuaterniond q = b->GetRot();
        const ChQuaterniond qd = b->GetRotDt();
        const ChVector3d v = b->GetPosDt();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
            << qd.e0() << ',' << qd.e1() << ',' << qd.e2() << ',' << qd.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z();
    }
    for (auto* c : rows) {
        out << ',' << index_of(c->GetVariables_a()) << ',' << index_of(c->GetVariables_b());
        for (int k = 0; k < 6; ++k)
            out << ',' << c->Get_Cq_a()(k);
        for (int k = 0; k < 6; ++k)
            out << ',' << c->Get_Cq_b()(k);
        out << ',' << c->GetRightHandSide() << ',' << c->GetLagrangeMultiplier();
    }
    out << '\n';
}

// The chain over a floor; returns nothing, the bodies are in the system.
template <class Material>
static void chain(ChSystemMulticore& sys, std::shared_ptr<Material> floor_mat, std::shared_ptr<Material> mat) {
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->EnableCollision(true);
    utils::AddBoxGeometry(ground.get(), floor_mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
    sys.AddBody(ground);
    // Along d = (cos a, 0, -sin a) from the anchor, the sphere 0.1 mm above
    // the floor (0.2 mm into it for the smooth-contact scene).
    const bool smc = sys.GetContactMethod() == ChContactMethod::SMC;
    const double top = 0.5, reach = 0.68, clearance = smc ? -0.0002 : 0.0001;
    const double a = std::asin((top - 0.08 - clearance) / reach);
    const ChVector3d anchor(0, 0, top), d(std::cos(a), 0, -std::sin(a));
    const ChQuaterniond tilt = QuatFromAngleY(a);
    auto b1 = body(sys, 1.0, {0.001, 0.0080, 0.0080}, {0, 0, 0}, anchor + 0.15 * d, tilt);
    utils::AddBoxGeometry(b1.get(), mat, ChVector3d(0.3, 0.08, 0.08));
    auto b2 = body(sys, 0.8, {0.0008, 0.0064, 0.0062}, {0.0001, 0, -0.0002}, anchor + 0.45 * d, tilt);
    utils::AddBoxGeometry(b2.get(), mat, ChVector3d(0.3, 0.08, 0.08));
    auto b3 = body(sys, 0.5, {0.0013, 0.0013, 0.0013}, {0, 0, 0}, anchor + reach * d, ChQuaterniond(1, 0, 0, 0));
    utils::AddSphereGeometry(b3.get(), mat, 0.08);
    auto s1 = chrono_types::make_shared<ChLinkLockSpherical>();
    s1->Initialize(b1, ground, ChFrame<>(anchor));
    sys.AddLink(s1);
    // The revolute axis (Z of the joint frame) along the world Y axis.
    auto r = chrono_types::make_shared<ChLinkLockRevolute>();
    r->Initialize(b2, b1, ChFrame<>(anchor + 0.3 * d, QuatFromAngleX(CH_PI_2)));
    sys.AddLink(r);
    auto s2 = chrono_types::make_shared<ChLinkLockSpherical>();
    s2->Initialize(b3, b2, false, ChFrame<>(anchor + 0.6 * d + ChVector3d(0.01, 0.005, 0.002)), ChFrame<>(anchor + 0.6 * d));
    sys.AddLink(s2);
}

template <class System>
static void run(std::ofstream& out, System& sys, int scene, double step) {
    row(out, sys, scene, 0);
    for (int k = 1; k <= 50; ++k) {
        sys.DoStepDynamics(step);
        row(out, sys, scene, k);
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    for (int scene = 0; scene < 3; ++scene) {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        auto floor_mat = chrono_types::make_shared<ChContactMaterialNSC>();
        auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
        floor_mat->SetFriction(0.5f);
        mat->SetFriction(0.4f);
        if (scene == 0) {
            cfg.solver.solver_mode = SolverMode::SLIDING;
            cfg.solver.max_iteration_normal = 10;
            cfg.solver.max_iteration_sliding = 30;
            cfg.solver.max_iteration_spinning = 0;
            cfg.solver.max_iteration_bilateral = 100;
        } else if (scene == 1) {
            cfg.solver.solver_mode = SolverMode::SPINNING;
            sys.ChangeSolverType(SolverType::BB);
            cfg.solver.max_iteration_normal = 5;
            cfg.solver.max_iteration_sliding = 10;
            cfg.solver.max_iteration_spinning = 10;
            cfg.solver.max_iteration_bilateral = 0;
            cfg.solver.clamp_bilaterals = false;
            mat->SetRollingFriction(0.01f);
            mat->SetSpinningFriction(0.005f);
        } else {
            cfg.solver.solver_mode = SolverMode::SLIDING;
            sys.ChangeSolverType(SolverType::GAUSS_SEIDEL);
            cfg.solver.max_iteration_normal = 0;
            cfg.solver.max_iteration_sliding = 20;
            cfg.solver.max_iteration_spinning = 0;
            cfg.solver.max_iteration_bilateral = 20;
            cfg.solver.use_full_inertia_tensor = false;
        }
        chain(sys, floor_mat, mat);
        run(out, sys, scene, 0.005);
    }
    {
        ChSystemMulticoreSMC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        cfg.solver.contact_force_model = ChSystemSMC::ContactForceModel::Hertz;
        cfg.solver.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::OneStep;
        cfg.solver.max_iteration_bilateral = 50;
        auto floor_mat = chrono_types::make_shared<ChContactMaterialSMC>();
        auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
        floor_mat->SetYoungModulus(1e7f);
        mat->SetYoungModulus(1e7f);
        mat->SetFriction(0.4f);
        chain(sys, floor_mat, mat);
        run(out, sys, 3, 5e-4);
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-bilateral.csv" >/dev/null
