#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-smc-step.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# 50 compiled ChSystemMulticoreSMC::DoStepDynamics of three scenes:
#   0  a stack of three boxes and two spheres on a fixed floor (Hertz from
#      material properties, MultiStep history, constant adhesion, rolling
#      friction on the spheres)
#   1  a sphere, a box with products of inertia and a spin, and a second
#      sphere on a fixed slope (Hooke from user coefficients, OneStep, DMT
#      adhesion, diagonal inertia in M^-1)
#   2  two spheres dropped on a floor that bounce off it (Flores, MultiStep
#      history freed when the contacts end, Perko adhesion)
# Rows (no header):
#   scene,step,contacts,history overflows,then 13 values per body:
#   position(3),rotation wxyz(4),linear velocity(3),angular velocity in the
#   body frame (GetAngVelLocal, 3), after the step; then 6 values per body:
#   GetBodyContactForce (world frame) and GetBodyContactTorque (body frame).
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

struct Mat {
    float mu, cr, young, poisson, roll, spin, adhesion, dmt, perko, kn, kt, gn, gt;
};

static std::shared_ptr<ChContactMaterialSMC> material(const Mat& p) {
    auto m = chrono_types::make_shared<ChContactMaterialSMC>();
    m->SetFriction(p.mu);
    m->SetRestitution(p.cr);
    m->SetYoungModulus(p.young);
    m->SetPoissonRatio(p.poisson);
    m->SetRollingFriction(p.roll);
    m->SetSpinningFriction(p.spin);
    m->SetAdhesion(p.adhesion);
    m->SetAdhesionMultDMT(p.dmt);
    m->SetAdhesionSPerko(p.perko);
    m->SetKn(p.kn);
    m->SetKt(p.kt);
    m->SetGn(p.gn);
    m->SetGt(p.gt);
    return m;
}

static std::shared_ptr<ChBody> body(ChSystemMulticoreSMC& sys, double mass, ChVector3d inertia, ChVector3d xy, ChVector3d pos,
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

static std::shared_ptr<ChBody> ground(ChSystemMulticoreSMC& sys) {
    auto g = chrono_types::make_shared<ChBody>();
    g->SetMass(100);
    g->SetFixed(true);
    g->EnableCollision(true);
    sys.AddBody(g);
    return g;
}

static void row(std::ofstream& out, ChSystemMulticoreSMC& sys, int scene, int step) {
    auto* dm = sys.data_manager;
    const uint nc = step ? dm->cd_data->num_rigid_contacts : 0;
    const uint overflows = step ? sys.GetNumContactHistoryOverflows() : 0;
    out << scene << ',' << step << ',' << nc << ',' << overflows;
    for (auto& b : sys.GetBodies()) {
        const ChVector3d p = b->GetPos();
        const ChQuaterniond q = b->GetRot();
        const ChVector3d v = b->GetPosDt();
        const ChVector3d w = b->GetAngVelLocal();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
            << v.x() << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z();
    }
    for (auto& b : sys.GetBodies()) {
        const real3 f = step ? sys.GetBodyContactForce(b) : real3(0);
        const real3 t = step ? sys.GetBodyContactTorque(b) : real3(0);
        out << ',' << f.x << ',' << f.y << ',' << f.z << ',' << t.x << ',' << t.y << ',' << t.z;
    }
    out << '\n';
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const ChQuaterniond unit(1, 0, 0, 0);
    for (int scene = 0; scene < 3; ++scene) {
        ChSystemMulticoreSMC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        // Setup sets the envelope of a smooth-contact system back to zero.
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        double step = 5e-4;
        if (scene == 0) {
            cfg.solver.contact_force_model = ChSystemSMC::ContactForceModel::Hertz;
            cfg.solver.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::MultiStep;
            cfg.solver.adhesion_force_model = ChSystemSMC::AdhesionForceModel::Constant;
            cfg.solver.use_material_properties = true;
            auto floor_mat = material({0.6f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0, 0, 2e5f, 2e5f, 40, 20});
            auto box_mat = material({0.5f, 0.4f, 2e7f, 0.25f, 0, 0, 0.05f, 0, 0, 2e5f, 2e5f, 40, 20});
            auto ball_mat = material({0.3f, 0.5f, 5e6f, 0.35f, 0.02f, 0.01f, 0, 0, 0, 2e5f, 2e5f, 40, 20});
            auto g = ground(sys);
            utils::AddBoxGeometry(g.get(), floor_mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
            const double h[3] = {0.0998, 0.2994, 0.4991};
            const double dx[3] = {0, 0.012, -0.009};
            for (int k = 0; k < 3; ++k) {
                auto b = body(sys, 1.0 + 0.2 * k, {0.0067, 0.0067, 0.0067}, {0, 0, 0}, {dx[k], 0.004 * k, h[k]},
                              QuatFromAngleZ(0.05 * k), {0, 0, 0}, {0, 0, 0});
                utils::AddBoxGeometry(b.get(), box_mat, ChVector3d(0.2, 0.2, 0.2));
            }
            for (int k = 0; k < 2; ++k) {
                auto b = body(sys, 0.5, {0.002, 0.002, 0.002}, {0, 0, 0}, {0.4 + 0.25 * k, 0.1 * k, 0.0997 + 0.0001 * k},
                              unit, {-0.2 * k, 0.05, 0}, {0, 0, 0.5 * k});
                utils::AddSphereGeometry(b.get(), ball_mat, 0.1);
            }
        } else if (scene == 1) {
            cfg.solver.contact_force_model = ChSystemSMC::ContactForceModel::Hooke;
            cfg.solver.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::OneStep;
            cfg.solver.adhesion_force_model = ChSystemSMC::AdhesionForceModel::DMT;
            cfg.solver.use_material_properties = false;
            cfg.solver.characteristic_vel = 0.5;
            cfg.solver.use_full_inertia_tensor = false;
            const ChQuaterniond tilt = QuatFromAngleY(0.3);
            auto slope_mat = material({0.4f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0.2f, 0, 1e5f, 8e4f, 400, 300});
            auto ball_mat = material({0.7f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0.1f, 0, 2e5f, 1e5f, 600, 200});
            auto box_mat = material({0.25f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0, 0, 1.5e5f, 1.2e5f, 500, 250});
            auto g = ground(sys);
            utils::AddBoxGeometry(g.get(), slope_mat, ChVector3d(4, 2, 0.2), tilt.Rotate(ChVector3d(0, 0, -0.1)), tilt);
            // Points on the slope surface: rotate (x, y, height) by the tilt.
            auto on = [&](double x, double y, double height) { return tilt.Rotate(ChVector3d(x, y, height)); };
            auto ball = body(sys, 0.8, {0.0032, 0.0032, 0.0032}, {0, 0, 0}, on(0, 0, 0.09995), tilt, {0, 0, 0}, {0, 0, 0});
            utils::AddSphereGeometry(ball.get(), ball_mat, 0.1);
            auto cube = body(sys, 1.5, {0.004, 0.005, 0.006}, {0.0004, -0.0002, 0.0003}, on(0.4, 0.2, 0.07995), tilt * QuatFromAngleZ(0.2),
                             {0, 0, 0}, {0, 0, 1.2});
            utils::AddBoxGeometry(cube.get(), box_mat, ChVector3d(0.16, 0.12, 0.16));
            auto small = body(sys, 0.3, {0.00048, 0.00048, 0.00048}, {0, 0, 0}, on(-0.5, -0.1, 0.05995), unit, {0.3, 0, 0}, {0, 2, 0});
            utils::AddSphereGeometry(small.get(), ball_mat, 0.06);
        } else {
            cfg.solver.contact_force_model = ChSystemSMC::ContactForceModel::Flores;
            cfg.solver.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::MultiStep;
            cfg.solver.adhesion_force_model = ChSystemSMC::AdhesionForceModel::Perko;
            cfg.solver.use_material_properties = true;
            auto floor_mat = material({0.5f, 0.6f, 2e6f, 0.3f, 0, 0, 0, 0, 0.5f, 2e5f, 2e5f, 40, 20});
            auto ball_mat = material({0.4f, 0.7f, 1e6f, 0.3f, 0.01f, 0, 0, 0, 0.2f, 2e5f, 2e5f, 40, 20});
            auto g = ground(sys);
            utils::AddBoxGeometry(g.get(), floor_mat, ChVector3d(2, 2, 0.2), ChVector3d(0, 0, -0.1));
            auto a = body(sys, 0.1, {1e-4, 1e-4, 1e-4}, {0, 0, 0}, {0, 0, 0.0502}, unit, {0.2, 0, -1}, {0, 3, 0});
            utils::AddSphereGeometry(a.get(), ball_mat, 0.05);
            auto b = body(sys, 0.12, {1.2e-4, 1.2e-4, 1.2e-4}, {0, 0, 0}, {0.3, 0.1, 0.0506}, QuatFromAngleX(0.4), {0, -0.1, -1.4},
                          {1, 0, 0});
            utils::AddSphereGeometry(b.get(), ball_mat, 0.05);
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-smc-step.csv" >/dev/null
