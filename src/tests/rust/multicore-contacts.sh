#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-contacts.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# ReportAllContacts of ChContactContainerMulticore and GetContactableForce
# and GetContactableTorque every 10 steps of the scenes of multicore-nsc.sh
# (scenes 0 and 1, ChSystemMulticoreNSC) and of scenes 0 and 1 of
# multicore-smc-step.sh (scenes 2 and 3, ChSystemMulticoreSMC).
# Rows (no header), contact rows:
#   scene,step,0,index,body A,body B,point A(3),point B(3),contact plane
#   (row by row, 9),distance,effective radius,force(3),torque(3)
# in the contact frame, as the callback receives them; body rows:
#   scene,step,1,body,force(3) in the world frame,torque(3) in the body frame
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

static std::shared_ptr<ChBody> body(ChSystemMulticore& sys, double mass, ChVector3d inertia, ChVector3d xy, ChVector3d pos,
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

struct Mat {
    float mu, cr, young, poisson, roll, spin, adhesion, dmt, perko, kn, kt, gn, gt;
};

static std::shared_ptr<ChContactMaterialSMC> smc_material(const Mat& p) {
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

static std::shared_ptr<ChBody> smc_body(ChSystemMulticore& sys, double mass, ChVector3d inertia, ChVector3d xy, ChVector3d pos,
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


class Report : public ChContactContainer::ReportContactCallback {
  public:
    Report(std::ofstream& out, int scene, int step) : out(out), scene(scene), step(step) {}
    virtual bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance, double eff_radius,
                                 const ChVector3d& force, const ChVector3d& torque, ChContactable* modA, ChContactable* modB, int) override {
        out << scene << ',' << step << ",0," << index++ << ',' << ((ChBody*)modA)->GetIndex() << ',' << ((ChBody*)modB)->GetIndex();
        for (const auto& v : {pA, pB})
            out << ',' << v.x() << ',' << v.y() << ',' << v.z();
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                out << ',' << plane(r, c);
        out << ',' << distance << ',' << eff_radius;
        for (const auto& v : {force, torque})
            out << ',' << v.x() << ',' << v.y() << ',' << v.z();
        out << '\n';
        return true;
    }
    std::ofstream& out;
    int scene, step, index = 0;
};

static void report(std::ofstream& out, ChSystemMulticore& sys, int scene, int step) {
    auto container = sys.GetContactContainer();
    container->ReportAllContacts(chrono_types::make_shared<Report>(out, scene, step));
    container->ComputeContactForces();
    for (auto& b : sys.GetBodies()) {
        const ChVector3d f = container->GetContactableForce(b.get());
        const ChVector3d t = container->GetContactableTorque(b.get());
        out << scene << ',' << step << ",1," << b->GetIndex() << ',' << f.x() << ',' << f.y() << ',' << f.z() << ',' << t.x() << ',' << t.y()
            << ',' << t.z() << '\n';
    }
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
        for (int k = 1; k <= 50; ++k) {
            sys.DoStepDynamics(step);
            if (k % 10 == 0)
                report(out, sys, scene, k);
        }
    }
    for (int scene = 0; scene < 2; ++scene) {
        ChSystemMulticoreSMC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        double step = 5e-4;
        if (scene == 0) {
            cfg.solver.contact_force_model = ChSystemSMC::ContactForceModel::Hertz;
            cfg.solver.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::MultiStep;
            cfg.solver.adhesion_force_model = ChSystemSMC::AdhesionForceModel::Constant;
            cfg.solver.use_material_properties = true;
            auto floor_mat = smc_material({0.6f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0, 0, 2e5f, 2e5f, 40, 20});
            auto box_mat = smc_material({0.5f, 0.4f, 2e7f, 0.25f, 0, 0, 0.05f, 0, 0, 2e5f, 2e5f, 40, 20});
            auto ball_mat = smc_material({0.3f, 0.5f, 5e6f, 0.35f, 0.02f, 0.01f, 0, 0, 0, 2e5f, 2e5f, 40, 20});
            auto g = ground(sys);
            utils::AddBoxGeometry(g.get(), floor_mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
            const double h[3] = {0.0998, 0.2994, 0.4991};
            const double dx[3] = {0, 0.012, -0.009};
            for (int k = 0; k < 3; ++k) {
                auto b = smc_body(sys, 1.0 + 0.2 * k, {0.0067, 0.0067, 0.0067}, {0, 0, 0}, {dx[k], 0.004 * k, h[k]},
                              QuatFromAngleZ(0.05 * k), {0, 0, 0}, {0, 0, 0});
                utils::AddBoxGeometry(b.get(), box_mat, ChVector3d(0.2, 0.2, 0.2));
            }
            for (int k = 0; k < 2; ++k) {
                auto b = smc_body(sys, 0.5, {0.002, 0.002, 0.002}, {0, 0, 0}, {0.4 + 0.25 * k, 0.1 * k, 0.0997 + 0.0001 * k},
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
            auto slope_mat = smc_material({0.4f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0.2f, 0, 1e5f, 8e4f, 400, 300});
            auto ball_mat = smc_material({0.7f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0.1f, 0, 2e5f, 1e5f, 600, 200});
            auto box_mat = smc_material({0.25f, 0.3f, 1e7f, 0.3f, 0, 0, 0, 0, 0, 1.5e5f, 1.2e5f, 500, 250});
            auto g = ground(sys);
            utils::AddBoxGeometry(g.get(), slope_mat, ChVector3d(4, 2, 0.2), tilt.Rotate(ChVector3d(0, 0, -0.1)), tilt);
            // Points on the slope surface: rotate (x, y, height) by the tilt.
            auto on = [&](double x, double y, double height) { return tilt.Rotate(ChVector3d(x, y, height)); };
            auto ball = smc_body(sys, 0.8, {0.0032, 0.0032, 0.0032}, {0, 0, 0}, on(0, 0, 0.09995), tilt, {0, 0, 0}, {0, 0, 0});
            utils::AddSphereGeometry(ball.get(), ball_mat, 0.1);
            auto cube = smc_body(sys, 1.5, {0.004, 0.005, 0.006}, {0.0004, -0.0002, 0.0003}, on(0.4, 0.2, 0.07995), tilt * QuatFromAngleZ(0.2),
                             {0, 0, 0}, {0, 0, 1.2});
            utils::AddBoxGeometry(cube.get(), box_mat, ChVector3d(0.16, 0.12, 0.16));
            auto small = smc_body(sys, 0.3, {0.00048, 0.00048, 0.00048}, {0, 0, 0}, on(-0.5, -0.1, 0.05995), unit, {0.3, 0, 0}, {0, 2, 0});
            utils::AddSphereGeometry(small.get(), ball_mat, 0.06);
        } else {
            cfg.solver.contact_force_model = ChSystemSMC::ContactForceModel::Flores;
            cfg.solver.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::MultiStep;
            cfg.solver.adhesion_force_model = ChSystemSMC::AdhesionForceModel::Perko;
            cfg.solver.use_material_properties = true;
            auto floor_mat = smc_material({0.5f, 0.6f, 2e6f, 0.3f, 0, 0, 0, 0, 0.5f, 2e5f, 2e5f, 40, 20});
            auto ball_mat = smc_material({0.4f, 0.7f, 1e6f, 0.3f, 0.01f, 0, 0, 0, 0.2f, 2e5f, 2e5f, 40, 20});
            auto g = ground(sys);
            utils::AddBoxGeometry(g.get(), floor_mat, ChVector3d(2, 2, 0.2), ChVector3d(0, 0, -0.1));
            auto a = smc_body(sys, 0.1, {1e-4, 1e-4, 1e-4}, {0, 0, 0}, {0, 0, 0.0502}, unit, {0.2, 0, -1}, {0, 3, 0});
            utils::AddSphereGeometry(a.get(), ball_mat, 0.05);
            auto b = smc_body(sys, 0.12, {1.2e-4, 1.2e-4, 1.2e-4}, {0, 0, 0}, {0.3, 0.1, 0.0506}, QuatFromAngleX(0.4), {0, -0.1, -1.4},
                          {1, 0, 0});
            utils::AddSphereGeometry(b.get(), ball_mat, 0.05);
        }
        for (int k = 1; k <= 50; ++k) {
            sys.DoStepDynamics(step);
            if (k % 10 == 0)
                report(out, sys, scene + 2, k);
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-contacts.csv" >/dev/null
