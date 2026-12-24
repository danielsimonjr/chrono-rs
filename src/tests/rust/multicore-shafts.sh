#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-shafts.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# 100 compiled steps of two scenes with ChShaft elements:
#   0  ChSystemMulticoreNSC, SLIDING, APGD, 30 sliding iterations (no
#      normal stage: below the layout with a 3-DOF container it corrupts
#      the heap, ChIterativeSolverMulticoreNSC.cpp:327-330, see
#      multicore-particles.sh), 40 MINRES stabilization iterations, with a
#      ChParticleContainer of 8 particles that fall on the floor, so that
#      the particle columns follow the shaft and motor columns
#   1  ChSystemMulticoreSMC, Hertz, 60 stabilization iterations, without
#      particles and motor, with an eighth shaft that is fixed and geared to
#      the first (ChSystemMulticore keeps the inverse inertia of a fixed
#      shaft in M^-1, ChIterativeSolverMulticore.cpp:110)
# Bodies: 0 the fixed floor, 1 a housing box on the floor, 2 a sphere held
# by a ChLinkMotorRotationSpeed to the floor (speed ramp 0.5 + 3 t about
# world Z; in scene 1 a ChLinkLockRevolute about Z). Shafts 0 to 6 (inertia
# 0.5, 1.2, 0.3, 0.8, 0.6, 0.4, 0.9; shaft 0 with 1.5 N m applied, shaft 3
# with an initial speed of 2 rad/s), joined by
#   ChShaftsGear(0, 1) ratio -2                       SHAFT_SHAFT
#   ChShaftsPlanetary(1, 2, 3) ordinary ratio -0.5    SHAFT_SHAFT_SHAFT
#   ChShaftsGearbox(4, 3) on body 1, direction (2, 0, 0) as given to
#     Initialize, ratio 0.25                          SHAFT_SHAFT_BODY
#   ChShaftsGearboxAngled(5, 4) on body 1, X and Y, ratio 1.5
#   ChShaftBodyRotation(6, body 2) about (0, 0, 2)    SHAFT_BODY
#   ChShaftsGearboxAngled(6, 5) on body 2, Z and X, ratio -0.8
# Rows (no header):
#   scene,step,rigid contacts,rigid-particle contacts,particle pairs,
#   iterations,residual,constraint count n, then 14 values per body after
#   the step: position(3), rotation wxyz(4), its derivative GetRotDt
#   wxyz(4), linear velocity(3); 3 per shaft: angle, speed, acceleration;
#   the motor variable (aux_dt, scene 0 only); 6 per particle (position,
#   velocity, in the stored order); then n records of 24 values of the
#   active constraints of the descriptor in its order: kind (0 BODY_BODY,
#   1 SHAFT_SHAFT, 2 SHAFT_BODY, 3 SHAFT_SHAFT_SHAFT, 4 SHAFT_SHAFT_BODY),
#   the index of the body or shaft of variables a, b and c (-1 for none),
#   Cq_a, Cq_b and Cq_c padded with zeros to 6 values each, the right-hand
#   side and the Lagrange multiplier after the step. The values of a
#   BODY_BODY row are those of the row of D^T and of b that the step
#   solved: the scatter of AdvanceDynamics updates a
#   ChLinkMotorRotationSpeed (ChSystemMulticore.cpp:174), whose Jacobians
#   then hold the values of the new poses.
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
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsGearbox.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/solver/ChConstraintThreeGeneric.h"
#include "chrono/solver/ChConstraintTwoBodies.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
using namespace chrono;
static_assert(sizeof(real) == 8);

static std::shared_ptr<ChLinkMotorRotationSpeed> motor;

static int index_of(ChVariables* v) {
    if (!v)
        return -1;
    if (auto* s = dynamic_cast<ChVariablesShaft*>(v))
        return (int)s->GetShaft()->GetIndex();
    return ((ChBody*)((ChVariablesBody*)v)->GetUserData())->GetIndex();
}

static void cq(std::ofstream& out, ChVariables* v, const ChRowVectorRef& c) {
    const int n = v ? (int)v->GetDOF() : 0;
    for (int k = 0; k < 6; ++k)
        out << ',' << (k < n ? c(k) : 0.0);
}

static void row(std::ofstream& out, ChSystemMulticore& sys, int scene, int step) {
    auto* dm = sys.data_manager;
    const uint nc = step ? dm->cd_data->num_rigid_contacts : 0;
    const uint nrp = step ? dm->cd_data->num_rigid_particle_contacts : 0;
    const uint npp = step && dm->num_particles ? (dm->cd_data->num_particle_contacts - dm->num_particles) / 2 : 0;
    const size_t iterations = step ? dm->measures.solver.maxd_hist.size() : 0;
    const double residual = step ? dm->measures.solver.residual : 0;
    std::vector<ChConstraint*> rows;
    if (step) {
        for (auto* c : sys.GetSystemDescriptor()->GetConstraints())
            if (c->IsActive())
                rows.push_back(c);
    }
    out << scene << ',' << step << ',' << nc << ',' << nrp << ',' << npp << ',' << iterations << ',' << residual << ',' << rows.size();
    for (auto& b : sys.GetBodies()) {
        const ChVector3d p = b->GetPos();
        const ChQuaterniond q = b->GetRot();
        const ChQuaterniond qd = b->GetRotDt();
        const ChVector3d v = b->GetPosDt();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
            << qd.e0() << ',' << qd.e1() << ',' << qd.e2() << ',' << qd.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z();
    }
    for (auto& s : sys.GetShafts())
        out << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
    if (scene == 0)
        out << ',' << motor->Variables().State()(0);
    for (uint i = 0; i < dm->num_particles; ++i) {
        const real3 p = dm->host_data.pos_3dof[i];
        const real3 v = dm->host_data.vel_3dof[i];
        out << ',' << p.x << ',' << p.y << ',' << p.z << ',' << v.x << ',' << v.y << ',' << v.z;
    }
    for (auto& c : rows) {
        ChVariables *a = nullptr, *b = nullptr, *d = nullptr;
        int kind = 0;
        if (auto* t = dynamic_cast<ChConstraintTwoBodies*>(c)) {
            // The row of D^T that the step solved, with b: the scatter of
            // AdvanceDynamics updates a ChLinkMotorRotationSpeed
            // (ChSystemMulticore.cpp:174), which recomputes its Jacobians
            // at the new poses, so Get_Cq_a now holds other values.
            a = t->GetVariables_a();
            b = t->GetVariables_b();
            const int ia = index_of(a), ib = index_of(b);
            const int r = (int)dm->num_unilaterals + (int)(&c - &rows[0]);
            double v[12];
            int k = 0;
            for (SparseMatrixType::InnerIterator it(dm->host_data.D_T, r); it; ++it)
                v[k++] = it.value();
            out << ",0," << ia << ',' << ib << ",-1";
            const int lo = ia <= ib ? 0 : 6, hi = 6 - lo;
            for (int j = 0; j < 6; ++j)
                out << ',' << v[lo + j];
            for (int j = 0; j < 6; ++j)
                out << ',' << v[hi + j];
            for (int j = 0; j < 6; ++j)
                out << ",0";
            out << ',' << dm->host_data.b[r] << ',' << c->GetLagrangeMultiplier();
            continue;
        } else if (auto* t = dynamic_cast<ChConstraintTwoGeneric*>(c)) {
            a = t->GetVariables_a();
            b = t->GetVariables_b();
            kind = dynamic_cast<ChVariablesShaft*>(b) ? 1 : 2;
            out << ',' << kind << ',' << index_of(a) << ',' << index_of(b) << ",-1";
            cq(out, a, t->Get_Cq_a());
            cq(out, b, t->Get_Cq_b());
            cq(out, nullptr, t->Get_Cq_a());
        } else {
            auto* g = (ChConstraintThreeGeneric*)c;
            a = g->GetVariables_a();
            b = g->GetVariables_b();
            d = g->GetVariables_c();
            kind = dynamic_cast<ChVariablesShaft*>(d) ? 3 : 4;
            out << ',' << kind << ',' << index_of(a) << ',' << index_of(b) << ',' << index_of(d);
            cq(out, a, g->Get_Cq_a());
            cq(out, b, g->Get_Cq_b());
            cq(out, d, g->Get_Cq_c());
        }
        out << ',' << c->GetRightHandSide() << ',' << c->GetLagrangeMultiplier();
    }
    out << '\n';
}

static std::shared_ptr<ChBody> body(ChSystemMulticore& sys, double mass, ChVector3d inertia, ChVector3d pos) {
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(mass);
    b->SetInertiaXX(inertia);
    b->SetPos(pos);
    b->EnableCollision(true);
    sys.AddBody(b);
    return b;
}

template <class Material>
static void build(ChSystemMulticore& sys, int scene, std::shared_ptr<Material> mat) {
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->EnableCollision(true);
    utils::AddBoxGeometry(ground.get(), mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
    sys.AddBody(ground);
    // The housing box rests 0.1 mm above the floor (0.2 mm into it with
    // smooth contacts); the sphere hangs above the floor.
    const double gap = scene == 0 ? 0.0001 : -0.0002;
    auto housing = body(sys, 2.0, {0.02, 0.03, 0.04}, {0.5, 0, 0.1 + gap});
    utils::AddBoxGeometry(housing.get(), mat, ChVector3d(0.4, 0.3, 0.2));
    auto ball = body(sys, 1.0, {0.004, 0.004, 0.004}, {0, 1, 0.5});
    utils::AddSphereGeometry(ball.get(), mat, 0.1);
    if (scene == 0) {
        motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
        motor->Initialize(ball, ground, ChFrame<>(ChVector3d(0, 1, 0.5)));
        motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionRamp>(0.5, 3.0));
        sys.AddLink(motor);
    } else {
        auto rev = chrono_types::make_shared<ChLinkLockRevolute>();
        rev->Initialize(ball, ground, ChFrame<>(ChVector3d(0, 1, 0.5)));
        sys.AddLink(rev);
    }
    const double inertia[8] = {0.5, 1.2, 0.3, 0.8, 0.6, 0.4, 0.9, 0.7};
    std::vector<std::shared_ptr<ChShaft>> s;
    for (int i = 0; i < (scene == 0 ? 7 : 8); ++i) {
        auto shaft = chrono_types::make_shared<ChShaft>();
        shaft->SetInertia(inertia[i]);
        sys.AddShaft(shaft);
        s.push_back(shaft);
    }
    s[0]->SetAppliedLoad(1.5);
    s[3]->SetPosDt(2.0);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->Initialize(s[0], s[1]);
    gear->SetTransmissionRatio(-2);
    sys.Add(gear);
    auto planet = chrono_types::make_shared<ChShaftsPlanetary>();
    planet->Initialize(s[1], s[2], s[3]);
    planet->SetTransmissionRatioOrdinary(-0.5);
    sys.Add(planet);
    ChVector3d dir(2, 0, 0), x(1, 0, 0), y(0, 1, 0), z(0, 0, 1);
    auto box = chrono_types::make_shared<ChShaftsGearbox>();
    box->Initialize(s[4], s[3], housing, dir);
    box->SetTransmissionRatio(0.25);
    sys.Add(box);
    auto angled = chrono_types::make_shared<ChShaftsGearboxAngled>();
    angled->Initialize(s[5], s[4], housing, x, y);
    angled->SetTransmissionRatio(1.5);
    sys.Add(angled);
    auto spin = chrono_types::make_shared<ChShaftBodyRotation>();
    spin->Initialize(s[6], ball, ChVector3d(0, 0, 2));
    sys.Add(spin);
    auto angled2 = chrono_types::make_shared<ChShaftsGearboxAngled>();
    angled2->Initialize(s[6], s[5], ball, z, x);
    angled2->SetTransmissionRatio(-0.8);
    sys.Add(angled2);
    if (scene == 1) {
        s[7]->SetFixed(true);
        auto lock = chrono_types::make_shared<ChShaftsGear>();
        lock->Initialize(s[7], s[0]);
        lock->SetTransmissionRatio(1);
        sys.Add(lock);
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        cfg.solver.solver_mode = SolverMode::SLIDING;
        cfg.solver.max_iteration_normal = 0;
        cfg.solver.max_iteration_sliding = 30;
        cfg.solver.max_iteration_spinning = 0;
        cfg.solver.max_iteration_bilateral = 40;
        auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
        mat->SetFriction(0.4f);
        build(sys, 0, mat);
        auto particles = chrono_types::make_shared<ChParticleContainer>();
        sys.Add3DOFContainer(particles);
        particles->kernel_radius = 0.1;
        particles->collision_envelope = 0.001;
        particles->mass = 0.05;
        particles->contact_recovery_speed = 0.5;
        particles->max_velocity = 20;
        particles->mu = 0.2;
        particles->contact_mu = 0.3;
        std::vector<real3> pos, vel;
        for (int i = 0; i < 8; ++i) {
            pos.push_back(real3(-1.0 + 0.095 * (i % 4), -0.5 + 0.12 * (i / 4), 0.06 + 0.002 * i));
            vel.push_back(real3(0.1 * std::sin(i), 0.05 * std::cos(i), 0));
        }
        particles->AddBodies(pos, vel);
        row(out, sys, 0, 0);
        for (int k = 1; k <= 100; ++k) {
            sys.DoStepDynamics(0.005);
            row(out, sys, 0, k);
        }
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
        cfg.solver.max_iteration_bilateral = 60;
        auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
        mat->SetYoungModulus(1e7f);
        mat->SetFriction(0.4f);
        build(sys, 1, mat);
        row(out, sys, 1, 0);
        for (int k = 1; k <= 100; ++k) {
            sys.DoStepDynamics(5e-4);
            row(out, sys, 1, k);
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-shafts.csv" >/dev/null
