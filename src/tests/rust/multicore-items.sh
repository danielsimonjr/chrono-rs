#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-items.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# 40 compiled steps of four scenes with the items of
# ChSystemMulticore::AddOtherPhysicsItem that apply loads and with
# ChShaftBodyTranslation:
#   0  ChSystemMulticoreNSC, step 2 ms, the items as they are: the row of
#      ChShaftBodyTranslation is never injected (GetBilateralType,
#      ChSystemMulticore.cpp:463) and the loads of ChLoadContainer, which
#      has no VariablesFbLoadForces, do nothing
#   1  the same, with the real ChShaftBodyTranslation inside an item of
#      type SHAFT_BODY and the real ChLoadContainer with a
#      VariablesFbLoadForces that adds its IntLoadResidual_F
#   2  scene 0 in ChSystemMulticoreSMC, step 0.5 ms
#   3  scene 1 in ChSystemMulticoreSMC, step 0.5 ms
# Bodies: 0 the fixed floor (box 4 x 4 x 0.2 below z = 0), 1 and 2 two
# spheres of radius 0.1 that never reach it (mass 2 and 1, inertia (0.02,
# 0.03, 0.04) and (0.01, 0.02, 0.015)). Eight shafts (inertia 0.5, 1.2, 0.3,
# 0.8, 0.6, 0.4, 0.9, 0.7; shaft 2 with 1.5 N m applied), joined by
#   ChShaftsMotorLoad(0, 1), torque 0.5 + 30 t
#   ChShaftsAppliedTorque(4, 0), 0.75 N m
#   ChShaftsTorsionSpring(1, 2), 40 N m/rad, 0.7 N m s/rad
#   ChShaftsThermalEngine(2, 3), curve (-5, 2), (0, 8), (10, 20), throttle 0.6
#   ChShaftsTorqueConverter(3, 4, 5), capacity (0, 12), (0.5, 14), (1, 30),
#     torque ratio (0, 2), (0.8, 1.1), (1, 1)
#   ChShaftBodyTranslation(6, body 1), direction (1, 2, -0.5), position
#     (0.03, -0.02, 0.05)
#   ChShaftsGear(6, 7) ratio 1.5
#   ChLoadContainer: ChLoadBodyForce on body 1, (3, -2, 5) N in the body
#     axes at the body point (0.1, 0.05, -0.02) times 1 + 20 t;
#     ChLoadBodyForce on body 2, (1, 2, 3) N in world axes at the world point
#     (0.1, 1.05, 0.52); ChLoadBodyTorque on body 2, (0.2, -0.1, 0.3) N m in
#     world axes
# Before the steps 10, 20 and 30 the speeds of the shafts 3, 4 and 5 are set
# to (100, 40, 1), (100, 130, 1) (reverse flow) and (-10, 5, 0) (wrong
# direction of the impeller).
# Rows (no header), two per step, before and after it:
#   scene,step,side (0 before, 1 after),time, then 14 values per moving body:
#   position(3), rotation wxyz(4), its derivative GetRotDt wxyz(4), linear
#   velocity(3); 3 per shaft: angle, speed, acceleration; the reaction of
#   the translation (-GetForceReactionOnShaft, N) and of the gear; the number of
#   bilateral rows and their multipliers (2 values, zero for a missing row);
#   the seven values of the translation Jacobian that the step used.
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
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChShaftsAppliedTorque.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsMotorLoad.h"
#include "chrono/physics/ChShaftsThermalEngine.h"
#include "chrono/physics/ChShaftsTorqueConverter.h"
#include "chrono/physics/ChShaftsTorsionSpring.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <array>
#include <fstream>
#include <iomanip>
#include <memory>
using namespace chrono;
static_assert(sizeof(real) == 8);

// The constraint of a ChShaftBodyTranslation with the type of a
// ChShaftBodyRotation: every call goes to the real item.
struct Translation : ChShaftBodyRotation {
    std::shared_ptr<ChPhysicsItem> item;
    void Update(double t, UpdateFlags f) override { item->Update(t, f); }
    void ConstraintsBiReset() override { item->ConstraintsBiReset(); }
    void ConstraintsBiLoad_C(double f, double r, bool c) override { item->ConstraintsBiLoad_C(f, r, c); }
    void ConstraintsBiLoad_Ct(double f) override { item->ConstraintsBiLoad_Ct(f); }
    void LoadConstraintJacobians() override { item->LoadConstraintJacobians(); }
    void InjectConstraints(ChSystemDescriptor& d) override { item->InjectConstraints(d); }
    void ConstraintsFetch_react(double f) override { item->ConstraintsFetch_react(f); }
};

// A ChLoadContainer that hands its residual to the variables of the bodies.
struct Loads : ChLoadContainer {
    std::vector<std::shared_ptr<ChBody>> bodies;
    void VariablesFbLoadForces(double factor) override {
        ChVectorDynamic<> r(6 * bodies.size());
        r.setZero();
        std::vector<unsigned int> offsets;
        for (size_t i = 0; i < bodies.size(); ++i) {
            offsets.push_back(bodies[i]->GetOffset_w());
            bodies[i]->SetOffset_w((unsigned int)(6 * i));
        }
        IntLoadResidual_F(0, r, factor);
        for (size_t i = 0; i < bodies.size(); ++i) {
            bodies[i]->SetOffset_w(offsets[i]);
            bodies[i]->Variables().Force() += r.segment(6 * i, 6);
        }
    }
};

struct Scene {
    std::vector<std::shared_ptr<ChBody>> bodies;
    std::vector<std::shared_ptr<ChShaft>> s;
    std::shared_ptr<ChShaftBodyTranslation> translation;
    std::shared_ptr<ChShaftsGear> gear;
};

static void row(std::ofstream& out, ChSystemMulticore& sys, const Scene& sc, int scene, int step, int side, const double* jacobian) {
    out << scene << ',' << step << ',' << side << ',' << sys.GetChTime();
    for (int i = 1; i < 3; ++i) {
        const ChVector3d p = sc.bodies[i]->GetPos(), v = sc.bodies[i]->GetPosDt();
        const ChQuaterniond q = sc.bodies[i]->GetRot(), d = sc.bodies[i]->GetRotDt();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << d.e0()
            << ',' << d.e1() << ',' << d.e2() << ',' << d.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z();
    }
    for (auto& s : sc.s)
        out << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
    out << ',' << (side ? -sc.translation->GetForceReactionOnShaft() : 0.0) << ',' << (side ? -sc.gear->GetReaction2() : 0.0);
    double lambda[2] = {0, 0};
    int n = 0;
    if (side)
        for (auto* c : sys.GetSystemDescriptor()->GetConstraints())
            lambda[n++] = c->GetLagrangeMultiplier();
    out << ',' << n << ',' << lambda[0] << ',' << lambda[1];
    for (int k = 0; k < 7; ++k)
        out << ',' << jacobian[k];
    out << '\n';
}

template <class Material>
static Scene build(ChSystemMulticore& sys, bool wrapped) {
    Scene sc;
    auto mat = chrono_types::make_shared<Material>();
    auto add = [&](double mass, ChVector3d inertia, ChVector3d pos, bool fixed) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(mass);
        b->SetInertiaXX(inertia);
        b->SetPos(pos);
        b->SetFixed(fixed);
        b->EnableCollision(true);
        if (fixed)
            utils::AddBoxGeometry(b.get(), mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
        else
            utils::AddSphereGeometry(b.get(), mat, 0.1);
        sys.AddBody(b);
        sc.bodies.push_back(b);
        return b;
    };
    add(1, {1, 1, 1}, {0, 0, 0}, true);
    auto one = add(2, {0.02, 0.03, 0.04}, {0.5, 0, 1.5}, false);
    auto two = add(1, {0.01, 0.02, 0.015}, {0, 1, 1.5}, false);
    one->SetRot(QuatFromAngleX(0.4) * QuatFromAngleZ(-0.9));
    one->SetAngVelLocal({1.5, -2, 0.7});
    one->SetPosDt({0.1, 0.2, 0.3});
    two->SetRot(QuatFromAngleY(1.1));
    two->SetAngVelLocal({-0.5, 1, 2});
    const double inertia[8] = {0.5, 1.2, 0.3, 0.8, 0.6, 0.4, 0.9, 0.7};
    const double speed[8] = {1, -2, 3, 5, 2, 0.5, 0.4, 0};
    for (int i = 0; i < 8; ++i) {
        auto s = chrono_types::make_shared<ChShaft>();
        s->SetInertia(inertia[i]);
        s->SetPos(0.1 * i);
        s->SetPosDt(speed[i]);
        sys.AddShaft(s);
        sc.s.push_back(s);
    }
    auto& s = sc.s;
    s[2]->SetAppliedLoad(1.5);
    auto curve = [](std::vector<std::array<double, 2>> points) {
        auto f = chrono_types::make_shared<ChFunctionInterp>();
        for (auto& p : points)
            f->AddPoint(p[0], p[1]);
        return f;
    };
    auto motor = chrono_types::make_shared<ChShaftsMotorLoad>();
    motor->Initialize(s[0], s[1]);
    motor->SetLoadFunction(chrono_types::make_shared<ChFunctionRamp>(0.5, 30));
    sys.Add(motor);
    auto applied = chrono_types::make_shared<ChShaftsAppliedTorque>();
    applied->Initialize(s[4], s[0]);
    applied->SetTorque(0.75);
    sys.Add(applied);
    auto spring = chrono_types::make_shared<ChShaftsTorsionSpring>();
    spring->Initialize(s[1], s[2]);
    spring->SetTorsionalStiffness(40);
    spring->SetTorsionalDamping(0.7);
    sys.Add(spring);
    auto engine = chrono_types::make_shared<ChShaftsThermalEngine>();
    engine->Initialize(s[2], s[3]);
    engine->SetTorqueCurve(curve({{-5, 2}, {0, 8}, {10, 20}}));
    engine->SetThrottle(0.6);
    sys.Add(engine);
    auto converter = chrono_types::make_shared<ChShaftsTorqueConverter>();
    converter->Initialize(s[3], s[4], s[5]);
    converter->SetCurveCapacityFactor(curve({{0, 12}, {0.5, 14}, {1, 30}}));
    converter->SetCurveTorqueRatio(curve({{0, 2}, {0.8, 1.1}, {1, 1}}));
    sys.Add(converter);
    sc.translation = chrono_types::make_shared<ChShaftBodyTranslation>();
    sc.translation->Initialize(s[6], one, ChVector3d(1, 2, -0.5), ChVector3d(0.03, -0.02, 0.05));
    if (wrapped) {
        auto typed = chrono_types::make_shared<Translation>();
        typed->item = sc.translation;
        sys.Add(typed);
    } else
        sys.Add(sc.translation);
    sc.gear = chrono_types::make_shared<ChShaftsGear>();
    sc.gear->Initialize(s[6], s[7]);
    sc.gear->SetTransmissionRatio(1.5);
    sys.Add(sc.gear);
    std::shared_ptr<ChLoadContainer> loads;
    if (wrapped) {
        auto l = chrono_types::make_shared<Loads>();
        l->bodies = sc.bodies;
        loads = l;
    } else
        loads = chrono_types::make_shared<ChLoadContainer>();
    auto force = chrono_types::make_shared<ChLoadBodyForce>(one, ChVector3d(3, -2, 5), true, ChVector3d(0.1, 0.05, -0.02), true);
    force->SetModulationFunction(chrono_types::make_shared<ChFunctionRamp>(1, 20));
    loads->Add(force);
    loads->Add(chrono_types::make_shared<ChLoadBodyForce>(two, ChVector3d(1, 2, 3), false, ChVector3d(0.1, 1.05, 0.52), false));
    loads->Add(chrono_types::make_shared<ChLoadBodyTorque>(two, ChVector3d(0.2, -0.1, 0.3), false));
    sys.Add(loads);
    return sc;
}

template <class System, class Material>
static void run(std::ofstream& out, int scene, double dt) {
    System sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    auto& cfg = *sys.GetSettings();
    cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
    cfg.solver.max_iteration_bilateral = 60;
    Scene sc = build<Material>(sys, scene % 2 == 1);
    const double zero[7] = {0, 0, 0, 0, 0, 0, 0};
    for (int k = 1; k <= 40; ++k) {
        const double speeds[3][3] = {{100, 40, 1}, {100, 130, 1}, {-10, 5, 0}};
        if (k % 10 == 0 && k < 40)
            for (int i = 0; i < 3; ++i)
                sc.s[3 + i]->SetPosDt(speeds[k / 10 - 1][i]);
        row(out, sys, sc, scene, k, 0, zero);
        sys.DoStepDynamics(dt);
        double jacobian[7] = {0, 0, 0, 0, 0, 0, 0};
        if (scene % 2 == 1) {
            // The first bilateral row, the column of the body first.
            const auto& d = sys.data_manager->host_data.D_T;
            int n = 0;
            for (SparseMatrixType::InnerIterator it(d, sys.data_manager->num_unilaterals); it && n < 7; ++it)
                jacobian[n++] = it.value();
        }
        row(out, sys, sc, scene, k, 1, jacobian);
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    run<ChSystemMulticoreNSC, ChContactMaterialNSC>(out, 0, 2e-3);
    run<ChSystemMulticoreNSC, ChContactMaterialNSC>(out, 1, 2e-3);
    run<ChSystemMulticoreSMC, ChContactMaterialSMC>(out, 2, 5e-4);
    run<ChSystemMulticoreSMC, ChContactMaterialSMC>(out, 3, 5e-4);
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-items.csv" >/dev/null
