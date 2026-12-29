#!/usr/bin/env bash
# Usage: bash track-rig-dynamics.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle; ITERATIONS overrides the 150 iterations of the BB solver)
# Advance the real ChTrackTestRig of case 0 of track-test-rig.sh, with the Bullet collision system that
# demo_VEH_TrackTestRig sets (case 0 there runs without one, so without any contact) (M113 single-pin left assembly with its 63 shoes,
# the data driver, ride height 0.55 m, limit 0.15 m, delay 0.02 s, maximum torque 5000 N m, steps of 2 ms) and
# print the state of every body and the contacts that the solver used.
# Members that the rig keeps private are read with -fno-access-control.
# Headerless cpp.csv, one record per line, the kind first:
#   0, case, track flag, body count, post count, solver iterations, envelope, margin
#   1, step, body, mass, Ixx, Iyy, Izz, Ixy, Ixz, Iyz, fixed, collide, family, px, py, pz, qw, qx, qy, qz, vx, vy, vz,
#      wx, wy, wz (world angular velocity); step -1 is the state after Initialize, step s the state after step s.
#   2, step, time before the step, throttle, axle load, axle speed, tensioner length, tensioner rate, tensioner force
#      (of a distance idler: the marker distance of its actuator, its rate and the X reaction force on marker 2),
#      solver iterations, solver error, contact count, then per post the setpoint, its rate and the motor force.
#   4, step, GetMass, then per post GetActuatorMarkerDist and GetActuatorForce (after Initialize and after
#      each recorded step).
#   5, step, part kind, index, mass, transform position xyz and rotation wxyz, COM frame position xyz and rotation
#      wxyz, inertia (row-major 3x3): ChPart::GetMass, GetTransform, GetCOMFrame and GetInertia of each part
#      after its own InitializeInertiaProperties and UpdateInertiaProperties (only with INERTIA=1, after
#      Initialize; nothing calls those of a track wheel in C++). Kinds: 0 sprocket, 1 brake, 2 idler, 3 idler wheel, 4 suspension, 5 road wheel, 6 roller,
#      7 shoe, 8 track assembly.
#   6, step, shoe index, ChTrackShoe::GetTension xyz (only with TENSION=1, after each recorded step).
#   3, step, body A, body B, pA xyz, pB xyz, normal xyz (first column of the contact plane), second and third columns,
#      distance, effective radius, force in the contact plane xyz, torque in the contact plane xyz.
# BOUNCE (default 0.15, the value that ChSystemNSC::SetMinBounceSpeed documents) is passed to
# SetMinBounceSpeed. ChContactContainerNSC leaves min_bounce_speed uninitialized (ChContactContainerNSC.h:149)
# and ChTrackTestRig never sets it; BOUNCE= (empty) keeps that indeterminate value. log.txt prints the
# compiled value (0 in the reference build) and the value in use.
# RESTITUTION=0 sets the restitution of every collision shape to zero after Initialize.
# INPUTS (default data/vehicle/M113/test_rig/TTR_inputs.dat) is the path of the table of the data driver:
# time, one displacement per post and the throttle on each line.
# TRACK=0 builds the rig without track shoes (ChTrackTestRig with create_track false).
# ASSEMBLY (default the M113 single-pin left assembly) names another track assembly file of data/vehicle,
# or an absolute path.
# INERTIA=1 adds the records 5 of the parts after Initialize.
# TENSION=1 adds the records 6.
# KICK (default none) is a list of groups of seven numbers: a body index, its velocity xyz in m/s and its angular
# velocity xyz in world axes in rad/s, set after Initialize and before the record of step -1.
# SOLVER=lu replaces ChSolverBB by ChSolverSparseLU, which solves the equations of a rig without contacts to
# rounding (its records have 0 iterations and error 0). COLLISION=0 builds the rig without a collision system, as
# a ChSystem does by default. ChSolverBB throws for the stiffness matrices of bushings.
# DELAY (default 0.02) is passed to SetDisplacementDelay: with 0 the driver gives the table inputs
# (throttle and displacements) from the first step on.
# PERTURB=i moves body i by one unit in the last place along X after Initialize (the sensitivity of the
# compiled rig to rounding); the default -1 moves nothing.
# RECORD_FROM (default -1) skips the body and input records of the steps before it (the header stays).
# STEPS (default 1) steps are taken; contacts are listed for the steps in CONTACT_STEPS (default 0, all when
# empty); bodies outside the system are -1. The committed table is the default: the state after Initialize
# and one step from rest.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
iterations=${3:-150}
steps=${STEPS:-1}
contact_steps=${CONTACT_STEPS-0}
bounce=${BOUNCE-0.15}
track=${TRACK:-1}
restitution=${RESTITUTION:-1}
assembly=${ASSEMBLY:-M113/track_assembly/M113_TrackAssemblySinglePin_Left.json}
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
inputs=${INPUTS:-$repo/data/vehicle/M113/test_rig/TTR_inputs.dat}
record_from=${RECORD_FROM:--1}
perturb=${PERTURB:--1}
inertia=${INERTIA:-0}
tension=${TENSION:-0}
kick=${KICK:-}
solver=${SOLVER:-bb}
collision=${COLLISION:-1}
delay=${DELAY:-0.02}
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/rig.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iostream>
#include <memory>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h"
#include "chrono_vehicle/tracked_vehicle/idler/ChTranslationalIdler.h"
#include "chrono_vehicle/tracked_vehicle/idler/ChDistanceIdler.h"

using namespace chrono;
using namespace chrono::vehicle;

static int index_of(const std::vector<std::shared_ptr<ChBody>>& bodies, ChContactable* c) {
    auto b = dynamic_cast<ChBody*>(c);
    for (size_t i = 0; i < bodies.size(); i++)
        if (bodies[i].get() == b)
            return int(i);
    return -1;
}

class Report : public ChContactContainer::ReportContactCallback {
  public:
    Report(std::ostream& csv, const std::vector<std::shared_ptr<ChBody>>& bodies, int step)
        : m_csv(csv), m_bodies(bodies), m_step(step), count(0) {}
    virtual bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane,
                                 double distance, double eff_radius, const ChVector3d& force,
                                 const ChVector3d& torque, ChContactable* modA, ChContactable* modB,
                                 int constraint_offset) override {
        count++;
        if (m_step < 0)
            return true;
        m_csv << 3 << ',' << m_step << ',' << index_of(m_bodies, modA) << ',' << index_of(m_bodies, modB);
        for (const auto& v : {pA, pB, plane.GetAxisX(), plane.GetAxisY(), plane.GetAxisZ()})
            m_csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
        m_csv << ',' << distance << ',' << eff_radius;
        for (const auto& v : {force, torque})
            m_csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
        m_csv << '\n';
        return true;
    }
    std::ostream& m_csv;
    const std::vector<std::shared_ptr<ChBody>>& m_bodies;
    int m_step;
    int count;
};

static void bodies_out(std::ostream& csv, const std::vector<std::shared_ptr<ChBody>>& bodies, int step) {
    for (size_t i = 0; i < bodies.size(); i++) {
        const auto& b = bodies[i];
        const auto& J = b->GetInertia();
        const auto p = b->GetPos();
        const auto q = b->GetRot();
        const auto v = b->GetPosDt();
        const auto w = b->GetAngVelParent();
        int family = -1;
        if (b->GetCollisionModel())
            family = b->GetCollisionModel()->GetFamily();
        csv << 1 << ',' << step << ',' << i << ',' << b->GetMass() << ',' << J(0, 0) << ',' << J(1, 1) << ','
            << J(2, 2) << ',' << J(0, 1) << ',' << J(0, 2) << ',' << J(1, 2) << ',' << int(b->IsFixed()) << ','
            << int(b->IsCollisionEnabled()) << ',' << family << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
            << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ',' << v.y() << ','
            << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    const int iterations = std::atoi(argv[3]);
    const int steps = std::atoi(argv[4]);
    std::set<int> contact_steps;
    {
        std::istringstream list(argv[5]);
        int s;
        while (list >> s)
            contact_steps.insert(s);
    }
    const bool track = std::atoi(argv[8]) != 0;
    const std::string assembly = argv[7];
    const std::string file = assembly[0] == '/' ? assembly : GetVehicleDataFile(assembly);
    // The file constructor of the rig reads the two pin templates only and dereferences a null assembly for a
    // band file (ChTrackTestRig.cpp:98-104), so a band assembly is read first.
    std::unique_ptr<ChTrackTestRig> owner(
        file.find("Band") == std::string::npos
            ? new ChTrackTestRig(file, track, ChContactMethod::NSC)
            : new ChTrackTestRig(ReadTrackAssemblyJSON(file), track, ChContactMethod::NSC));
    ChTrackTestRig& rig = *owner;
    // As demo_VEH_TrackTestRig: Bullet collision detection (a ChSystem has none by default).
    if (std::atoi(argv[16]))
        rig.GetSystem()->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto driver = chrono_types::make_shared<ChTrackTestRigDataDriver>(argv[10]);
    rig.SetDriver(driver);
    rig.SetInitialRideHeight(0.55);
    rig.SetDisplacementLimit(0.15);
    rig.SetDisplacementDelay(std::atof(argv[18]));
    rig.SetMaxTorque(5000);
    rig.Initialize();
    auto sys = rig.GetSystem();
    auto nsc = static_cast<ChContactContainerNSC*>(sys->GetContactContainer().get());
    std::cout << std::setprecision(17) << "compiled min_bounce_speed " << nsc->min_bounce_speed << '\n';
    if (std::string(argv[6]).size())
        static_cast<ChSystemNSC*>(sys)->SetMinBounceSpeed(std::atof(argv[6]));
    std::cout << "min_bounce_speed " << nsc->min_bounce_speed << '\n';
    if (std::atoi(argv[9]) == 0)
        for (const auto& b : sys->GetBodies())
            if (b->GetCollisionModel())
                for (const auto& s : b->GetCollisionModel()->GetShapeInstances())
                    std::static_pointer_cast<ChContactMaterialNSC>(s.shape->GetMaterial())->SetRestitution(0);
    if (std::string(argv[15]) == "lu")
        sys->SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    else
        sys->GetSolver()->AsIterative()->SetMaxIterations(iterations);
    auto solver = std::dynamic_pointer_cast<ChIterativeSolverVI>(sys->GetSolver());
    const auto& bodies = sys->GetBodies();
    const size_t n = rig.m_post.size();
    auto idler = std::dynamic_pointer_cast<ChTranslationalIdler>(rig.GetTrackAssembly()->GetIdler());
    auto distance = std::dynamic_pointer_cast<ChDistanceIdler>(rig.GetTrackAssembly()->GetIdler());
    // Length, rate and force of the tensioner: the ChLinkTSDA of a translational idler, or for a distance
    // idler the distance of the two markers of its ChLinkLockLinActuator, its rate and the X force of the
    // reaction on marker 2.
    auto tensioner = [&]() -> std::array<double, 3> {
        if (idler)
            return {idler->m_tensioner->GetLength(), idler->m_tensioner->GetVelocity(), idler->m_tensioner->GetForce()};
        auto link = distance->m_tensioner;
        auto d = link->GetMarker1()->GetAbsCoordsys().pos - link->GetMarker2()->GetAbsCoordsys().pos;
        auto v = link->GetMarker1()->GetAbsCoordsysDt().pos - link->GetMarker2()->GetAbsCoordsysDt().pos;
        return {d.Length(), d.Dot(v) / d.Length(), link->GetReaction2().force.x()};
    };
    csv << 0 << ',' << 0 << ',' << int(track) << ',' << bodies.size() << ',' << n << ',' << iterations << ','
        << ChCollisionModel::GetDefaultSuggestedEnvelope() << ',' << ChCollisionModel::GetDefaultSuggestedMargin()
        << '\n';
    const int record_from = std::atoi(argv[11]);
    const int perturb = std::atoi(argv[12]);
    if (perturb >= 0) {
        auto p = bodies[perturb]->GetPos();
        p.x() = std::nextafter(p.x(), 1e300);
        bodies[perturb]->SetPos(p);
    }
    {
        std::istringstream kicks(argv[17]);
        double i, v[6];
        while (kicks >> i >> v[0] >> v[1] >> v[2] >> v[3] >> v[4] >> v[5]) {
            bodies[size_t(i)]->SetPosDt(ChVector3d(v[0], v[1], v[2]));
            bodies[size_t(i)]->SetAngVelParent(ChVector3d(v[3], v[4], v[5]));
        }
    }
    auto actuators = [&](int step) {
        csv << 4 << ',' << step << ',' << rig.GetMass();
        for (int i = 0; i < int(n); i++)
            csv << ',' << rig.GetActuatorMarkerDist(i) << ',' << rig.GetActuatorForce(i);
        csv << '\n';
    };
    if (record_from < 0) {
        bodies_out(csv, bodies, -1);
        actuators(-1);
    }
    if (std::atoi(argv[13])) {
        auto track = rig.GetTrackAssembly();
        track->InitializeInertiaProperties();
        track->UpdateInertiaProperties();
        auto part = [&](int kind, size_t index, ChPart& p) {
            p.InitializeInertiaProperties();
            p.UpdateInertiaProperties();
            const auto& x = p.GetTransform();
            const auto& c = p.GetCOMFrame();
            csv << 5 << ',' << -1 << ',' << kind << ',' << index << ',' << p.GetMass();
            for (const auto& f : {x, c})
                csv << ',' << f.GetPos().x() << ',' << f.GetPos().y() << ',' << f.GetPos().z() << ','
                    << f.GetRot().e0() << ',' << f.GetRot().e1() << ',' << f.GetRot().e2() << ',' << f.GetRot().e3();
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    csv << ',' << p.GetInertia()(i, j);
            csv << '\n';
        };
        part(0, 0, *track->GetSprocket());
        part(1, 0, *track->GetBrake());
        part(2, 0, *track->GetIdler());
        part(3, 0, *track->GetIdlerWheel());
        for (size_t i = 0; i < track->GetNumTrackSuspensions(); i++) {
            part(4, i, *track->GetTrackSuspension(i));
            part(5, i, *track->GetRoadWheel(i));
        }
        for (size_t i = 0; i < track->GetNumRollers(); i++)
            part(6, i, *track->GetRoller(i));
        for (size_t i = 0; i < track->GetNumTrackShoes(); i++)
            part(7, i, *track->GetTrackShoe(i));
        part(8, 0, *track);
    }
    auto axle = rig.GetTrackAssembly()->GetSprocket()->GetAxle();
    for (int s = 0; s < steps; s++) {
        const double time = rig.GetChTime();
        rig.Advance(2e-3);
        if (s < record_from)
            continue;
        bodies_out(csv, bodies, s);
        auto report = chrono_types::make_shared<Report>(csv, bodies, contact_steps.empty() || contact_steps.count(s) ? s : -1);
        sys->GetContactContainer()->ReportAllContacts(report);
        csv << 2 << ',' << s << ',' << time << ',' << rig.GetThrottleInput() << ',' << axle->GetAppliedLoad() << ','
            << axle->GetPosDt() << ',' << tensioner()[0] << ',' << tensioner()[1] << ',' << tensioner()[2] << ','
            << (solver ? solver->GetIterations() : 0) << ',' << (solver ? solver->GetError() : 0)
            << ',' << report->count;
        for (size_t i = 0; i < n; i++) {
            auto f = rig.m_post_linact[i]->GetMotionFunction();
            csv << ',' << f->GetVal(rig.GetChTime()) << ',' << f->GetDer(rig.GetChTime()) << ','
                << rig.m_post_linact[i]->GetMotorForce();
        }
        csv << '\n';
        actuators(s);
        if (std::atoi(argv[14]))
            for (size_t i = 0; i < rig.GetTrackAssembly()->GetNumTrackShoes(); i++) {
                const auto f = rig.GetTrackAssembly()->GetTrackShoe(i)->GetTension();
                csv << 6 << ',' << s << ',' << i << ',' << f.x() << ',' << f.y() << ',' << f.z() << '\n';
            }
    }
}
CPP
legacy=()
if [[ ${LEGACY_DOUBLE_PIN:-0} == 1 ]]; then
    source "$here/legacy-double-pin.bash"
    legacy_double_pin "$root" "$out" --contacts
    legacy=(-rdynamic -DCH_API_COMPILE_VEHICLE -I"$root/src/chrono_thirdparty/yaml-cpp/include"
            "$out/legacy-shoe.cpp" "$out/legacy-arc.cpp")
fi
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -fno-access-control -I"$root/src" -I"$here" -I"$build" \
    -I"$root/src/chrono/collision/bullet" -isystem "$eigen" "$out/rig.cpp" "${legacy[@]}" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/rig"
"$out/rig" "$out/cpp.csv" "$repo/data" "$iterations" "$steps" "$contact_steps" "$bounce" "$assembly" "$track" "$restitution" "$inputs" "$record_from" "$perturb" "$inertia" "$tension" "$solver" "$collision" "$kick" "$delay" > "$out/log.txt"
