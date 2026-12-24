#!/usr/bin/env bash
# bash hydraulic-crane.sh BUILD OUT [--linearized|--descriptor|--markers]
# Hydraulic crane geometry and actuator from demo_MBS_hydraulic_crane.cpp.
# Apply a shorter reversal program, then repeat with a transverse payload force.
set -euo pipefail
[[ $# == 2 || ($# == 3 && ($3 == --linearized || $3 == --descriptor || $3 == --markers)) ]] || exit 2
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hydraulic-crane.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChHydraulicActuator.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

// Preserve explicit zero entries. Omitting them can change the structural
// ordering and hence the floating-point result in the pressure columns.
void dump(ChSolverSparseQR& solver, int scene, int step) {
    auto& matrix = solver.A();
    Eigen::SparseQR<ChSparseMatrix, Eigen::COLAMDOrdering<int>> qr;
    qr.compute(matrix);
    if (qr.info() != Eigen::Success || qr.rank() != matrix.cols())
        throw std::runtime_error("invalid QR reference");
    for (int j=0; j<matrix.outerSize(); ++j)
        for (ChSparseMatrix::InnerIterator it(matrix,j); it; ++it)
            std::cout << scene << ',' << step << ',' << it.row() << ',' << it.col() << ','
                      << it.value() << ",0,0\n";
    for (int i=0; i<matrix.rows(); ++i)
        std::cout << scene << ',' << step << ',' << i << ",-1," << solver.b()(i) << ','
                  << solver.x()(i) << ',' << qr.colsPermutation().indices()(i) << '\n';
}

void run(int scene, bool linearized, bool descriptor, bool markers = false) {
    constexpr double dt = 5e-4;
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration({0,0,-9.8});
    auto qr = std::make_shared<ChSolverSparseQR>();
    sys.SetSolver(qr);
    sys.SetTimestepperType(linearized ? ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED
                                    : ChTimestepper::Type::EULER_IMPLICIT);
    auto solver = std::static_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    solver->SetMaxIters(50);
    solver->SetAbsTolerances(1e-4,1e2);
    solver->AcceptTerminatedStep(false);
    auto ground = std::make_shared<ChBody>();
    auto boom = std::make_shared<ChBody>();
    auto ball = std::make_shared<ChBody>();
    const double angle = CH_PI/6;
    const ChVector3d center(.5*std::cos(angle),0,.5*std::sin(angle));
    ground->SetFixed(true);
    boom->SetMass(500);
    boom->SetPos(center);
    boom->SetRot(QuatFromAngleY(-angle));
    ball->SetMass(100);
    ball->SetPos(2*center + ChVector3d(0,0,-.3));
    for (auto body : {ground,boom,ball})
        sys.AddBody(body);
    auto pin = std::make_shared<ChLinkRevolute>();
    pin->Initialize(ground,boom,ChFrame<>(VNULL,QuatFromAngleX(CH_PI_2)));
    if (scene != 4)
        sys.AddLink(pin);
    auto sphere = std::make_shared<ChLinkLockSpherical>();
    // Rotating the marker basis by 45 degrees makes
    // the per-axis correction clamp act on both horizontal components.
    const auto axes = markers ? QuatFromAngleZ(CH_PI / 4) : QUNIT;
    sphere->Initialize(boom,ball,ChFrame<>(2*center,axes));
    if (scene == 3)
        ball->SetFixed(true);
    else
        sys.AddLink(sphere);

    auto input = std::make_shared<ChFunctionConst>(0.);
    auto actuator = std::make_shared<ChHydraulicActuator2>();
    actuator->SetInputFunction(input);
    actuator->Cylinder().SetInitialChamberLengths(.221,.221);
    actuator->Cylinder().SetInitialChamberPressures(4.163e6,3.461e6);
    actuator->DirectionalValve().SetInitialSpoolPosition(0);
    ChVector3d base(std::sqrt(3.)/2,0,0);
    const double initial = (center-base).Length();
    actuator->SetActuatorInitialLength(initial);
    actuator->Initialize(ground,boom,true,base,VNULL);
    sys.Add(actuator);
    // Closed valve, displaced payload. The first correction is limited
    // to 0.125 m/s, then removes the remaining joint gap on the next step.
    if (scene == 2) {
        sys.SetMaxPenetrationRecoverySpeed(.125);
        ball->SetPos(ball->GetPos() + ChVector3d(0,.0001,0));
    }
    auto slot = ball->AddAccumulator();
    for (int step=1;step<=(markers ? 8 : 40);++step) {
        const double command = scene == 2 ? 0 : step<=16 ? .6 : step<=36 ? -1 : 0;
        input->SetConstant(command);
        const double side = (scene == 1 || scene == 2) ? (step<=20 ? 128. : -96.) : 0;
        ball->EmptyAccumulator(slot);
        ball->AccumulateForce(slot,{0,side,0},VNULL,true);
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("failed actuator step");
        if (descriptor) {
            if (step == 1 || step == 2 || step == 17 || step == 40)
                dump(*qr, scene, step);
            continue;
        }
        auto delta = actuator->GetPoint2Abs()-actuator->GetPoint1Abs();
        double speed = Vdot(delta.GetNormalized(),boom->GetPosDt());
        auto pressure = actuator->GetCylinderPressures();
        std::cout << scene << ',' << step << ',' << command << ',' << side << ',' << solver->GetNumStepIterations()
                  << ',' << actuator->GetValvePosition() << ',' << pressure[0] << ',' << pressure[1]
                  << ',' << delta.Length()-initial << ',' << speed << ',' << actuator->GetActuatorForce();
        for (auto body : {boom,ball}) {
            xyz(body->GetPos());
            const auto& q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
            xyz(body->GetAppliedForce());
            xyz(body->GetAppliedTorque());
        }
        auto reaction = [&](const auto& joint) {
            auto first = joint->GetFrame1Abs();
            auto load = joint->GetReaction1();
            xyz(first.TransformDirectionLocalToParent(load.force));
            xyz(first.TransformDirectionLocalToParent(load.torque));
            if ((first.GetPos()-joint->GetFrame2Abs().GetPos()).Length() > (scene == 2 && step == 1 ? 4e-5 : 1e-8))
                throw std::runtime_error("joint drift");
        };
        reaction(pin);
        reaction(sphere);
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const bool descriptor = argc > 1 && std::string(argv[1]) == "--descriptor";
    if (argc > 1 && std::string(argv[1]) == "--markers") {
        run(2, true, false, true);
        return 0;
    }
    // Full pin/spherical crane, pin alone, spherical alone.
    const int scenes = descriptor ? 5 : argc > 1 ? 3 : 2;
    for (int i=0; i<scenes; ++i)
        run(i, argc > 1, descriptor);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "${@:3}" > "$out/cpp.csv"
