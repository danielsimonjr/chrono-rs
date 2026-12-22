#!/usr/bin/env bash
# bash archive-multi.sh [--chain|--psor] BUILD OUT [REWRITTEN_CHECKPOINT_DIR]
# Two speed motors on one ground. BB, ADMM and APGD use one global solve.
# 0..2 converge and restart. 3..4 intentionally stop BB and APGD early on
# unequal inertias. Keep the raw snapshot to check rejection on restart.
# With --chain the second motor is mounted on the first rotor.
# Cases 0..1 PSOR, 2 ADMM, 3 BB. 1 and 2 use displaced markers.
# 2 and 3 reverse the second link. All four restart after step 4.
# --psor uses custom projected sweeps for the first three chains,
# with warm start, relaxation, sharpness and convergence settings.
# Cases 3 and 4 share a fixed ground and differ only in warm start.
# Their two-sweep trajectories run without reloading the rejected snapshot.
# Headerless rows: case, restart, step, time, then for each rotor
# position XYZ, quaternion WXYZ, velocity XYZ, spin XYZ, signed motor torque.
set -euo pipefail
mode=multi
last=4
if [[ ${1:-} == --chain ]]; then
    mode=chain
    last=3
    shift
elif [[ ${1:-} == --psor ]]; then
    mode=psor
    shift
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/physics/ChBody.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace chrono {
// Required for ChSystem's shared ChSolver pointer in this revision.
CH_UPCASTING(ChSolverBB, ChIterativeSolverVI)
CH_UPCASTING(ChSolverADMM, ChIterativeSolverVI)
CH_UPCASTING(ChSolverAPGD, ChIterativeSolverVI)
}

using namespace chrono;
constexpr double dt = 1. / 128.;
using Motor = ChLinkMotorRotation;

void load(ChSystemNSC& sys, const std::string& path) {
    sys.SetNumThreads(1);
    std::ifstream file(path);
    if (!file) throw std::runtime_error("missing input " + path);
    ChArchiveInJSON archive(file);
    archive >> CHNVP(sys);
}

void save(ChSystemNSC& sys, const std::string& path) {
    std::ofstream file(path);
    {
        ChArchiveOutJSON archive(file);
        archive << CHNVP(sys);
    }
    file.close();
    if (!file) throw std::runtime_error("failed export");
}

std::shared_ptr<ChIterativeSolverVI> settings(int id, bool chain, bool psor) {
    if (psor) {
        auto sweep = std::make_shared<ChSolverPSOR>();
        sweep->SetMaxIterations(id == 0 ? 96 : id < 3 ? 128 : 2);
        sweep->SetTolerance(id == 1 ? 1e-13 : 0.);
        sweep->SetOmega(id < 3 ? 1.125 : .75);
        sweep->SetSharpnessLambda(id == 2 ? .875 : id < 3 ? 1. : .625);
        sweep->EnableWarmStart(id == 1 || id == 2 || id == 4);
        return sweep;
    }
    if (chain) {
        if (id < 2) return std::make_shared<ChSolverPSOR>();
        id = id == 2 ? 1 : 0;  // warm ADMM or cold BB
    }
    std::shared_ptr<ChIterativeSolverVI> solver;
    if (id == 0 || id == 3) {
        auto bb = std::make_shared<ChSolverBB>();
        bb->EnableDiagonalPreconditioner(false);
        bb->SetMaxStepsArmijoLineSearch(5);
        bb->SetMaxStepsArmijoBacktrace(4);
        solver = bb;
    } else if (id == 1) {
        auto admm = std::make_shared<ChSolverADMM>();
        admm->SetRhoBilaterals(.0001);
        admm->SetTolerancePrimal(1e-13);
        admm->SetToleranceDual(1e-13);
        admm->SetStepAdjustPolicy(ChSolverADMM::NONE);
        solver = admm;
    } else {
        solver = std::make_shared<ChSolverAPGD>();
    }
    solver->SetMaxIterations(id < 3 ? 128 : 2);
    solver->SetTolerance(1e-13);
    solver->EnableWarmStart(id == 1 || id == 2);
    return solver;
}

void replay(const std::string& path, int id, const std::string& checkpoint, bool resume, bool rewritten, bool chain, bool psor) {
    ChSystemNSC sys;
    load(sys, path);
    auto solver = std::dynamic_pointer_cast<ChIterativeSolverVI>(sys.GetSolver());
    if (!solver || solver->GetType() != settings(id, chain, psor)->GetType() ||
        solver->GetMaxIterations() != settings(id, chain, psor)->GetMaxIterations() || sys.GetChTime() != (resume ? 4 * dt : 0.))
        throw std::runtime_error("solver or clock not restored");
    for (const auto& motor : sys.GetLinks()) {
        auto speed = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(motor);
        if (!speed) throw std::runtime_error("expected speed motor");
        if (resume && !rewritten) speed->SetAngleOffset(speed->GetMotorAngle());
        if (speed->GetAngleOffset() != speed->GetMotorAngle())
            throw std::runtime_error("incorrect angle offset");
    }
    auto field = [](double x) {
        if (!std::isfinite(x)) throw std::runtime_error("nonfinite trajectory");
        std::cout << ',' << x;
    };
    auto vec = [&](const ChVector3d& v) { field(v.x()); field(v.y()); field(v.z()); };
    for (int step = (resume ? 5 : 1); step <= 8; ++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (!resume && step == 4) save(sys, checkpoint);
        std::cout << id << ',' << resume << ',' << step;
        field(sys.GetChTime());
        for (int i=0; i<2; ++i) {
            auto body = sys.GetBodies().at(i+1);
            vec(body->GetPos());
            auto q = body->GetRot();
            field(q.e0()); field(q.e1()); field(q.e2()); field(q.e3());
            vec(body->GetPosDt());
            vec(body->GetAngVelParent());
            field(std::dynamic_pointer_cast<Motor>(sys.GetLinks().at(i))->GetMotorTorque());
        }
        std::cout << '\n';
    }
}

void setup_chain(ChSystemNSC& sys, int id) {
    sys.SetGravityY();
    const bool displaced = id == 1 || id == 2;
    const double arm[] = {0., .25, .875};
    for (int i=0; i<3; ++i) {
        auto body = std::make_shared<ChBody>();
        body->SetPos({displaced ? arm[i] : 0., 0., 0.});
        body->SetFixed(i == 0);
        body->SetMass(i == 2 ? 1. : 4.);
        body->SetInertiaXX(ChVector3d(i == 2 ? .25 : 1.));
        sys.AddBody(body);
    }
    for (int i=0; i<2; ++i) {
        auto motor = std::make_shared<ChLinkMotorRotationSpeed>();
        motor->SetSpeedFunction(std::make_shared<ChFunctionRamp>(i ? -1.5 : .5, i ? 12. : -24.));
        const bool reverse = i && id >= 2;
        ChFrame<> pivot(ChVector3d(i && displaced ? .75 : 0., 0., 0.));
        motor->Initialize(sys.GetBodies()[reverse ? i : i+1], sys.GetBodies()[reverse ? i+1 : i], pivot);
        sys.AddLink(motor);
    }
}

void setup_multi(ChSystemNSC& sys, int id, const std::string& directory) {
    load(sys, directory + "/core-archive-2.json");
    for (int i=0; i<2; ++i) {
        auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(sys.GetLinks().at(i));
        motor->SetSpeedFunction(std::make_shared<ChFunctionRamp>(i ? -1.5 : .5, i ? 12. : -24.));
        if (id == 2) {
            auto rotor = sys.GetBodies().at(i+1);
            rotor->SetMass(2.);
            rotor->SetInertiaXX(ChVector3d(.5));
        }
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const std::string mode = argv[3];
    const bool psor = mode == "psor";
    for (int id = 0; id < (mode == "chain" ? 4 : 5); ++id) {
        const bool chain = mode == "chain" || (psor && id < 3);
        ChSystemNSC sys;
        if (chain) setup_chain(sys, id);
        else setup_multi(sys, id, argv[1]);
        if (psor || !chain || id >= 2) sys.SetSolver(settings(id, chain, psor));
        const auto suffix = std::to_string(id) + ".json";
        const auto initial = argv[2] + ("/archive-" + mode + "-" + suffix);
        const auto checkpoint = "/archive-" + mode + "-resume-" + suffix;
        save(sys, initial);
        replay(initial, id, argv[2] + checkpoint, false, false, chain, psor);
        if (chain || id < 3) replay((argc == 5 ? argv[4] : argv[2]) + checkpoint, id, "", true, argc == 5, chain, psor);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(dirname "$0")/../../../rust/tests" "$out" "$mode" "${@:3}" > "$out/cpp.csv"
for ((i=0; i<=last; ++i)); do
    sed -i 's/[[:space:]]*$//' "$out/archive-$mode-"{,resume-}"$i.json"
done
