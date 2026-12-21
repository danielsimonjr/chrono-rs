#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-mixed.sh BUILD OUT [--precondition]
case "${3:-}" in
    "") precondition=false ;;
    --precondition) precondition=true ;;
    *) echo "Expected --precondition" >&2; exit 1 ;;
esac
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# Output: case, nv, nc, contact count, friction, lock penalty, inverse
# masses, free velocities, constraint rows and 12 cold solves. Each
# cold solve is followed by a warm solve with a changed external impulse.
cat > "$tmp/mixed.cpp" <<'CPP'
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChBodyEasy.h"
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;

void emit(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        std::cout << ',' << v[i];
}

class Capture : public ChSolverBB {
  public:
    int scene;
    static constexpr bool precondition = PRECONDITION;
    double Solve(ChSystemDescriptor& d) override {
        int n = d.CountActiveVariables(), m = d.CountActiveConstraints();
        int contacts = scene == 0 ? 0 : (scene == 3 ? 2 : 1);
        if (n != 12 || m != 3 + 3 * contacts)
            throw std::runtime_error("Unexpected dimensions");
        double penalty = scene >= 2 ? .025 : (precondition ? .001 : 1e-9);
        if (scene == 2)
            d.GetConstraints()[0]->SetComplianceTerm(.004);
        if (scene == 3) {
            // Different contact masses and CFM require distinct cone scales.
            d.GetConstraints()[3]->SetComplianceTerm(.02);
            d.GetConstraints()[7]->SetComplianceTerm(.09);
        }
        ChSparseMatrix J(m,n);
        d.PasteConstraintsJacobianMatrixInto(J);
        ChVectorDynamic<> inv, free, b(m);
        for (auto* v : d.GetVariables()) {
            if (v->IsActive()) {
                ChVectorDynamic<> unit = ChVectorDynamic<>::Ones(v->GetDOF());
                v->ComputeMassInverseTimesVector(v->State(), unit);
            }
        }
        d.FromVariablesToVector(inv);
        d.SchurComplementUpdateConstraints(true);
        d.SchurComplementRHS(b, &free);
        std::cout << scene << ',' << n << ',' << m << ',' << contacts << ',' << double(.4f) << ',' << penalty;
        emit(inv);
        emit(free);
        for (int i = 0; i < m; ++i) {
            auto* c = d.GetConstraints().at(i);
            auto expected = i < 3 ? ChConstraint::Mode::LOCK : ChConstraint::Mode::FRICTION;
            if (c->GetMode() != expected || !c->IsActive())
                throw std::runtime_error("Unexpected constraint order");
            std::cout << ',' << c->GetRightHandSide() << ',' << c->GetComplianceTerm();
            for (int j = 0; j < n; ++j)
                std::cout << ',' << J.coeff(i,j);
        }
        for (int mode : {0,1,2,3}) {
            for (auto [limit,tol] : {std::pair<int,double>{1,0}, {6,0}, {250,1e-7}}) {
                ChSolverADMM s;
                s.EnableWarmStart(false);
                s.SetDiagonalPreconditioner(precondition);
                s.SetRhoBilaterals(penalty);
                s.SetAcceleration(mode >= 2 ? ChSolverADMM::NESTEROV : ChSolverADMM::BASIC);
                s.SetStepAdjustPolicy(mode % 2 ? ChSolverADMM::BALANCED_FAST : ChSolverADMM::NONE);
                s.SetMaxIterations(limit);
                s.SetTolerancePrimal(tol);
                s.SetToleranceDual(tol);
                s.SetRecordViolation(true);
                s.Solve(d);
                ChVectorDynamic<> v,l;
                d.FromVariablesToVector(v);
                d.FromConstraintsToVector(l);
                auto& history = s.GetViolationHistory();
                int iterations = limit;
                // At zero tolerance Chrono always exhausts the budget, even if the residual vanishes.
                while (tol > 0 && iterations && history[iterations-1] == 0) --iterations;
                std::cout << ',' << mode << ',' << limit << ',' << tol << ',' << iterations
                          << ',' << s.GetErrorPrimal() << ',' << s.GetErrorDual();
                emit(v);
                emit(l);

                // Keep the descriptor's previous velocity and multipliers.
                // Change only the applied impulse on the first body's X DOF.
                auto* first = d.GetVariables().front();
                if (!first->IsActive() || first->GetOffset() != 0)
                    throw std::runtime_error("Expected active first body");
                auto before = first->Force()[0];
                first->Force()[0] += .125;
                s.EnableWarmStart(true);
                s.SetMaxIterations(6);
                s.SetTolerancePrimal(0);
                s.SetToleranceDual(0);
                s.Solve(d);
                d.FromVariablesToVector(v);
                d.FromConstraintsToVector(l);
                std::cout << ',' << .125 << ',' << 6 << ',' << s.GetErrorPrimal() << ',' << s.GetErrorDual();
                emit(v);
                emit(l);
                first->Force()[0] = before;
            }
        }
        std::cout << '\n';
        return ChSolverBB::Solve(d);
    }
};

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < (Capture::precondition ? 4 : 3); ++scene) {
        ChSystemNSC sys;
        sys.SetNumThreads(1,1,1);
        sys.SetGravityY();
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        auto mat = std::make_shared<ChContactMaterialNSC>();
        mat->SetFriction(.4f);
        mat->SetRestitution(0);
        auto sphere = std::make_shared<ChBodyEasySphere>(0.2, 60., false, true, mat);
        sphere->SetPos({0.,.199,0.});
        sphere->SetPosDt({scene == 2 ? .02 : .8, -.5, .1});
        sys.Add(sphere);
        std::shared_ptr<ChBody> partner;
        if (scene == 3) {
            partner = std::make_shared<ChBodyEasySphere>(.15, 250., false, true, mat);
            partner->SetPos({.5,.149,.05});
        } else {
            partner = std::make_shared<ChBody>();
            partner->SetMass(2.5);
            partner->SetPos({.15,.6,.05});
        }
        partner->SetPosDt({.1, .15, -.08});
        sys.Add(partner);
        auto joint = std::make_shared<ChLinkMateGeneric>(true,true,true,false,false,false);
        joint->Initialize(partner, sphere, ChFramed({.05,.4,.025}, QUNIT));
        sys.Add(joint);
        if (scene != 0) {
            auto floor = std::make_shared<ChBodyEasyBox>(4,1,4,1000,false,true,mat);
            floor->SetFixed(true);
            floor->SetPos({0.,-.5,0.});
            sys.Add(floor);
        }
        auto solver = std::make_shared<Capture>();
        solver->scene = scene;
        sys.SetSolver(solver);
        sys.DoStepDynamics(.005);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DPRECONDITION="$precondition" \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/mixed.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/mixed"
"$tmp/mixed" > "$out/cpp.csv"
