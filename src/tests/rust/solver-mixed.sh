#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-mixed.sh BUILD OUT [--precondition|--blocks|--steps]
steps=false
blocks=false
case "${3:-}" in
    "") precondition=false ;;
    --precondition) precondition=true ;;
    --blocks) blocks=true; precondition=false ;;
    --steps) blocks=true; steps=true; precondition=false ;;
    *) echo "Expected --precondition, --blocks or --steps" >&2; exit 1 ;;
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
# --blocks replaces the mass diagonal by two row-major 6-by-6 inverse mass
# blocks. Cases 0..3 use no preconditioner, cases 4..7 enable it.
# --steps uses the same block layout for cases 1,3,5,7. Each has 18
# cold/warm pairs with custom step settings and asymmetric tolerances.
cat > "$tmp/mixed.cpp" <<'CPP'
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChBodyEasy.h"
#include <array>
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
    bool precondition;
    double Solve(ChSystemDescriptor& d) override {
        int n = d.CountActiveVariables(), m = d.CountActiveConstraints();
        int contacts = scene == 0 ? 0 : (scene == 3 ? 2 : 1);
        if (n != 12 || m != 3 + 3 * contacts)
            throw std::runtime_error("Unexpected dimensions");
        double penalty = scene >= 2 ? .025 : (precondition || MASS_BLOCKS ? .001 : 1e-9);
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
        int id = scene + (MASS_BLOCKS && precondition ? 4 : 0);
        std::cout << id << ',' << n << ',' << m << ',' << contacts << ',' << double(.4f) << ',' << penalty;
        if (MASS_BLOCKS) {
            for (auto* v : d.GetVariables()) {
                if (!v->IsActive())
                    continue;
                if (v->GetDOF() != 6)
                    throw std::runtime_error("Expected two rigid bodies");
                ChMatrixDynamic<> block(6, 6);
                for (int j = 0; j < 6; ++j) {
                    ChVectorDynamic<> unit = ChVectorDynamic<>::Unit(6, j);
                    ChVectorDynamic<> column(6);
                    v->ComputeMassInverseTimesVector(column, unit);
                    block.col(j) = column;
                }
                for (int i = 0; i < 6; ++i)
                    emit(block.row(i).transpose());
            }
        } else {
            emit(inv);
        }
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
        const int policies = STEP_POLICIES ? 3 : 2;
        for (int mode = 0; mode < 2 * policies; ++mode) {
            for (int run = 0; run < 3; ++run) {
                int limit = STEP_POLICIES ? std::array{3, 9, 300}[run] : std::array{1, 6, 250}[run];
                double tol = run == 2 ? 1e-7 : (STEP_POLICIES ? 1e-12 : 0.0);
                ChSolverADMM s;
                s.EnableWarmStart(false);
                s.SetDiagonalPreconditioner(precondition);
                s.SetRhoBilaterals(penalty);
                s.SetAcceleration(mode >= policies ? ChSolverADMM::NESTEROV : ChSolverADMM::BASIC);
                if (STEP_POLICIES) {
                    const auto balanced = std::array{ChSolverADMM::BALANCED_UNSCALED, ChSolverADMM::BALANCED_FAST,
                                                     ChSolverADMM::BALANCED_RANGE};
                    s.SetStepAdjustPolicy(balanced[mode % 3]);
                    s.SetStepAdjustEach(3);
                    s.SetStepAdjustThreshold(1.125);
                    s.SetStepAdjustMaxfactor(2.25);
                } else {
                    s.SetStepAdjustPolicy(mode % 2 ? ChSolverADMM::BALANCED_FAST : ChSolverADMM::NONE);
                }
                s.SetMaxIterations(limit);
                s.SetTolerancePrimal(tol);
                s.SetToleranceDual(STEP_POLICIES ? .2 * tol : tol);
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
                // Use an angular impulse to exercise off-diagonal coupling.
                auto* first = d.GetVariables().front();
                if (!first->IsActive() || first->GetOffset() != 0)
                    throw std::runtime_error("Expected active first body");
                int axis = MASS_BLOCKS ? 3 : 0;
                double impulse = MASS_BLOCKS ? .004 : .125;
                auto before = first->Force()[axis];
                first->Force()[axis] += impulse;
                s.EnableWarmStart(true);
                s.SetMaxIterations(6);
                s.SetTolerancePrimal(STEP_POLICIES ? 1e-12 : 0);
                s.SetToleranceDual(STEP_POLICIES ? 2e-13 : 0);
                s.Solve(d);
                d.FromVariablesToVector(v);
                d.FromConstraintsToVector(l);
                std::cout << ',' << impulse << ',' << 6 << ',' << s.GetErrorPrimal() << ',' << s.GetErrorDual();
                emit(v);
                emit(l);
                first->Force()[axis] = before;
            }
        }
        std::cout << '\n';
        return ChSolverBB::Solve(d);
    }
};

int main() {
    std::cout << std::setprecision(17);
    int count = MASS_BLOCKS ? 8 : (PRECONDITION ? 4 : 3);
    for (int id = 0; id < count; ++id) {
        if (STEP_POLICIES && id % 2 == 0)
            continue;
        int scene = id % 4;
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
        if (MASS_BLOCKS) {
            sphere->SetInertiaXX({.034,.039,.033});
            sphere->SetInertiaXY({.004,-.003,.006});
        }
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
        if (MASS_BLOCKS) {
            partner->SetInertiaXX({.045,.042,.049});
            partner->SetInertiaXY({-.007,.005,.004});
        }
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
        solver->precondition = PRECONDITION || id >= 4;
        sys.SetSolver(solver);
        sys.DoStepDynamics(.005);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DPRECONDITION="$precondition" -DMASS_BLOCKS="$blocks" \
    -DSTEP_POLICIES="$steps" \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/mixed.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/mixed"
"$tmp/mixed" > "$out/cpp.csv"
