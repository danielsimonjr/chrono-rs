#!/usr/bin/env bash
# Usage: bash solver-stack.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/stack.cpp" <<'CPP'
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include <algorithm>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
CPP
# Use the actual demo builders, omitting textures and text output.
sed -n '/^std::vector<.*mspheres;/,/^int main(/{ /^int main(/!p; }' \
    "$root/src/demos/mbs/demo_MBS_convergence.cpp" |
    sed '/SetTexture/d; /std::cout/,/;/d' >> "$tmp/stack.cpp"
cat >> "$tmp/stack.cpp" <<'CPP'
void emit(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        std::cout << ',' << v[i];
}
class Stack : public ChSolverBB {
    int step = 0;
  public:
    double Solve(ChSystemDescriptor& d) override {
        if (++step == 1 || step == 4) {
            const int n = d.CountActiveVariables(), m = d.CountActiveConstraints();
            if (n != 96 || m != 45)
                throw std::runtime_error("expected 15 contacts and 16 moving spheres");
            ChSparseMatrix J(m, n);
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
            std::cout << step << ',' << n << ',' << m << ',' << double(.4f);
            emit(inv);
            emit(free);
            for (int i = 0; i < m; ++i) {
                auto* c = d.GetConstraints().at(i);
                if (c->GetMode() != ChConstraint::Mode::FRICTION || !c->IsActive())
                    throw std::runtime_error("unexpected constraint");
                // Keep full six-component blocks for Eigen's rigid dot products.
                std::vector<bool> active(n / 6);
                for (int j = 0; j < n; ++j)
                    if (J.coeff(i,j) != 0)
                        active[j / 6] = true;
                int count = 6 * std::count(active.begin(), active.end(), true);
                std::cout << ',' << c->GetRightHandSide() << ',' << c->GetComplianceTerm() << ',' << count;
                for (int j = 0; j < n; ++j)
                    if (active[j / 6])
                        std::cout << ',' << j << ',' << J.coeff(i,j);
            }
            // Cold solves on exactly the same assembled descriptor. Method 0
            // APGD, 1 BB with the default preconditioner, 2 BB without it.
            for (int method : {0, 1, 2}) {
                ChSolverAPGD apgd;
                ChSolverBB bb;
                if (method == 2)
                    bb.EnableDiagonalPreconditioner(false);
                ChIterativeSolverVI& s = method ? static_cast<ChIterativeSolverVI&>(bb)
                                                : static_cast<ChIterativeSolverVI&>(apgd);
                s.EnableWarmStart(false);
                for (auto [limit, tol] : {std::pair<int,double>{1,0}, {120,0}, {120,1e-6}, {120,.02}}) {
                    s.SetMaxIterations(limit);
                    s.SetTolerance(tol);
                    s.Solve(d);
                    ChVectorDynamic<> v, l;
                    d.FromVariablesToVector(v);
                    d.FromConstraintsToVector(l);
                    auto residual = s.GetError();
                    std::cout << ',' << method << ',' << limit << ',' << tol << ',' << s.GetIterations()
                              << ',' << residual << ',' << (method ? residual/std::max(1e-10,b.norm()) : residual);
                    emit(v);
                    emit(l);
                }
            }
            std::cout << '\n';
        }
        return ChSolverBB::Solve(d);
    }
};
int main() {
    ChSystemNSC sys;
    sys.SetGravityY();
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1,1,1);
    create_items(sys);
    auto solver = std::make_shared<Stack>();
    sys.SetSolver(solver);
    solver->SetTolerance(1e-6);
    solver->SetMaxIterations(120);
    sys.SetMaxPenetrationRecoverySpeed(1e6);
    std::cout << std::setprecision(17);
    for (int step = 0; step < 4; ++step) {
        align_spheres();
        sys.DoStepDynamics(.005);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/stack.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/stack"
"$tmp/stack" > "$out/cpp.csv"
