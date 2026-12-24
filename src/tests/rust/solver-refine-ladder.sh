#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-refine-ladder.sh BUILD OUT
# A spatial ladder of four-bar cells with parallel revolute axes, the
# singular joint set of rust/src/solver/refine.rs, solved by ChSolverSparseQR,
# ChSolverSparseLU and ChSolverMINRES on a ChSystemDescriptor of
# ChVariablesGeneric bodies and ChConstraintTwoGeneric rows. Cell c has a
# left post (mass 1) at (0, c + 1/2, 0), a right post (mass 1) at
# (2, c + 1/2, 0) and a rung (mass `ratio`) at (1, c + 1, 0); the rung below
# cell 0 is the ground, a disabled variable. Each body has the mass matrix
# diag(m, m, m, m/12, m/12, m/6). Each revolute about z gives 5 rows: the
# 3 velocity components of the pin point and the x and y angular velocities,
# post minus body above (or ground minus post). The free velocity of
# coordinate i (in insertion order of the moving bodies) is sin(1.7 i), the
# force is M times it and every right-hand side is zero.
# Output, one line per case and solver: cells, ratio, solver (0 SparseQR,
# 1 SparseLU, 2 MINRES), rows, the setup result, the largest |Cq q + b|,
# then the coordinates q after the solve (zeros when the solve fails).
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSystemDescriptor.h"
using namespace chrono;

struct Ladder {
    std::vector<std::unique_ptr<ChVariablesGeneric>> bodies;  // ground first
    std::vector<std::array<double, 3>> centers;
    std::vector<std::unique_ptr<ChConstraintTwoGeneric>> rows;
    ChSystemDescriptor d;
};

void body(Ladder& l, double m, std::array<double, 3> x, int& coordinate) {
    auto v = std::make_unique<ChVariablesGeneric>(6);
    v->GetMass().setZero();
    double diag[6] = {m, m, m, m / 12, m / 12, m / 6};
    for (int i = 0; i < 6; ++i) {
        v->GetMass()(i, i) = diag[i];
        v->GetInvMass()(i, i) = 1 / diag[i];
        double free = std::sin(1.7 * coordinate++);
        v->Force()(i) = diag[i] * free;
        v->State()(i) = 0;
    }
    l.bodies.push_back(std::move(v));
    l.centers.push_back(x);
}

// Revolute about z between bodies a (sign +1) and b (sign -1) at point p.
void pin(Ladder& l, int a, int b, std::array<double, 3> p) {
    for (int k = 0; k < 5; ++k) {
        auto r = std::make_unique<ChConstraintTwoGeneric>(l.bodies[a].get(), l.bodies[b].get());
        int ids[2] = {a, b};
        for (int s = 0; s < 2; ++s) {
            ChRowVectorRef cq = s ? r->Get_Cq_b() : r->Get_Cq_a();
            cq.setZero();
            double sign = s ? -1 : 1;
            auto& x = l.centers[ids[s]];
            double q[3] = {p[0] - x[0], p[1] - x[1], p[2] - x[2]};
            if (k < 3) {
                cq(k) = sign;
                double w[3][3] = {{0, q[2], -q[1]}, {-q[2], 0, q[0]}, {q[1], -q[0], 0}};
                for (int j = 0; j < 3; ++j)
                    cq(3 + j) = sign * w[k][j];
            } else {
                cq(k) = sign;
            }
        }
        r->SetRightHandSide(0);
        l.rows.push_back(std::move(r));
    }
}

void build(Ladder& l, int cells, double ratio) {
    int coordinate = 0;
    auto ground = std::make_unique<ChVariablesGeneric>(6);
    ground->SetDisabled(true);
    l.bodies.push_back(std::move(ground));
    l.centers.push_back({1, 0, 0});
    for (int c = 0; c < cells; ++c) {
        body(l, 1, {0, c + 0.5, 0}, coordinate);
        body(l, 1, {2, c + 0.5, 0}, coordinate);
        body(l, ratio, {1, c + 1.0, 0}, coordinate);
    }
    for (int c = 0; c < cells; ++c) {
        int below = c == 0 ? 0 : 3 * c;
        int left = 3 * c + 1, right = 3 * c + 2, rung = 3 * c + 3;
        pin(l, below, left, {0, double(c), 0});
        pin(l, below, right, {2, double(c), 0});
        pin(l, left, rung, {0, c + 1.0, 0});
        pin(l, right, rung, {2, c + 1.0, 0});
    }
    l.d.BeginInsertion();
    for (auto& v : l.bodies)
        l.d.InsertVariables(v.get());
    for (auto& r : l.rows)
        l.d.InsertConstraint(r.get());
    l.d.EndInsertion();
}

int main() {
    std::cout << std::setprecision(17);
    for (auto [cells, ratio] : std::vector<std::pair<int, double>>{{3, 1e5}, {1, 1e8}, {8, 1e4}, {3, 1}}) {
        for (int method = 0; method < 3; ++method) {
            Ladder l;
            build(l, cells, ratio);
            std::unique_ptr<ChSolver> solver;
            if (method == 0)
                solver = std::make_unique<ChSolverSparseQR>();
            else if (method == 1)
                solver = std::make_unique<ChSolverSparseLU>();
            else {
                auto minres = std::make_unique<ChSolverMINRES>();
                minres->SetMaxIterations(4000);
                minres->SetTolerance(1e-14);
                solver = std::move(minres);
            }
            solver->SetVerbose(false);
            std::cerr.setstate(std::ios_base::failbit);
            std::cout.setstate(std::ios_base::failbit);
            bool ok = solver->Setup(l.d, true);
            if (ok)
                solver->Solve(l.d);
            std::cout.clear();
            std::cerr.clear();
            double residual = 0;
            bool finite = true;
            for (size_t b = 1; b < l.bodies.size(); ++b)
                for (int i = 0; i < 6; ++i)
                    finite = finite && std::isfinite(l.bodies[b]->State()(i));
            if (ok && finite) {
                for (auto& r : l.rows)
                    residual = std::max(residual, std::abs(r->ComputeJacobianTimesState() + r->GetRightHandSide()));
            } else {
                residual = -1;
            }
            std::cout << cells << "," << ratio << "," << method << "," << l.rows.size() << "," << ok << "," << residual;
            for (size_t b = 1; b < l.bodies.size(); ++b)
                for (int i = 0; i < 6; ++i)
                    std::cout << "," << (ok && finite ? l.bodies[b]->State()(i) : 0.0);
            std::cout << "\n";
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/solver-refine-ladder.csv"
