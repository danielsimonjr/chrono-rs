#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-krylov.sh BUILD OUT
# ChSolverGMRES, ChSolverBiCGSTAB and ChSolverMINRES (ChIterativeSolverLS)
# on ChSystemDescriptor problems built from ChVariablesGeneric,
# ChVariablesGenericDiagonalMass, ChKRMBlock and ChConstraintTwoGeneric.
# Problems: 0 redundant joint loop, 1 contact stack on a disabled ground,
# 2 KRM blocks, 3 the KRM problem with compliant rows, 4 the KRM problem
# with a zero right-hand side, 5 and 6 nonsymmetric blocks that restart
# BiCGSTAB (5 breaks down again, 6 converges).
# Output, one solve per line: problem, method (0 GMRES, 1 BiCGSTAB,
# 2 MINRES), maximum iterations (-1 is the Chrono default), tolerance
# (-1 is the default), preconditioner, warm start, dimension, iterations,
# error, Solve result, the sensitivity (largest change of the unknowns
# when entry k of the right-hand side [f; -b] moves by 4 (k mod 3 - 1)
# units in the last place), then the unknowns [q; -lambda] after the solve.
# A solve that ends in NaN is written as error and sensitivity -1 with
# zero unknowns; sensitivity -2 marks a perturbed solve that ends in NaN.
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
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChVariablesGenericDiagonalMass.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChKRMBlock.h"
#include "chrono/solver/ChSystemDescriptor.h"
using namespace chrono;

struct Problem {
    std::vector<std::unique_ptr<ChVariables>> vars;
    std::vector<std::unique_ptr<ChKRMBlock>> blocks;
    std::vector<std::unique_ptr<ChConstraintTwoGeneric>> rows;
    ChSystemDescriptor d;
};

double wave(int i, int seed) {
    return ((7 * i + 3 * seed) % 11 - 5) / 8.;
}

ChVariablesGeneric* dense(Problem& p, int n, double mass, int seed) {
    auto v = std::make_unique<ChVariablesGeneric>(n);
    auto& m = v->GetMass();
    m.setZero();
    for (int i = 0; i < n; ++i) {
        m(i, i) = mass * (1 + 0.25 * i);
        if (i + 1 < n)
            m(i, i + 1) = m(i + 1, i) = 0.05 * mass * wave(i, seed);
    }
    for (int i = 0; i < n; ++i) {
        v->State()(i) = 0.1 * wave(i, seed + 1);
        v->Force()(i) = wave(i, seed + 2);
    }
    auto raw = v.get();
    p.vars.push_back(std::move(v));
    return raw;
}

ChVariablesGenericDiagonalMass* diagonal(Problem& p, int n, double mass, int seed) {
    auto v = std::make_unique<ChVariablesGenericDiagonalMass>(n);
    for (int i = 0; i < n; ++i) {
        v->GetMassDiagonal()(i) = mass * (1 + 0.5 * i);
        v->State()(i) = 0.1 * wave(i, seed + 1);
        v->Force()(i) = wave(i, seed + 2);
    }
    auto raw = v.get();
    p.vars.push_back(std::move(v));
    return raw;
}

ChConstraintTwoGeneric* row(Problem& p, ChVariables* a, ChVariables* b, int seed, double bias, double compliance) {
    auto r = std::make_unique<ChConstraintTwoGeneric>(a, b);
    for (unsigned i = 0; i < a->GetDOF(); ++i)
        r->Get_Cq_a()(i) = wave(i, seed);
    for (unsigned i = 0; i < b->GetDOF(); ++i)
        r->Get_Cq_b()(i) = wave(i, seed + 5);
    r->SetRightHandSide(bias);
    r->SetComplianceTerm(compliance);
    r->SetLagrangeMultiplier(0.25 * wave(seed, 3));
    auto raw = r.get();
    p.rows.push_back(std::move(r));
    return raw;
}

void finish(Problem& p) {
    p.d.BeginInsertion();
    for (auto& v : p.vars)
        p.d.InsertVariables(v.get());
    for (auto& b : p.blocks)
        p.d.InsertKRMBlock(b.get());
    for (auto& r : p.rows)
        p.d.InsertConstraint(r.get());
    p.d.EndInsertion();
}

// Planar four-bar loop: 4 bodies with 3 coordinates, 4 pin joints with
// 2 rows each and a fifth joint that repeats the first one.
void loop(Problem& p) {
    std::vector<ChVariablesGeneric*> b;
    for (int i = 0; i < 4; ++i)
        b.push_back(dense(p, 3, 1 + i, i));
    for (int j = 0; j < 4; ++j) {
        auto a = b[j], c = b[(j + 1) % 4];
        for (int k = 0; k < 2; ++k) {
            auto r = row(p, a, c, 2 * j + k, 0.1 * wave(j, k), 0);
            r->Get_Cq_a() << (k == 0), (k == 1), 0.3 * (k ? 1 : -1) * (1 + 0.1 * j);
            r->Get_Cq_b() << -(k == 0), -(k == 1), 0.2 * (k ? -1 : 1) * (1 + 0.2 * j);
        }
    }
    for (int k = 0; k < 2; ++k) {
        auto& first = *p.rows[k];
        auto r = row(p, b[0], b[1], 9 + k, first.GetRightHandSide(), 0);
        r->Get_Cq_a() = first.Get_Cq_a();
        r->Get_Cq_b() = first.Get_Cq_b();
    }
    finish(p);
}

// Three boxes with 6 coordinates on a disabled ground. Two contact points
// per interface, each with a normal and two tangent rows.
void stack(Problem& p) {
    auto ground = diagonal(p, 6, 100, 0);
    ground->SetDisabled(true);
    std::vector<ChVariables*> b{ground};
    for (int i = 0; i < 3; ++i)
        b.push_back(diagonal(p, 6, 2 + i, i + 1));
    for (int i = 0; i < 3; ++i) {
        for (int c = 0; c < 2; ++c) {
            double x = c ? 0.4 : -0.4, y = 0.1 * (i + 1) * (c ? -1 : 1), h = 0.25;
            double n[3][3] = {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
            for (int k = 0; k < 3; ++k) {
                auto r = row(p, b[i], b[i + 1], 6 * i + 3 * c + k, k ? 0 : -0.02 * (i + 1 + c), 0);
                const double* t = n[k];
                // r x t for the lower (above its center) and upper (below) body
                double ra[3] = {x, y, h}, rb[3] = {x, y, -h};
                auto cross = [&](const double* q, int axis) {
                    return axis == 0 ? q[1] * t[2] - q[2] * t[1]
                         : axis == 1 ? q[2] * t[0] - q[0] * t[2]
                                     : q[0] * t[1] - q[1] * t[0];
                };
                for (int a = 0; a < 3; ++a) {
                    r->Get_Cq_a()(a) = -t[a];
                    r->Get_Cq_a()(3 + a) = -cross(ra, a);
                    r->Get_Cq_b()(a) = t[a];
                    r->Get_Cq_b()(3 + a) = cross(rb, a);
                }
                if (k == 0)
                    r->SetMode(ChConstraint::Mode::UNILATERAL);
            }
        }
    }
    finish(p);
}

// A dense body, a diagonal node and a two-coordinate shaft pair joined by
// symmetric KRM blocks and four rows. compliance > 0 makes row 1 and 3 soft.
void mixed(Problem& p, double compliance, bool zero) {
    auto body = dense(p, 6, 3, 0);
    auto node = diagonal(p, 3, 0.5, 1);
    auto shaft = dense(p, 2, 0.2, 2);
    auto symmetric = [&](std::vector<ChVariables*> v, int seed) {
        auto k = std::make_unique<ChKRMBlock>(v);
        auto& m = k->GetMatrix();
        for (int r = 0; r < m.rows(); ++r)
            for (int c = 0; c <= r; ++c)
                m(r, c) = m(c, r) = (r == c ? 2.5 : 0.) + 0.125 * wave(r + c, seed);
        p.blocks.push_back(std::move(k));
    };
    symmetric({node, body}, 1);
    symmetric({shaft, node}, 4);
    row(p, body, node, 0, 0.05, 0);
    row(p, node, shaft, 1, -0.1, compliance);
    row(p, shaft, body, 2, 0.02, 0);
    row(p, body, shaft, 3, 0.0, compliance);
    if (zero) {
        for (auto& v : p.vars)
            v->Force().setZero();
        for (auto& r : p.rows)
            r->SetRightHandSide(0);
    }
    finish(p);
}

// One nonsymmetric 3-coordinate block. Unpreconditioned BiCGSTAB makes the
// residual orthogonal to r0 after one iteration, which restarts it.
// Problem 5 breaks down again after the restart, problem 6 converges.
void orthogonal(Problem& p, bool converging) {
    auto v = dense(p, 3, 1, 0);
    if (converging) {
        v->GetMass() << -2, -2, -2, -2, 1, -2, -2, 2, 2;
        v->Force() << 0, 0, -1;
    } else {
        v->GetMass() << -2, -2, -2, 0, -1, 0, 0, 2, -1;
        v->Force() << 1, -1, 1;
    }
    finish(p);
}

void build(Problem& p, int id) {
    switch (id) {
        case 0: loop(p); break;
        case 1: stack(p); break;
        case 2: mixed(p, 0, false); break;
        case 3: mixed(p, 1e-3, false); break;
        case 4: mixed(p, 0, true); break;
        default: orthogonal(p, id == 6); break;
    }
}

// Solve problem `id` and return the unknowns. With `perturb`, entry k of
// the right-hand side [f; -b] moves by 4 (k mod 3 - 1) units in the last place.
ChVectorDynamic<> solve(int id, int method, int iterations, double tolerance, bool precond, bool warm, bool perturb,
                        ChIterativeSolverLS*& out, std::unique_ptr<ChIterativeSolverLS>& keep, double& solved) {
    auto p = std::make_unique<Problem>();
    build(*p, id);
    if (perturb) {
        const double eps = std::numeric_limits<double>::epsilon();
        int k = 0;
        auto factor = [&]() { return 1 + 4 * eps * ((k++ % 3) - 1); };
        for (auto& v : p->vars)
            if (v->IsActive())
                for (unsigned i = 0; i < v->GetDOF(); ++i)
                    v->Force()(i) *= factor();
        for (auto& r : p->rows)
            if (r->IsActive())
                r->SetRightHandSide(r->GetRightHandSide() * factor());
    }
    std::unique_ptr<ChIterativeSolverLS> s;
    if (method == 0) s = std::make_unique<ChSolverGMRES>();
    else if (method == 1) s = std::make_unique<ChSolverBiCGSTAB>();
    else s = std::make_unique<ChSolverMINRES>();
    if (iterations > 0) s->SetMaxIterations(iterations);
    if (tolerance > 0) s->SetTolerance(tolerance);
    s->EnableDiagonalPreconditioner(precond);
    s->EnableWarmStart(warm);
    s->Setup(p->d, true);
    ChVectorDynamic<> before, x;
    p->d.FromUnknownsToVector(before);
    try {
        solved = s->Solve(p->d);
        p->d.FromUnknownsToVector(x);
    } catch (const std::runtime_error&) {
        // Keep the historical breakdown marker only when no unknown was scattered.
        p->d.FromUnknownsToVector(x);
        if (std::isfinite(s->GetError()) || x != before)
            throw;
        solved = 0;
    }
    if (!x.allFinite())
        throw std::runtime_error("nonfinite unknowns scattered");
    out = s.get();
    keep = std::move(s);
    return x;
}

void run(int id, int method, int iterations, double tolerance, bool precond, bool warm) {
    ChIterativeSolverLS* s = nullptr;
    std::unique_ptr<ChIterativeSolverLS> keep, keep2;
    ChIterativeSolverLS* s2 = nullptr;
    // Solve result: the value Solve returns, 1 for Eigen Success.
    double result = 0, ignored = 0;
    auto x = solve(id, method, iterations, tolerance, precond, warm, false, s, keep, result);
    auto y = solve(id, method, iterations, tolerance, precond, warm, true, s2, keep2, ignored);
    // A non-finite solve is written as error -1 with zero unknowns.
    bool finite = std::isfinite(s->GetError());
    // -2: the perturbed solve breaks down while this one does not.
    double sensitivity = std::isfinite(s2->GetError()) ? 0 : -2;
    for (int i = 0; i < x.size(); ++i) {
        if (finite && sensitivity >= 0)
            sensitivity = std::max(sensitivity, std::abs(x(i) - y(i)));
    }
    std::cout << id << ',' << method << ',' << iterations << ',' << tolerance << ',' << precond << ',' << warm << ','
              << x.size() << ',' << s->GetIterations() << ',' << (finite ? s->GetError() : -1.) << ',' << result
              << ',' << (finite ? sensitivity : -1.);
    for (int i = 0; i < x.size(); ++i)
        std::cout << ',' << (finite ? x(i) : 0.);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 7; ++id)
        for (int method = 0; method < 3; ++method)
            for (bool precond : {false, true})
                for (bool warm : {false, true}) {
                    for (int it : {1, 5, 50, 500, -1})
                        run(id, method, it, -1, precond, warm);
                    run(id, method, 500, 1e-8, precond, warm);
                }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/solver-krylov.csv"
