#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-constraint-rows.sh BUILD OUT
# ChConstraint over N variable blocks: ChConstraintNgeneric, TwoGeneric,
# ThreeGeneric, TwoBodies, ThreeBBShaft, TwoGenericBoxed, TwoTuples with the
# ChConstraintTuple_1vars, _2vars and _3vars templates, ContactNormal,
# ContactTangential, RollingNormal and RollingTangential.
# A pool of 7 variable blocks: 0 ChVariablesGeneric(3) with a dense mass,
# 1 and 2 ChVariablesBodyOwnMass, 3 ChVariablesShaft, 4 ChVariablesNode,
# 5 ChVariablesGenericDiagonalMass(2), 6 a disabled ChVariablesBodyOwnMass.
# Offsets 0, 3, 9, 15, 16, 19, 21; global vectors have 27 entries.
# Lines, by their first field:
#  0: the inverse mass of block 0, row-major (9 values).
#  1: row c, class, g_i after UpdateAuxiliary, ComputeJacobianTimesState,
#     ComputeResidual, AddJacobianTimesVectorInto(0.25, x), the Eq of every
#     side, AddJacobianTransposedTimesScalarInto(r, -1.3) (27), the pool
#     state after IncrementState(0.4) (27), then the entries of
#     PasteJacobianInto(M, 2, 3) and PasteJacobianTransposedInto(M', 3, 2)
#     as a count and (row, column, value) triples in row-major order.
#     Cq of side p, entry j: cos(1.3 c + 0.7 p + 0.31 j); state s_i =
#     0.1 ((7 i) mod 11) - 0.45; x_i = 0.02 i - 0.2; r_i = 0.01 i;
#     b_i = 0.05 c - 0.1; l_i = 0.3 - 0.11 c; cfm_i = 1e-3 (c + 1) for odd c.
#  2: row c, mode, l in, l after Project, Violation(-0.2), Violation(0.3).
#  3: ContactNormal Project: friction, cohesion, l_n, l_u, l_v, then the
#     three projected multipliers.
#  4: RollingNormal Project: rolling, spinning, f_n, t_n, t_u, t_v, then the
#     four projected multipliers (normal, spin, u, v).
#  5: default-constructed class: class, mode, valid, active, IsLinear,
#     then for the boxed class GetBoxedMin and GetBoxedMax.
#  6: row c: operator== of a copy made with operator=, and the flags of the
#     copy (valid, disabled, redundant, broken, active, mode).
# Archives of the archived classes go to OUT/solver-constraint-rows-<class>.json.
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
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/solver/ChConstraintNgeneric.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChConstraintThreeGeneric.h"
#include "chrono/solver/ChConstraintTwoBodies.h"
#include "chrono/solver/ChConstraintThreeBBShaft.h"
#include "chrono/solver/ChConstraintTwoGenericBoxed.h"
#include "chrono/solver/ChConstraintTwoTuples.h"
#include "chrono/solver/ChConstraintTuple.h"
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintContactTangential.h"
#include "chrono/solver/ChConstraintRollingNormal.h"
#include "chrono/solver/ChConstraintRollingTangential.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChVariablesGenericDiagonalMass.h"
#include "chrono/solver/ChVariablesBodyOwnMass.h"
#include "chrono/solver/ChVariablesNode.h"
#include "chrono/solver/ChVariablesShaft.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;

const int N = 27;
std::vector<ChVariables*> pool;

struct Side {
    std::function<ChRowVectorRef()> cq;
    std::function<ChVectorRef()> eq;
};
struct Row {
    ChConstraint* c;
    int cls;
    std::vector<Side> sides;
};

void reset_states() {
    for (auto* v : pool)
        for (unsigned j = 0; j < v->GetDOF(); j++) {
            int i = v->GetOffset() + j;
            v->State()(j) = 0.1 * ((7 * i) % 11) - 0.45;
        }
}

void dump(ChSparseMatrix& m) {
    m.makeCompressed();
    std::cout << "," << m.nonZeros();
    for (int k = 0; k < m.outerSize(); ++k)
        for (ChSparseMatrix::InnerIterator it(m, k); it; ++it)
            std::cout << "," << it.row() << "," << it.col() << "," << it.value();
}

template <class T>
void archive(int cls, T& c) {
    std::ofstream out(std::string(getenv("OUTDIR")) + "/solver-constraint-rows-" + std::to_string(cls) + ".json");
    ChArchiveOutJSON a(out);
    a << CHNVP(c, "constraint");
}

void run(Row& r, int c) {
    ChConstraint* k = r.c;
    for (size_t p = 0; p < r.sides.size(); p++) {
        auto cq = r.sides[p].cq();
        for (int j = 0; j < cq.size(); j++)
            cq(j) = std::cos(1.3 * c + 0.7 * p + 0.31 * j);
    }
    k->SetRightHandSide(0.05 * c - 0.1);
    k->SetLagrangeMultiplier(0.3 - 0.11 * c);
    if (c % 2)
        k->SetComplianceTerm(1e-3 * (c + 1));
    reset_states();
    k->UpdateAuxiliary();
    std::cout << 1 << "," << c << "," << r.cls << "," << k->GetSchurComplement();
    std::cout << "," << k->ComputeJacobianTimesState();
    std::cout << "," << k->ComputeResidual();
    ChVectorDynamic<> x(N), res(N);
    for (int i = 0; i < N; i++) {
        x(i) = 0.02 * i - 0.2;
        res(i) = 0.01 * i;
    }
    double acc = 0.25;
    k->AddJacobianTimesVectorInto(acc, x);
    std::cout << "," << acc;
    for (auto& s : r.sides) {
        auto eq = s.eq();
        for (int j = 0; j < eq.size(); j++)
            std::cout << "," << eq(j);
    }
    k->AddJacobianTransposedTimesScalarInto(res, -1.3);
    for (int i = 0; i < N; i++)
        std::cout << "," << res(i);
    k->IncrementState(0.4);
    for (auto* v : pool)
        for (unsigned j = 0; j < v->GetDOF(); j++)
            std::cout << "," << v->State()(j);
    ChSparseMatrix m(8, 32), mt(32, 8);
    k->PasteJacobianInto(m, 2, 3);
    k->PasteJacobianTransposedInto(mt, 3, 2);
    dump(m);
    dump(mt);
    std::cout << "\n";
    for (auto mode : {ChConstraint::Mode::LOCK, ChConstraint::Mode::UNILATERAL, ChConstraint::Mode::FRICTION, ChConstraint::Mode::FREE}) {
        for (double l : {-0.5, 0.1, 0.7}) {
            k->SetMode(mode);
            k->SetLagrangeMultiplier(l);
            k->Project();
            std::cout << 2 << "," << c << "," << int(mode) << "," << l << "," << k->GetLagrangeMultiplier() << ","
                      << k->Violation(-0.2) << "," << k->Violation(0.3) << "\n";
        }
    }
    k->SetMode(ChConstraint::Mode::UNILATERAL);
    k->SetRedundant(c % 3 == 0);
    k->SetBroken(c % 4 == 1);
    k->SetDisabled(c % 5 == 2);
}

int main(int argc, char** argv) {
    setenv("OUTDIR", argv[1], 1);
    std::cout << std::setprecision(17);
    auto* g = new ChVariablesGeneric(3);
    g->GetMass() << 4, 1, 0.5, 1, 3, 0.2, 0.5, 0.2, 2;
    g->GetInvMass() = g->GetMass().inverse();
    auto* b1 = new ChVariablesBodyOwnMass();
    b1->SetBodyMass(2.5);
    ChMatrix33<> j1;
    j1 << 0.3, 0.01, 0.02, 0.01, 0.4, 0.03, 0.02, 0.03, 0.5;
    b1->SetBodyInertia(j1);
    auto* b2 = new ChVariablesBodyOwnMass();
    b2->SetBodyMass(1.5);
    ChMatrix33<> j2;
    j2 << 0.2, -0.02, 0, -0.02, 0.25, 0.01, 0, 0.01, 0.3;
    b2->SetBodyInertia(j2);
    auto* sh = new ChVariablesShaft();
    sh->SetInertia(0.8);
    auto* nd = new ChVariablesNode();
    nd->SetNodeMass(3);
    auto* dg = new ChVariablesGenericDiagonalMass(2);
    dg->GetMassDiagonal() << 1.5, 0.7;
    auto* b6 = new ChVariablesBodyOwnMass();
    b6->SetBodyMass(4);
    b6->SetDisabled(true);
    pool = {g, b1, b2, sh, nd, dg, b6};
    unsigned off = 0;
    for (auto* v : pool) {
        v->SetOffset(off);
        off += v->GetDOF();
    }
    std::cout << 0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            std::cout << "," << g->GetInvMass()(i, j);
    std::cout << "\n";

    std::vector<Row> rows;
    {
        auto* k = new ChConstraintNgeneric();
        k->SetVariables({g, b1, sh, nd, dg, b6});
        Row r{k, 0, {}};
        for (size_t n = 0; n < 6; n++)
            r.sides.push_back({[k, n]() { return k->Get_Cq_N(n); }, [k, n]() { return k->Get_Eq_N(n); }});
        rows.push_back(r);
    }
    auto two = [&](ChConstraintTwo* k, int cls) {
        rows.push_back({k, cls, {{[k]() { return k->Get_Cq_a(); }, [k]() { return k->Get_Eq_a(); }}, {[k]() { return k->Get_Cq_b(); }, [k]() { return k->Get_Eq_b(); }}}});
    };
    auto three = [&](ChConstraintThree* k, int cls) {
        rows.push_back({k, cls,
                        {{[k]() { return k->Get_Cq_a(); }, [k]() { return k->Get_Eq_a(); }},
                         {[k]() { return k->Get_Cq_b(); }, [k]() { return k->Get_Eq_b(); }},
                         {[k]() { return k->Get_Cq_c(); }, [k]() { return k->Get_Eq_c(); }}}});
    };
    two(new ChConstraintTwoGeneric(g, dg), 1);
    three(new ChConstraintThreeGeneric(b1, sh, nd), 2);
    two(new ChConstraintTwoBodies(b1, b6), 3);
    three(new ChConstraintThreeBBShaft(b1, b2, sh), 4);
    {
        auto* k = new ChConstraintTwoGenericBoxed(nd, dg);
        k->SetBoxedMinMax(-0.3, 0.2);
        two(k, 5);
    }
    // Tuple rows: a with 1, 2 or 3 blocks; b likewise.
    {
        auto* k = new ChConstraintTwoTuples();
        auto* a = new ChConstraintTuple_1vars<6>(b2);
        auto* b = new ChConstraintTuple_2vars<3, 1>(nd, sh);
        k->SetTuples(a, b);
        rows.push_back({k, 6, {{[a]() { return a->Cq1(); }, [a]() { return a->Eq1(); }}, {[b]() { return b->Cq1(); }, [b]() { return b->Eq1(); }}, {[b]() { return b->Cq2(); }, [b]() { return b->Eq2(); }}}});
    }
    {
        auto* k = new ChConstraintContactNormal();
        auto* a = new ChConstraintTuple_1vars<6>(b1);
        auto* b = new ChConstraintTuple_3vars<3, 3, 2>(g, nd, dg);
        k->SetTuples(a, b);
        rows.push_back({k, 7, {{[a]() { return a->Cq1(); }, [a]() { return a->Eq1(); }}, {[b]() { return b->Cq1(); }, [b]() { return b->Eq1(); }}, {[b]() { return b->Cq2(); }, [b]() { return b->Eq2(); }}, {[b]() { return b->Cq3(); }, [b]() { return b->Eq3(); }}}});
    }
    {
        auto* k = new ChConstraintContactTangential();
        auto* a = new ChConstraintTuple_2vars<6, 6>(b1, b2);
        auto* b = new ChConstraintTuple_1vars<1>(sh);
        k->SetTuples(a, b);
        rows.push_back({k, 8, {{[a]() { return a->Cq1(); }, [a]() { return a->Eq1(); }}, {[a]() { return a->Cq2(); }, [a]() { return a->Eq2(); }}, {[b]() { return b->Cq1(); }, [b]() { return b->Eq1(); }}}});
    }
    {
        auto* k = new ChConstraintRollingNormal();
        auto* a = new ChConstraintTuple_1vars<3>(g);
        auto* b = new ChConstraintTuple_1vars<6>(b6);
        k->SetTuples(a, b);
        rows.push_back({k, 9, {{[a]() { return a->Cq1(); }, [a]() { return a->Eq1(); }}, {[b]() { return b->Cq1(); }, [b]() { return b->Eq1(); }}}});
    }
    {
        auto* k = new ChConstraintRollingTangential();
        auto* a = new ChConstraintTuple_3vars<6, 1, 2>(b2, sh, dg);
        auto* b = new ChConstraintTuple_1vars<3>(nd);
        k->SetTuples(a, b);
        rows.push_back({k, 10, {{[a]() { return a->Cq1(); }, [a]() { return a->Eq1(); }}, {[a]() { return a->Cq2(); }, [a]() { return a->Eq2(); }}, {[a]() { return a->Cq3(); }, [a]() { return a->Eq3(); }}, {[b]() { return b->Cq1(); }, [b]() { return b->Eq1(); }}}});
    }
    for (size_t c = 0; c < rows.size(); c++)
        run(rows[c], int(c));

    // Contact cone projection.
    for (auto in : std::vector<std::vector<double>>{{0.5, 0, 1, 0.1, 0.2},   {0.5, 0, 1, 0.6, 0.8},  {0.5, 0, -1, 0.1, 0.1},
                                                   {0.5, 0, -1, 3, 4},       {0, 0, 2, 1, 1},        {0, 0, -2, 1, 1},
                                                   {0.3, 0.2, -0.1, 0.5, 0}, {0.4, 0, 1e-15, 1, 1},  {0.25, 0.1, 0.6, -0.4, 0.3}}) {
        ChConstraintContactNormal n;
        ChConstraintContactTangential u, v;
        n.SetFrictionCoefficient(in[0]);
        n.SetCohesion(in[1]);
        n.SetLagrangeMultiplier(in[2]);
        u.SetLagrangeMultiplier(in[3]);
        v.SetLagrangeMultiplier(in[4]);
        n.SetTangentialConstraintU(&u);
        n.SetTangentialConstraintV(&v);
        n.Project();
        std::cout << 3;
        for (double z : in)
            std::cout << "," << z;
        std::cout << "," << n.GetLagrangeMultiplier() << "," << u.GetLagrangeMultiplier() << "," << v.GetLagrangeMultiplier() << "\n";
    }
    // Rolling and spinning cone projection.
    for (auto in : std::vector<std::vector<double>>{{0.1, 0.05, 1, 0.01, 0.02, 0.03},  {0.1, 0.05, 1, 0.2, 0.3, 0.4},
                                                   {0.1, 0.05, -1, 0.2, 0.3, 0.4},   {0, 0, 1, 0.2, 0.3, 0.4},
                                                   {0, 0, -1, 0.2, 0.3, 0.4},        {0.2, 0, 2, -0.1, 0.9, -0.5},
                                                   {0, 0.3, 2, -0.9, 0.1, 0.1},      {0.15, 0.25, 0.5, -0.4, 0.2, -0.3},
                                                   {0.1, 0.1, 5e-15, 0.1, 0.1, 0.1}, {0.1, 0.1, -3, 0.01, 0.01, 0.01}}) {
        ChConstraintRollingNormal s;
        ChConstraintRollingTangential u, v;
        ChConstraintContactNormal n;
        s.SetRollingFrictionCoefficient(float(in[0]));
        s.SetSpinningFrictionCoefficient(float(in[1]));
        n.SetLagrangeMultiplier(in[2]);
        s.SetLagrangeMultiplier(in[3]);
        u.SetLagrangeMultiplier(in[4]);
        v.SetLagrangeMultiplier(in[5]);
        s.SetRollingConstraintU(&u);
        s.SetRollingConstraintV(&v);
        s.SetNormalConstraint(&n);
        s.Project();
        std::cout << 4;
        for (double z : in)
            std::cout << "," << z;
        std::cout << "," << n.GetLagrangeMultiplier() << "," << s.GetLagrangeMultiplier() << "," << u.GetLagrangeMultiplier() << ","
                  << v.GetLagrangeMultiplier() << "\n";
    }
    // Defaults.
    auto defaults = [](int cls, ChConstraint& k) {
        std::cout << 5 << "," << cls << "," << int(k.GetMode()) << "," << k.IsValid() << "," << k.IsActive() << "," << k.IsLinear();
    };
    {
        ChConstraintNgeneric k0; defaults(0, k0); std::cout << "\n";
        ChConstraintTwoGeneric k1; defaults(1, k1); std::cout << "\n";
        ChConstraintThreeGeneric k2; defaults(2, k2); std::cout << "\n";
        ChConstraintTwoBodies k3; defaults(3, k3); std::cout << "\n";
        ChConstraintThreeBBShaft k4; defaults(4, k4); std::cout << "\n";
        ChConstraintTwoGenericBoxed k5; defaults(5, k5); std::cout << "," << k5.GetBoxedMin() << "," << k5.GetBoxedMax() << "\n";
        ChConstraintTwoTuples k6; defaults(6, k6); std::cout << "\n";
        ChConstraintContactNormal k7; defaults(7, k7); std::cout << "\n";
        ChConstraintContactTangential k8; defaults(8, k8); std::cout << "\n";
        ChConstraintRollingNormal k9; defaults(9, k9); std::cout << "\n";
        ChConstraintRollingTangential k10; defaults(10, k10); std::cout << "\n";
    }
    // Assignment keeps the flags of the source, the active flag included.
    {
        auto flags = [](int c, ChConstraint& a, ChConstraint& b) {
            std::cout << 6 << "," << c << "," << (a == b) << "," << b.IsValid() << "," << b.IsDisabled() << "," << b.IsRedundant() << ","
                      << b.IsBroken() << "," << b.IsActive() << "," << int(b.GetMode()) << "\n";
        };
        ChConstraintNgeneric n0; n0 = *static_cast<ChConstraintNgeneric*>(rows[0].c); flags(0, *rows[0].c, n0);
        ChConstraintTwoGeneric n1; n1 = *static_cast<ChConstraintTwoGeneric*>(rows[1].c); flags(1, *rows[1].c, n1);
        ChConstraintThreeGeneric n2; n2 = *static_cast<ChConstraintThreeGeneric*>(rows[2].c); flags(2, *rows[2].c, n2);
        ChConstraintTwoBodies n3; n3 = *static_cast<ChConstraintTwoBodies*>(rows[3].c); flags(3, *rows[3].c, n3);
        ChConstraintThreeBBShaft n4; n4 = *static_cast<ChConstraintThreeBBShaft*>(rows[4].c); flags(4, *rows[4].c, n4);
        ChConstraintTwoGenericBoxed n5; n5 = *static_cast<ChConstraintTwoGenericBoxed*>(rows[5].c); flags(5, *rows[5].c, n5);
    }
    archive(0, *static_cast<ChConstraintNgeneric*>(rows[0].c));
    archive(1, *static_cast<ChConstraintTwoGeneric*>(rows[1].c));
    archive(2, *static_cast<ChConstraintThreeGeneric*>(rows[2].c));
    archive(3, *static_cast<ChConstraintTwoBodies*>(rows[3].c));
    archive(4, *static_cast<ChConstraintThreeBBShaft*>(rows[4].c));
    archive(5, *static_cast<ChConstraintTwoGenericBoxed*>(rows[5].c));
    archive(6, *static_cast<ChConstraintTwoTuples*>(rows[6].c));
    archive(7, *static_cast<ChConstraintContactNormal*>(rows[7].c));
    archive(8, *static_cast<ChConstraintContactTangential*>(rows[8].c));
    archive(9, *static_cast<ChConstraintRollingNormal*>(rows[9].c));
    archive(10, *static_cast<ChConstraintRollingTangential*>(rows[10].c));
    std::cout.flush();
    std::_Exit(0);  // the tuple rows own their tuples; no teardown is needed for the output
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" "$out" > "$out/solver-constraint-rows.csv"
sed -i 's/[[:blank:]]*$//' "$out"/solver-constraint-rows-*.json
