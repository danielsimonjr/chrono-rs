#!/usr/bin/env bash
# Usage: bash src/tests/rust/load-hooks.sh BUILD OUT (shared Chrono_core)
# The hooks of ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia and ChLoadContainer, and the ChLoadable side of
# ChBody, at one state of a ChSystemNSC with two free bodies (offsets 0 and 6) and a fixed one. SI units.
# Loads:
#   0 ChLoadBodyInertia on body 0: offset (0.05, -0.1, 0.2) m, mass 0.7 kg, inertia xx (0.02, 0.03, 0.04) and
#     xy (0.002, -0.001, 0.003) kg m^2, analytic K, R and M.
#   1 ChLoadBodyInertia on the fixed body 2: Q stays zero and the residuals skip the inactive block.
#   2 ChLoadCustom on body 1, stiff, finite-difference Jacobians: Q = -k d - k3 |d|^2 d - c v on the center
#     (d = x - x0) and -kr q_v - cr w on the rotation (q_v the vector part of the quaternion, w local).
#   3 ChLoadCustomMultiple on bodies 0 and 1, stiff: a spring-damper between the centers, f = -k (xA - xB - l)
#     - c (vA - vB) with l = (0.2, 0, 0), on A and -f on B, no torques.
# Rows (headerless, 17 significant digits): 0, load, hook, values. Hooks: 0 position and velocity coordinates, field
# coordinates, stiff; 1 Q at the state (ComputeQ); 2 K, 3 R, 4 M (row-major, after ComputeJacobian); 5 the residual
# R += 0.7 Q in a vector of 12; 6 R += 0.3 M w with w = (0.1 i - 0.4) for i = 0..11; 7 Md += 0.5 diag(M) and the
# error; 8 the KRM block for factors 0.9, -0.4, 1.3; 9 LoadStateIncrement with dw = (0.01 (i + 1) (-1)^i);
# 10 Q as ComputeJacobian leaves it; 11 the state x; 12 the state w. Load 9 is the ChLoadContainer of loads 0 to 3:
# hooks 5, 6 and 7 after ComputeQ of each load. Load 10 + b is the ChLoadable of body b: position and velocity
# coordinates, field coordinates, sub-blocks, offset and size of block 0, active, density.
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
cat > "$tmp/hooks.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
using namespace chrono;
using V = ChVector3d;

class Spring : public ChLoadCustom {
  public:
    Spring(std::shared_ptr<ChBody> b) : ChLoadCustom(b) {}
    virtual Spring* Clone() const override { return new Spring(*this); }
    virtual void ComputeQ(ChState* x, ChStateDelta* w) override {
        const V d = V(x->segment(0, 3)) - V(0.3, -0.1, 0.05);
        const V v(w->segment(0, 3)), om(w->segment(3, 3));
        const V f = -40.0 * d - 900.0 * d.Length2() * d - 3.0 * v;
        const V t = -5.0 * V((*x)(4), (*x)(5), (*x)(6)) - 0.2 * om;
        load_Q.segment(0, 3) = f.eigen();
        load_Q.segment(3, 3) = t.eigen();
    }
    virtual bool IsStiff() override { return true; }
};

class Pair : public ChLoadCustomMultiple {
  public:
    Pair(std::shared_ptr<ChBody> a, std::shared_ptr<ChBody> b) : ChLoadCustomMultiple(a, b) {}
    virtual Pair* Clone() const override { return new Pair(*this); }
    virtual void ComputeQ(ChState* x, ChStateDelta* w) override {
        const V d = V(x->segment(0, 3)) - V(x->segment(7, 3)) - V(0.2, 0, 0);
        const V v = V(w->segment(0, 3)) - V(w->segment(6, 3));
        const V f = -25.0 * d - 1.5 * v;
        load_Q.setZero();
        load_Q.segment(0, 3) = f.eigen();
        load_Q.segment(6, 3) = (-f).eigen();
    }
    virtual bool IsStiff() override { return true; }
};

void Row(int load, int hook, const std::vector<double>& values) {
    std::cout << 0 << ',' << load << ',' << hook;
    for (double v : values)
        std::cout << ',' << v;
    std::cout << '\n';
}

std::vector<double> Of(const ChVectorDynamic<>& v) {
    return std::vector<double>(v.data(), v.data() + v.size());
}

std::vector<double> Of(const ChMatrixDynamic<>& m) {
    std::vector<double> out;
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++)
            out.push_back(m(i, j));
    return out;
}

ChVectorDynamic<> Sys(double (*f)(int)) {
    ChVectorDynamic<> v(12);
    for (int i = 0; i < 12; i++)
        v(i) = f(i);
    return v;
}

void Hooks(int id, ChLoadBase& load) {
    const int nx = load.LoadGetNumCoordsPosLevel(), nw = load.LoadGetNumCoordsVelLevel();
    Row(id, 0, {double(nx), double(nw), double(load.LoadGetNumFieldCoords()), double(load.IsStiff())});
    ChState x(nx, nullptr);
    ChStateDelta w(nw, nullptr);
    load.LoadGetStateBlock_x(x);
    load.LoadGetStateBlock_w(w);
    Row(id, 11, Of(x));
    Row(id, 12, Of(w));
    load.CreateJacobianMatrices();
    load.ComputeJacobian(&x, &w);
    auto& q = id == 3 ? static_cast<ChLoadCustomMultiple&>(load).GetQ() : static_cast<ChLoadCustom&>(load).GetQ();
    Row(id, 10, Of(q));
    Row(id, 2, Of(load.GetJacobians()->K));
    Row(id, 3, Of(load.GetJacobians()->R));
    Row(id, 4, Of(load.GetJacobians()->M));
    load.ComputeQ(&x, &w);
    Row(id, 1, Of(q));
    ChVectorDynamic<> r = Sys([](int) { return 0.0; });
    load.LoadIntLoadResidual_F(r, 0.7);
    Row(id, 5, Of(r));
    ChVectorDynamic<> mv = Sys([](int) { return 0.0; });
    load.LoadIntLoadResidual_Mv(mv, Sys([](int i) { return 0.1 * i - 0.4; }), 0.3);
    Row(id, 6, Of(mv));
    ChVectorDynamic<> md = Sys([](int) { return 0.0; });
    double err = 0;
    load.LoadIntLoadLumpedMass_Md(md, err, 0.5);
    auto mdrow = Of(md);
    mdrow.push_back(err);
    Row(id, 7, mdrow);
    load.LoadKRMMatrices(0.9, -0.4, 1.3);
    Row(id, 8, Of(load.GetJacobians()->KRM.GetMatrix()));
    ChStateDelta dw(nw, nullptr);
    for (int i = 0; i < nw; i++)
        dw(i) = 0.01 * (i + 1) * (i % 2 ? -1 : 1);
    ChState xn(nx, nullptr);
    load.LoadStateIncrement(x, dw, xn);
    Row(id, 9, Of(xn));
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    std::shared_ptr<ChBody> b[3];
    const V axes[3] = {V(1, 2, 3), V(-2, 1, 0.5), V(0, 1, 1)};
    for (int i = 0; i < 3; i++) {
        b[i] = chrono_types::make_shared<ChBody>();
        b[i]->SetMass(2 + i);
        b[i]->SetInertiaXX(V(0.3, 0.4, 0.5) * (1 + i));
        b[i]->SetPos(V(0.1, 0.2, 0.3) * (1 + i));
        b[i]->SetRot(QuatFromAngleAxis(0.7 - 0.3 * i, axes[i].GetNormalized()));
        b[i]->SetPosDt(V(0.5, -0.2, 0.1) * (1 - 0.7 * i));
        b[i]->SetAngVelLocal(V(1.5, -0.7, 2.2) * (1 + 0.4 * i));
        b[i]->SetPosDt2(V(0.3, 0.1, -0.4) * (1 + i));
        b[i]->SetAngAccLocal(V(0.2, -0.5, 0.9) * (1 - 0.5 * i));
        sys.AddBody(b[i]);
    }
    b[2]->SetFixed(true);
    sys.Setup();
    sys.Update();
    for (int i = 0; i < 3; i++) {
        ChLoadable& l = *b[i];
        Row(10 + i, 0, {double(l.GetLoadableNumCoordsPosLevel()), double(l.GetLoadableNumCoordsVelLevel()),
                        double(l.GetNumFieldCoords()), double(l.GetNumSubBlocks()), double(l.GetSubBlockOffset(0)),
                        double(l.GetSubBlockSize(0)), double(l.IsSubBlockActive(0)), static_cast<ChLoadableUVW&>(*b[i]).GetDensity()});
    }
    auto inertia = chrono_types::make_shared<ChLoadBodyInertia>(b[0], V(0.05, -0.1, 0.2), 0.7, V(0.02, 0.03, 0.04),
                                                                V(0.002, -0.001, 0.003));
    auto fixed = chrono_types::make_shared<ChLoadBodyInertia>(b[2], V(0.05, -0.1, 0.2), 0.7, V(0.02, 0.03, 0.04),
                                                              V(0.002, -0.001, 0.003));
    auto spring = chrono_types::make_shared<Spring>(b[1]);
    auto pair = chrono_types::make_shared<Pair>(b[0], b[1]);
    std::shared_ptr<ChLoadBase> loads[4] = {inertia, fixed, spring, pair};
    for (int i = 0; i < 4; i++)
        Hooks(i, *loads[i]);
    auto container = chrono_types::make_shared<ChLoadContainer>();
    for (auto& l : loads)
        container->Add(l);
    ChVectorDynamic<> r = Sys([](int) { return 0.0; });
    container->IntLoadResidual_F(0, r, 0.7);
    Row(9, 5, Of(r));
    ChVectorDynamic<> mv = Sys([](int) { return 0.0; });
    container->IntLoadResidual_Mv(0, mv, Sys([](int i) { return 0.1 * i - 0.4; }), 0.3);
    Row(9, 6, Of(mv));
    ChVectorDynamic<> md = Sys([](int) { return 0.0; });
    double err = 0;
    container->IntLoadLumpedMass_Md(0, md, err, 0.5);
    auto mdrow = Of(md);
    mdrow.push_back(err);
    Row(9, 7, mdrow);
    Row(9, 0, {double(container->GetNumLoads())});
}
CPP
# Match Rust and WebAssembly rounding before taking differences at 1e-8.
"${CXX:-$compiler}" -std=c++17 -O2 -ffp-contract=off -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$tmp/hooks.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/hooks"
"$tmp/hooks" > "$out/cpp.csv"
