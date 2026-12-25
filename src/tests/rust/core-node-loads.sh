#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-node-loads.sh BUILD OUT (shared Chrono_core)
# The load objects of ChLoadsNodeXYZ.h on ChNodeFEAxyz and ChBody, through ChLoadBase::Update and the load hooks. SI
# units, 17 significant digits, no header. Three rows for each case:
#   0, case, record: kind (0 one node, 1 two nodes, 2 node and body, 3 one ChNodeFEAxyzD), law, stiff, 1, time, 1 for an own application frame
#      and that frame (position, quaternion), 18 law values, the nodes (position, velocity, reference position, offset,
#      free; kind 3 has the slope after the position and its rate after the velocity; the load is made with the node at its reference position, which sets the default application frame, and
#      the node moves then) and the body (position, quaternion, velocity, local angular velocity, 6 zeros, offset, free), then the length
#      of the residual, its factor 0.7 and the KRM factors 0.9, -0.4 and 1.3.
#      Laws: 0 ChLoadNodeXYZForceAbs (force, then 0 constant, 1 ramp, 2 sine or 3 sine step with 4 values), 1 the spring
#      classes (K, R, d0), 2 the bushing classes (per axis 0 constant, 1 ramp or 2 sine with 4 values, then the damping),
#      3 a derived class with ComputeForce f = -k p - k3 |p|^2 p - c v (k, k3, c).
#   1, case, after Update(time): Q, GetForce, for a body GetApplicationFrameB (7) and GetAbsoluteFrameB (position,
#      quaternion, velocity, angular velocity in world axes), then for a stiff load K, R (row-major) and KRM.
#   2, case, after a further ComputeQ at the state: Q, GetForce, for a body GetAbsoluteFrameB, then R += 0.7 Q.
# GetForce of a node and a body is in the axes of the application frame, as compiled.
# Then two rows, for a fixed and a free node, of ChLoadNodeXYZ, the ready ChLoad with its ChLoaderNodeXYZ:
#   3, free, node position and velocity, offset, force, after Update: Q, GetForce, then Q and GetForce of a Clone after
#      the first load got the double force (the compiled copy shares the loader), and R += 0.7 Q (14 rows) of the clone.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
cat > "$tmp/loads.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"

using namespace chrono;
using V = ChVector3d;
using Row = std::vector<double>;
using Node = std::shared_ptr<fea::ChNodeFEAxyz>;

std::shared_ptr<ChFunction> Function(const double* p) {
    if (p[0] == 0)
        return chrono_types::make_shared<ChFunctionConst>(p[1]);
    if (p[0] == 1)
        return chrono_types::make_shared<ChFunctionRamp>(p[1], p[2]);
    if (p[0] == 2)
        return chrono_types::make_shared<ChFunctionSine>(p[1], p[2], p[3], p[4]);
    // x1, x2, y1, y2 of the record.
    return chrono_types::make_shared<ChFunctionSineStep>(ChVector2d(p[1], p[3]), ChVector2d(p[2], p[4]));
}

V Cubic(const double* p, const V& x, const V& v) {
    return x * -p[0] - x * (p[1] * x.Length2()) - v * p[2];
}

// The predefined classes with their protected members, and derived classes with a ComputeForce.
struct ForceAbs : ChLoadNodeXYZForceAbs {
    using ChLoadNodeXYZForceAbs::ChLoadNodeXYZForceAbs;
    using ChLoadNodeXYZForceAbs::Update;
};
struct Force : ChLoadNodeXYZForce {
    const double* p;
    bool stiff;
    Force(Node n, const double* p, bool stiff) : ChLoadNodeXYZForce(n), p(p), stiff(stiff) {}
    Force* Clone() const override { return new Force(*this); }
    void ComputeForce(const V& x, const V& v, V& f) override { f = Cubic(p, x, v); }
    bool IsStiff() override { return stiff; }
    using ChLoadNodeXYZForce::Update;
};
struct Pair : ChLoadNodeXYZNodeXYZ {
    const double* p;
    bool stiff;
    Pair(Node a, Node b, const double* p, bool stiff) : ChLoadNodeXYZNodeXYZ(a, b), p(p), stiff(stiff) {}
    Pair* Clone() const override { return new Pair(*this); }
    void ComputeForce(const V& x, const V& v, V& f) override { f = Cubic(p, x, v); }
    bool IsStiff() override { return stiff; }
    using ChLoadNodeXYZNodeXYZ::Update;
};
struct Mount : ChLoadNodeXYZBody {
    const double* p;
    bool stiff;
    Mount(Node n, std::shared_ptr<ChBody> b, const double* p, bool stiff) : ChLoadNodeXYZBody(n, b), p(p), stiff(stiff) {}
    Mount* Clone() const override { return new Mount(*this); }
    void ComputeForce(const ChFrameMoving<>& r, V& f) override { f = Cubic(p, r.GetPos(), r.GetPosDt()); }
    bool IsStiff() override { return stiff; }
    using ChLoadNodeXYZBody::ComputeQ;
    using ChLoadNodeXYZBody::Update;
};
template <class T>
struct Open : T {
    using T::T;
    using T::ComputeQ;
    using T::Update;
};

void Add(Row& r, const V& v) {
    r.insert(r.end(), {v.x(), v.y(), v.z()});
}
void Add(Row& r, const ChQuaterniond& q) {
    r.insert(r.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
}
void Add(Row& r, const ChMatrixDynamic<>& m) {
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++)
            r.push_back(m(i, j));
}
void Add(Row& r, const ChFrameMoving<>& f) {
    Add(r, f.GetPos());
    Add(r, f.GetRot());
    Add(r, f.GetPosDt());
    Add(r, f.GetAngVelParent());
}
void Print(int type, int id, const Row& values) {
    std::cout << type << ',' << id;
    for (double v : values)
        std::cout << ',' << v;
    std::cout << '\n';
}

constexpr int SIZE = 14;

ChLoadNodeXYZBody* AsMount(ChLoadBase& load) {
    return dynamic_cast<ChLoadNodeXYZBody*>(&load);
}

template <class T>
void Run(int id, T& load, double time) {
    ChLoadNodeXYZBody* mount = AsMount(load);
    load.Update(time, UpdateFlags::UPDATE_ALL);
    Row r;
    Add(r, ChMatrixDynamic<>(load.GetQ().transpose()));
    Add(r, load.GetForce());
    if (mount) {
        Add(r, mount->GetApplicationFrameB().GetPos());
        Add(r, mount->GetApplicationFrameB().GetRot());
        Add(r, mount->GetAbsoluteFrameB());
    }
    if (load.GetJacobians()) {
        Add(r, load.GetJacobians()->K);
        Add(r, load.GetJacobians()->R);
        load.LoadKRMMatrices(0.9, -0.4, 1.3);
        Add(r, ChMatrixDynamic<>(load.GetJacobians()->KRM.GetMatrix()));
    }
    Print(1, id, r);
    r.clear();
    load.ComputeQ(nullptr, nullptr);
    Add(r, ChMatrixDynamic<>(load.GetQ().transpose()));
    Add(r, load.GetForce());
    if (mount)
        Add(r, mount->GetAbsoluteFrameB());
    ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(SIZE);
    load.LoadIntLoadResidual_F(residual, 0.7);
    Add(r, ChMatrixDynamic<>(residual.transpose()));
    Print(2, id, r);
}

struct Case {
    int kind, law;
    bool stiff;
    std::vector<double> p;
    bool own_frame = false, free_a = true, free_b = true;
};

int main() {
    std::cout << std::setprecision(17);
    const double time = 0.3;
    const Row cubic = {40, 90, 3}, spring = {120, 5, 0.25}, stretched = {80, 0, 1.5};
    const Row bushing = {1, 1.5, -30, 0, 0, 2, 4, 0.7, 0, 0, 0, 2.5, 0, 0, 0, 1, 2, 3};
    const std::vector<Case> cases = {
        {0, 0, false, {1, -2, 3, 0, 1, 0, 0, 0}},
        {0, 0, false, {1, -2, 3, 1, 0.5, 4, 0, 0}},
        {0, 0, false, {1, -2, 3, 2, 2, 0.75, 0.2, 0.1}},
        {0, 0, false, {1, -2, 3, 3, 0.1, 0.6, 1, 4}, false, false},
        {0, 3, false, cubic},
        {0, 3, true, cubic},
        {1, 1, false, spring},
        {1, 1, true, spring},
        {1, 1, true, stretched, false, true, false},
        {1, 1, false, spring, false, false, true},
        {1, 2, false, bushing},
        {1, 2, true, bushing},
        {1, 3, false, cubic},
        {1, 3, true, cubic, false, false, true},
        {2, 1, false, spring},
        {2, 1, false, spring, true},
        {2, 1, true, spring, true},
        {2, 1, true, stretched, true, true, false},
        {2, 2, false, bushing},
        {2, 2, true, bushing, true},
        {2, 2, false, bushing, true, false, true},
        {2, 3, false, cubic, true},
        {2, 3, true, cubic, true},
        {2, 3, true, cubic},
        {3, 0, false, {1, -2, 3, 1, 0.5, 4, 0, 0}},
        {3, 3, true, cubic},
    };
    for (int id = 0; id < (int)cases.size(); id++) {
        const Case& c = cases[id];
        Row p = c.p;
        p.resize(18);
        Row r = {double(c.kind), double(c.law), double(c.stiff), 1, time, double(c.own_frame)};
        const ChFramed own(V(0.2, -0.1, 0.4), QuatFromAngleAxis(0.8, V(1, -2, 0.5).GetNormalized()));
        Add(r, c.own_frame ? own.GetPos() : VNULL);
        Add(r, c.own_frame ? own.GetRot() : QUNIT);
        r.insert(r.end(), p.begin(), p.end());
        auto node = [&](const V& x, const V& v, int offset, bool free) {
            const V start = c.kind == 2 ? x + V(0.2, -0.3, 0.1) : x;
            const V slope(0.6, 0, 0.8), rate(0.1, -0.2, 0.3);
            auto d = chrono_types::make_shared<fea::ChNodeFEAxyzD>(start, slope);
            d->SetSlope1Dt(rate);
            Node n = c.kind == 3 ? Node(d) : chrono_types::make_shared<fea::ChNodeFEAxyz>(start);
            n->SetPosDt(v);
            n->NodeSetOffsetVelLevel(offset);
            n->SetFixed(!free);
            Add(r, x);
            if (c.kind == 3)
                Add(r, slope);
            Add(r, v);
            if (c.kind == 3)
                Add(r, rate);
            Add(r, start);
            r.push_back(offset);
            r.push_back(free);
            return n;
        };
        auto a = node(V(0.3, 0.7, -0.2), V(0.6, -0.4, 0.9), 2, c.free_a);
        Node b;
        std::shared_ptr<ChBody> body;
        if (c.kind == 1)
            b = node(V(-0.4, 0.1, 0.5), V(-0.2, 0.3, 0.1), 8, c.free_b);
        if (c.kind == 2) {
            body = chrono_types::make_shared<ChBody>();
            const V x(-0.4, 0.2, 0.3), v(0.5, -0.2, 0.1), w(1.5, -0.7, 2.2);
            const ChQuaterniond q = QuatFromAngleAxis(0.7, V(1, 2, 3).GetNormalized());
            body->SetPos(x);
            body->SetRot(q);
            body->SetPosDt(v);
            body->SetAngVelLocal(w);
            body->SetFixed(!c.free_b);
            body->SetOffset_w(7);
            Add(r, x);
            Add(r, q);
            Add(r, v);
            Add(r, w);
            r.insert(r.end(), {0, 0, 0, 0, 0, 0, 7, double(c.free_b)});
        }
        r.insert(r.end(), {SIZE, 0.7, 0.9, -0.4, 1.3});
        Print(0, id, r);
        auto mount = [&](auto& load) {
            if (c.own_frame)
                load.SetApplicationFrameB(own);
            a->SetPos(V(0.3, 0.7, -0.2));
            Run(id, load, time);
        };
        if (c.kind % 3 == 0 && c.law == 0) {
            ForceAbs load(a, VNULL);
            load.SetForceBase(V(p[0], p[1], p[2]));
            load.SetModulationFunction(Function(&p[3]));
            Run(id, load, time);
        } else if (c.kind % 3 == 0) {
            Force load(a, p.data(), c.stiff);
            Run(id, load, time);
        } else if (c.kind == 1 && c.law == 1) {
            Open<ChLoadNodeXYZNodeXYZSpring> load(a, b, p[0], p[1], p[2]);
            load.SetStiff(c.stiff);
            Run(id, load, time);
        } else if (c.kind == 1 && c.law == 2) {
            Open<ChLoadNodeXYZNodeXYZBushing> load(a, b);
            load.SetFunctionForceX(Function(&p[0]));
            load.SetFunctionForceY(Function(&p[5]));
            load.SetFunctionForceZ(Function(&p[10]));
            load.SetDamping(V(p[15], p[16], p[17]));
            load.SetStiff(c.stiff);
            Run(id, load, time);
        } else if (c.kind == 1) {
            Pair load(a, b, p.data(), c.stiff);
            Run(id, load, time);
        } else if (c.law == 1) {
            Open<ChLoadNodeXYZBodySpring> load(a, body, p[0], p[1], p[2]);
            load.SetStiff(c.stiff);
            mount(load);
        } else if (c.law == 2) {
            Open<ChLoadNodeXYZBodyBushing> load(a, body);
            load.SetFunctionForceX(Function(&p[0]));
            load.SetFunctionForceY(Function(&p[5]));
            load.SetFunctionForceZ(Function(&p[10]));
            load.SetDamping(V(p[15], p[16], p[17]));
            load.SetStiff(c.stiff);
            mount(load);
        } else {
            Mount load(a, body, p.data(), c.stiff);
            mount(load);
        }
    }
    for (int free = 0; free < 2; free++) {
        const V x(0.3, 0.7, -0.2), v(0.6, -0.4, 0.9), f(1.5, -2.5, 0.75);
        auto n = chrono_types::make_shared<fea::ChNodeFEAxyz>(x);
        n->SetPosDt(v);
        n->NodeSetOffsetVelLevel(5);
        n->SetFixed(!free);
        ChLoadNodeXYZ load(n, f);
        load.Update(time, UpdateFlags::UPDATE_ALL);
        Row r;
        Add(r, x);
        Add(r, v);
        r.push_back(5);
        Add(r, f);
        auto own = [&](ChLoadNodeXYZ& l) {
            Add(r, ChMatrixDynamic<>(l.loader->Q.transpose()));
            Add(r, std::dynamic_pointer_cast<ChLoaderNodeXYZ>(l.loader)->GetForce());
        };
        own(load);
        std::unique_ptr<ChLoadNodeXYZ> copy(load.Clone());
        std::dynamic_pointer_cast<ChLoaderNodeXYZ>(load.loader)->SetForce(f * 2);
        own(*copy);
        ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(SIZE);
        copy->LoadIntLoadResidual_F(residual, 0.7);
        Add(r, ChMatrixDynamic<>(residual.transpose()));
        Print(3, free, r);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/loads.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/loads"
"$tmp/loads" > "$out/cpp.csv"
