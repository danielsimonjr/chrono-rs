#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-node-loads.sh BUILD OUT (shared Chrono_core)
# Loads of ChLoadsNodeXYZRot.h on ChNodeFEAxyzrot nodes, evaluated one ComputeQ call per row with explicit state vectors
# (the stiff classes are not driven through Update, whose finite-difference Jacobian would move the plastic history).
# Headerless OUT/fea-node-loads.csv, 64 columns:
#   case, step, time,
#   node A: position xyz, rotation wxyz, velocity xyz, angular velocity in local axes xyz (13 values),
#   node or body B: the same 13 values (zero for the single-node cases),
#   Q (12 values; the single-node cases fill the first 6), GetForce xyz, GetTorque xyz,
#   GetPlasticDeformation xyz (zero for the others), GetAbsoluteFrameA position and rotation, the same for B.
# Cases:
#   0 ChLoadNodeXYZRotForceAbs with a ChFunctionRamp(0.5, 2) modulation, driven through Update(time)
#   1 ChLoadNodeXYZRotForceAbs with ChFunctionSine(1.5, 0.8, 0.3, 0.25)
#   2 a ChLoadNodeXYZRot whose ComputeForceTorque returns -k p - c v and -c_w w (world axes)
#   3..6 ChLoadNodeXYZRotNodeXYZRot  BushingSpherical, BushingPlastic, BushingMate, BushingGeneric
#   7..10 ChLoadNodeXYZRotBody      BushingSpherical, BushingPlastic, BushingMate, BushingGeneric
# The parameters of each case are listed in rust/tests/fea_node_loads.rs and rust/tests/fea_node_loads.mjs.
# The relative rotation of the mate and generic cases crosses pi, and odd steps negate the quaternion of A (w < 0).
# A last line "-1,<signal>" records ComputeQ(nullptr, nullptr) of ChLoadNodeXYZRotNodeXYZRot in a child process.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-node-loads.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/loads.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sys/wait.h>
#include <unistd.h>
#include "chrono/fea/ChLoadsNodeXYZRot.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChBody.h"

using namespace chrono;
using namespace chrono::fea;

struct Custom : public ChLoadNodeXYZRot {
    using ChLoadNodeXYZRot::ChLoadNodeXYZRot;
    Custom* Clone() const override { return new Custom(*this); }
    void ComputeForceTorque(const ChFrameMoving<>& f, ChVector3d& force, ChVector3d& torque) override {
        force = f.GetPos() * -40.0 - f.GetPosDt() * 3.0;
        torque = f.GetAngVelParent() * -2.5;
    }
};

struct State {
    ChVector3d p, v, w;
    ChQuaternion<> q;
};

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
void Put(const State& s) { Put(s.p); Put(s.q); Put(s.v); Put(s.w); }
void Put(const ChFrame<>& f) { Put(f.GetPos()); Put(f.GetRot()); }

ChQuaternion<> Axis(double angle, ChVector3d axis) { return QuatFromAngleAxis(angle, axis.GetNormalized()); }

// A: translation in a box of +-0.12 with both signs, rotation angle up to pi + 0.4.
State StateA(int c, int s) {
    double a = 0.1 * s;
    State r;
    double amp = (c == 4 || c == 8) ? 0.12 * std::cos(0.45 * s) : 0.3;
    double z = (c == 4 || c == 8) ? 1.5 * amp * std::sin(0.9 * s) : 0.05 * amp * s;
    r.p = ChVector3d(0.5 + amp * std::sin(0.7 * s + 1), amp * std::cos(0.5 * s) - 0.1, z);
    double angle = (c == 5 || c == 6 || c == 9 || c == 10) ? CH_PI - 0.2 + 0.1 * s : 0.3 + 0.2 * std::sin(s);
    r.q = Axis(angle, ChVector3d(0.2, 0.5 * std::sin(a), 1));
    if (s % 2 == 1)
        r.q = -r.q;
    r.v = ChVector3d(0.4 * std::cos(s), -0.3 + 0.1 * s, 0.2 * std::sin(2 * s));
    r.w = ChVector3d(0.5 - 0.1 * s, 0.3 * std::cos(s), -0.7 + 0.05 * s);
    return r;
}

State StateB(int s) {
    State r;
    r.p = ChVector3d(-0.2 + 0.01 * s, 0.1 - 0.02 * std::sin(s), 0.4);
    r.q = Axis(-0.2 + 0.03 * s, ChVector3d(1, 0.1, -0.2));
    r.v = ChVector3d(-0.1, 0.05 * s, 0.3 * std::cos(s));
    r.w = ChVector3d(0.2 * std::sin(s), -0.4, 0.1 * s);
    return r;
}

void SetNode(ChBodyFrame& n, const State& s) {
    n.SetPos(s.p);
    n.SetRot(s.q);
    n.SetPosDt(s.v);
    n.SetAngVelLocal(s.w);
}

ChMatrix66d Stiffness() {
    ChMatrix66d k;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            k(i, j) = i == j ? 100.0 * (i + 1) : 3.0 * (i + 1) - 2.0 * (j + 1);
    return k;
}

ChMatrix66d Damping() {
    ChMatrix66d d;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            d(i, j) = i == j ? i + 1.0 : 0.1 * (i - j);
    return d;
}

const ChFrame<> application(ChVector3d(0.1, 0.2, -0.3), Axis(0.4, ChVector3d(1, 2, 3)));
const State initialA{ChVector3d(0.5, 0, 0), VNULL, VNULL, Axis(0.3, ChVector3d(0, 0, 1))};
const State initialB{ChVector3d(-0.2, 0.1, 0.4), VNULL, VNULL, Axis(-0.2, ChVector3d(1, 0, 0))};

template <class L>
void Generic(L& load) {
    load->SetNeutralForce(ChVector3d(1, -2, 3));
    load->SetNeutralTorque(ChVector3d(-0.5, 0.25, 0.75));
    load->NeutralDisplacement() = ChFrame<>(ChVector3d(0.01, -0.02, 0.03), Axis(0.1, ChVector3d(0, 1, 1)));
}

int main() {
    std::cout << std::setprecision(17);
    const int steps = 24;
    for (int c = 0; c < 11; c++) {
        auto a = chrono_types::make_shared<ChNodeFEAxyzrot>();
        auto bn = chrono_types::make_shared<ChNodeFEAxyzrot>();
        auto bb = chrono_types::make_shared<ChBody>();
        SetNode(*a, initialA);
        SetNode(*bn, initialB);
        SetNode(*bb, initialB);
        std::shared_ptr<ChLoadNodeXYZRot> single;
        std::shared_ptr<ChLoadNodeXYZRotForceAbs> force;
        std::shared_ptr<ChLoadNodeXYZRotNodeXYZRot> pair;
        std::shared_ptr<ChLoadNodeXYZRotBody> body;
        std::shared_ptr<ChLoadNodeXYZRotNodeXYZRotBushingPlastic> pair_plastic;
        std::shared_ptr<ChLoadNodeXYZRotBodyBushingPlastic> body_plastic;
        ChVector3d k(1000, 2000, 3000), d(10, 20, 30), kp(100, 80, 60), dp(1, 2, 3), y(3, 4, 5);
        ChVector3d kr(50, 60, 70), dr(1, 2, 3);
        switch (c) {
            case 0:
                single = force = chrono_types::make_shared<ChLoadNodeXYZRotForceAbs>(a, ChVector3d(1, -2, 0.5));
                force->SetModulationFunction(chrono_types::make_shared<ChFunctionRamp>(0.5, 2));
                break;
            case 1:
                single = force = chrono_types::make_shared<ChLoadNodeXYZRotForceAbs>(a, ChVector3d(0, 0, 1));
                force->SetForceBase(ChVector3d(-3, 0.25, 2));
                force->SetModulationFunction(chrono_types::make_shared<ChFunctionSine>(1.5, 0.8, 0.3, 0.25));
                break;
            case 2:
                single = chrono_types::make_shared<Custom>(a);
                break;
            case 3:
                pair = chrono_types::make_shared<ChLoadNodeXYZRotNodeXYZRotBushingSpherical>(a, bn, application, k, d);
                break;
            case 4:
                pair = pair_plastic =
                    chrono_types::make_shared<ChLoadNodeXYZRotNodeXYZRotBushingPlastic>(a, bn, application, kp, dp, y);
                break;
            case 5:
                pair = chrono_types::make_shared<ChLoadNodeXYZRotNodeXYZRotBushingMate>(a, bn, application, k, d, kr, dr);
                break;
            case 6: {
                auto g = chrono_types::make_shared<ChLoadNodeXYZRotNodeXYZRotBushingGeneric>(a, bn, application,
                                                                                            Stiffness(), Damping());
                Generic(g);
                pair = g;
                break;
            }
            case 7:
                body = chrono_types::make_shared<ChLoadNodeXYZRotBodyBushingSpherical>(a, bb, application, k, d);
                break;
            case 8:
                body = body_plastic =
                    chrono_types::make_shared<ChLoadNodeXYZRotBodyBushingPlastic>(a, bb, application, kp, dp, y);
                break;
            case 9:
                body = chrono_types::make_shared<ChLoadNodeXYZRotBodyBushingMate>(a, bb, application, k, d, kr, dr);
                break;
            case 10: {
                auto g = chrono_types::make_shared<ChLoadNodeXYZRotBodyBushingGeneric>(a, bb, application, Stiffness(),
                                                                                      Damping());
                Generic(g);
                body = g;
                break;
            }
        }
        for (int s = 0; s < steps; s++) {
            double t = 0.1 * s;
            State sa = StateA(c, s), sb = StateB(s);
            bool two = pair || body;
            std::cout << c << ',' << s << ',' << t;
            Put(sa);
            if (two)
                Put(sb);
            else
                for (int i = 0; i < 13; i++)
                    std::cout << ",0";
            ChVectorDynamic<> q;
            ChVector3d f, m, plastic;
            ChFrame<> fa, fb;
            if (!two) {
                SetNode(*a, sa);
                static_cast<ChLoadBase&>(*single).Update(t, UpdateFlags::DYNAMICS);
                q = single->load_Q;
                f = force ? force->GetForce() : single->GetForce();
                m = single->GetTorque();
            } else {
                ChState x(14, nullptr);
                ChStateDelta w(12, nullptr);
                x.segment(0, 3) = sa.p.eigen();
                x.segment(3, 4) = sa.q.eigen();
                x.segment(7, 3) = sb.p.eigen();
                x.segment(10, 4) = sb.q.eigen();
                w.segment(0, 3) = sa.v.eigen();
                w.segment(3, 3) = sa.w.eigen();
                w.segment(6, 3) = sb.v.eigen();
                w.segment(9, 3) = sb.w.eigen();
                if (pair) {
                    pair->ComputeQ(&x, &w);
                    q = pair->load_Q;
                    f = pair->GetForce();
                    m = pair->GetTorque();
                    fa = pair->GetAbsoluteFrameA();
                    fb = pair->GetAbsoluteFrameB();
                } else {
                    body->ComputeQ(&x, &w);
                    q = body->load_Q;
                    f = body->GetForce();
                    m = body->GetTorque();
                    fa = body->GetAbsoluteFrameA();
                    fb = body->GetAbsoluteFrameB();
                }
                if (pair_plastic)
                    plastic = pair_plastic->GetPlasticDeformation();
                if (body_plastic)
                    plastic = body_plastic->GetPlasticDeformation();
            }
            for (int i = 0; i < 12; i++)
                std::cout << ',' << (i < q.size() ? q(i) : 0.0);
            Put(f);
            Put(m);
            Put(plastic);
            Put(fa);
            Put(fb);
            std::cout << '\n';
        }
    }
    std::cout.flush();
    pid_t child = fork();
    if (child == 0) {
        auto a = chrono_types::make_shared<ChNodeFEAxyzrot>();
        auto b = chrono_types::make_shared<ChNodeFEAxyzrot>();
        ChLoadNodeXYZRotNodeXYZRotBushingSpherical load(a, b, ChFrame<>(), VNULL, VNULL);
        load.ComputeQ(nullptr, nullptr);
        _exit(0);
    }
    int status = 0;
    waitpid(child, &status, 0);
    std::cout << "-1," << (WIFSIGNALED(status) ? WTERMSIG(status) : 0) << '\n';
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/loads.cpp" \
    -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/loads"
"$tmp/loads" > "$out/fea-node-loads.csv"
