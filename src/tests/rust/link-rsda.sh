#!/usr/bin/env bash
# bash link-rsda.sh BUILD OUT
# ChLinkRSDA between two turning bodies whose axes are not quite parallel: the linear law and a torque functor, stiff and
# not, one frame, frames in body and in world axes, full turns of both signs, a fixed body, a disabled link and a link
# that is no longer stiff. Headerless cpp.csv; the first two fields are the row kind and the case:
# 0: functor, stiff, frames (0 one frame, 1 on the bodies, 2 in world axes), rest angle given, rest angle, k, r, t, initial
#    revolutions, frame 1 and frame 2 (7 each), then the position, rotation, velocity and local angular velocity (13)
#    of each body at Initialize
# 1: one Update: time, disabled, body 1 fixed, stiff, both bodies (13 each); GetRestAngle, GetAngle, GetDeformation,
#    GetVelocity, GetTorque, GetVisualModelFrame, GetFrame1Rel, GetFrame2Rel (7 each), IsActive, the turns and the last
#    angle of the internal state, IntLoadResidual_F (c = 1.5, body 1 then body 2)
# 2: dQ/dx, 3: dQ/dv, 4: LoadKRMMatrices(0.7, 0.3), row by row after the update above (only with Jacobians)
# 5: rotations of body 1 and body 2 a quarter turn apart for which GetAngle is not a number, and that flag
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-rsda.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#define protected public
#define private public
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#undef private
#undef protected

using namespace chrono;

struct Cubic : ChLinkRSDA::TorqueFunctor {
    double evaluate(double t, double rest, double angle, double vel, const ChLinkRSDA&) override {
        double x = angle - rest;
        return 5 * t - 4 * x * x * x - 3 * vel * std::abs(vel);
    }
};

struct State {
    ChVector3d p;
    ChQuaterniond q;
    ChVector3d v, w;
};

static std::ostringstream line;
static void put(double x) { line << ',' << x; }
static void put(const ChVector3d& v) { put(v.x()), put(v.y()), put(v.z()); }
static void put(const ChQuaterniond& q) { put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3()); }
static void put(const State& s) { put(s.p), put(s.q), put(s.v), put(s.w); }
template <class M>
static void all(const M& m) {
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++) put(m(i, j));
}
static void start(int kind, int c) {
    line.str("");
    line << std::setprecision(17) << kind << ',' << c;
}
static void end() { std::cout << line.str() << '\n'; }

static void set(ChBody& b, const State& s) {
    b.SetPos(s.p);
    b.SetRot(s.q);
    b.SetPosDt(s.v);
    b.SetAngVelLocal(s.w);
}

static void put(const ChFramed& f) { put(f.GetPos()), put(f.GetRot()); }

int main() {
    // functor, stiff, frames, rest angle given, revolutions, disabled, fixed, unstiff at the end
    int cases[][8] = {{0, 0, 0, 0, 0, 0, 0, 0}, {0, 1, 1, 0, 0, 0, 0, 0}, {1, 1, 2, 1, 2, 0, 0, 0},
                      {1, 0, 1, 0, 0, 0, 1, 0}, {0, 1, 2, 1, -3, 0, 0, 1}, {0, 0, 0, 1, 4, 1, 0, 0}};
    // The turn of body 2 at each update, with steps below pi through several turns of both signs.
    double turns[] = {0.4, 1.5, 1.7, 3.0, 3.3, 5.9, 6.4, 8.0, 10.5, 12.7, 10.1, 7.2, 6.2, 3.2, 3.1, 0.1, -0.1, -2.9, -3.2, -5.8, -6.3, -7.0, -4.5, -1.6, 0.2};
    int n = sizeof(cases) / sizeof(cases[0]), steps = sizeof(turns) / sizeof(turns[0]);
    for (int c = 0; c < n; c++) {
        auto [functor, stiff, frames, given, revolutions, disabled, fixed, unstiff] = cases[c];
        State a{{0.3, -0.2, 0.5}, QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()), {0.4, -0.1, 0.25}, {0.3, -0.5, 0.8}};
        State b{{1.1, 0.4, -0.3}, QuatFromAngleAxis(1.1, ChVector3d(-2, 1, 0.5).GetNormalized()), {-0.2, 0.3, 0.1}, {-0.6, 0.2, 0.4}};
        ChFramed w1(ChVector3d(0.6, 0.1, 0.2), QuatFromAngleAxis(0.6, ChVector3d(1, -1, 0.3).GetNormalized()));
        // Frame 2 is turned about the axis and tilted.
        ChFramed w2(ChVector3d(0.7, 0.1, 0.1), w1.GetRot() * QuatFromAngleZ(0.35) * QuatFromAngleX(0.05));
        if (frames == 0) w2 = w1;
        ChFramed f1 = w1, f2 = w2;
        if (frames == 1) {
            f1 = ChFramed(ChFramed(a.p, a.q).TransformParentToLocal(w1));
            f2 = ChFramed(ChFramed(b.p, b.q).TransformParentToLocal(w2));
        }
        double rest = 0.4, k = 12, r = 0.7, t = 2.5;
        start(0, c);
        for (double x : {functor * 1., stiff * 1., frames * 1., given * 1., rest, k, r, t, revolutions * 1.}) put(x);
        put(f1), put(f2), put(a), put(b);
        end();

        ChSystemNSC sys;
        auto body1 = chrono_types::make_shared<ChBody>(), body2 = chrono_types::make_shared<ChBody>();
        sys.AddBody(body1), sys.AddBody(body2);
        set(*body1, a), set(*body2, b);
        auto link = chrono_types::make_shared<ChLinkRSDA>();
        if (given) link->SetRestAngle(rest);
        link->SetSpringCoefficient(k), link->SetDampingCoefficient(r), link->SetActuatorTorque(t);
        link->SetNumInitRevolutions(revolutions);
        link->IsStiff(stiff);
        if (functor) link->RegisterTorqueFunctor(chrono_types::make_shared<Cubic>());
        if (frames == 0) link->Initialize(body1, body2, f1);
        else link->Initialize(body1, body2, frames == 1, f1, f2);
        body1->SetFixed(fixed);
        body1->Variables().SetOffset(0), body2->Variables().SetOffset(6);
        body1->Variables().SetDisabled(fixed);
        link->SetDisabled(disabled);
        for (int i = 0; i < steps; i++) {
            double time = 0.1 * (i + 1);
            State a1 = a, b1 = b;
            a1.p += ChVector3d(0.01 * i, 0, 0), a1.q = QuatFromAngleX(0.02 * i) * a.q;
            a1.w = ChVector3d(0.2 * std::cos(i), -0.4, 0.9);
            // The turn is about the axis of frame 1, on top of the pose at Initialize.
            ChVector3d axis = w1.GetRotMat().GetAxisZ();
            b1.q = QuatFromAngleX(0.02 * i) * QuatFromAngleAxis(turns[i], axis) * b.q;
            b1.w = ChVector3d(-0.5, 2 * std::sin(i), 0.6);
            if (unstiff && i == steps - 1) link->IsStiff(false);
            set(*body1, a1), set(*body2, b1);
            link->Update(time, UpdateFlags::UPDATE_ALL);
            start(1, c);
            put(time), put(disabled), put(fixed), put(stiff && !(unstiff && i == steps - 1)), put(a1), put(b1);
            put(link->GetRestAngle()), put(link->GetAngle()), put(link->GetDeformation()), put(link->GetVelocity()), put(link->GetTorque());
            put(link->GetVisualModelFrame()), put(link->GetFrame1Rel()), put(link->GetFrame2Rel());
            put(link->IsActive()), put(link->m_turns), put(link->m_last_angle);
            ChVectorDynamic<> R(12);
            R.setZero();
            link->IntLoadResidual_F(0, R, 1.5);
            for (int j : {3, 4, 5, 9, 10, 11}) put(R(j));
            end();
            if (link->m_jacobians && (i % 6 == 0 || i == steps - 1)) {
                start(2, c), all(link->m_jacobians->m_K), end();
                start(3, c), all(link->m_jacobians->m_R), end();
                link->LoadKRMMatrices(0.7, 0.3, 0);
                start(4, c), all(link->m_jacobians->m_KRM.GetMatrix()), end();
            }
        }
    }
    std::mt19937 random(1);
    std::uniform_real_distribution<double> value(-1, 1);
    for (int i = 0, found = 0; i < 100000 && found < 3; i++) {
        ChQuaterniond q(value(random), value(random), value(random), value(random));
        q.Normalize();
        auto body1 = chrono_types::make_shared<ChBody>(), body2 = chrono_types::make_shared<ChBody>();
        body1->SetRot(q), body2->SetRot(q * QuatFromAngleZ(CH_PI_2));
        ChLinkRSDA link;
        link.Initialize(body1, body2, true, ChFramed(), ChFramed());
        if (std::isnan(link.GetAngle())) start(5, n), put(body1->GetRot()), put(body2->GetRot()), put(1), end(), found++;
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
