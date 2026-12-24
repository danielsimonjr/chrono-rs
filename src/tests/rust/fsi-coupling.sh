#!/usr/bin/env bash
# bash fsi-coupling.sh BUILD OUT   (shared Chrono_core build)
# Reference steps of the coupling of ChFsiSystem::DoStepDynamics (src/chrono_fsi/ChFsiSystem.cpp): the REAL
# ChFsiSystem.cpp, ChFsiInterface.cpp (ChFsiInterfaceGeneric: StoreSolidStates, LoadSolidForces with the FSI force
# accumulator) and ChFsiFluidSystem.cpp are compiled on the host with a two-body ChSystemNSC. The fluid is a stub
# ChFsiFluidSystem whose OnDoStepDynamics computes from the last loaded body states, with the fluid clock t at the
# end of the step, the force -(k r + c v + m_a a)(1 + t) and the torque -(k_r w + m_r alpha) + t r x (0.3, -0.2, 0.1),
# r = pos - anchor, all in absolute axes. The SPH step itself is not involved: sph-run.sh compares it.
# Rows (no header): c, step, body, time, pos(3), quat(4), lin_vel(3), ang_vel(3, absolute), lin_acc(3),
#   ang_acc(3, absolute), accumulated force(3, absolute), accumulated torque(3, body axes), fluid time, fluid frames
#   (step 0 is the state after Initialize), the gravity that the stub fluid last received (3).
# Cases: id scheme (0 CONCURRENT, 1 SEQUENTIAL) step_cfd step_mbd coupling_step steps short_step (a coupling step of
# that length taken in place of step 5, none for 0): 2e-10 s is shorter than 1e-6 of both step sizes, so neither
# phase advances; 3.5e-10 s with the steps of case 4 advances the fluid and leaves the multibody system. Case 5 has
# a fluid step of 5e-7 s, below the smallest step of AdvanceCFD (1e-6 s): the fluid takes 100 steps of 1e-6 s per
# coupling step of 1e-4 s, not 200. Case 6 (SEQUENTIAL) sets the gravity (0.5, -0.3, -9.0) with
# SetGravitationalAcceleration and the frame acceleration 2 sin(2 pi 3 t + 0.4) + 0.5 (ChFunctionSine) along (1, 1, 0)
# with SetFrameAcceleration, so that each coupling step at time t hands both systems the gravity
# g - a(t) (1, 1, 0) / sqrt(2) (ApplyFrameAcceleration). Case 7 (CONCURRENT) registers an MBDCallback whose Advance takes
# one ChSystem::DoStepDynamics of the whole coupling step in place of AdvanceMBS, and a frame acceleration without a set
# gravity, whose base is the multibody gravity at the first step. ChBody::UpdateForces caches the gravity force at the
# last ChSystem::Update, which ends every DoStepDynamics, so the first multibody sub-step of each coupling step would
# still use the gravity of the previous one (a defect of the C++ coupling); the stub of case 6 and the callback of
# case 7 call ChSystem::Update before the multibody phase. Case 8 (CONCURRENT) keeps the defect: the frame acceleration
# of case 7 with the multibody sub-steps of AdvanceMBS and no refresh.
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
cat > "$tmp/cases.txt" <<'TXT'
0 0 1e-3 1e-3 1e-3 20 0
1 1 1e-3 1e-3 1e-3 20 0
2 0 4e-4 3e-4 1e-3 20 0
3 1 4e-4 3e-4 1e-3 20 2e-10
4 1 3e-4 4e-4 1e-3 20 3.5e-10
5 0 5e-7 1e-4 1e-4 20 0
6 1 1e-3 1e-3 1e-3 20 0
7 0 4e-4 3e-4 1e-3 20 0
8 0 4e-4 3e-4 1e-3 20 0
TXT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono_fsi/ChFsiSystem.h"
#include "chrono_fsi/ChFsiInterface.h"
using namespace chrono;
using namespace chrono::fsi;

class StubFluid : public ChFsiFluidSystem {
  public:
    std::vector<FsiBodyState> s;
    std::vector<FsiBodyForce> f;
    std::vector<ChVector3d> anchor{ChVector3d(0.1, -0.2, 0.25), ChVector3d(-0.3, 0.1, 0.5)};
    double k = 50, c = 3, ma = 0.2, kr = 0.07, mr = 0.002;
    unsigned int frames() const { return m_frame; }
    double clock() const { return m_time; }
    ChVector3d g = VNULL;
    ChSystem* refresh = nullptr;
    virtual void SetGravitationalAcceleration(const ChVector3d& gravity) override { g = gravity; }
    virtual void OnDoStepDynamics(double time, double step) override {
        // ChBody::UpdateForces caches the gravity force at the last ChSystem::Update, so the first multibody sub-step
        // would still use the gravity of the previous coupling step; case 6 refreshes it here, before the multibody
        // phase of the SEQUENTIAL scheme.
        if (refresh) refresh->Update();
        double t = time + step;
        for (size_t i = 0; i < s.size(); i++) {
            ChVector3d r = s[i].pos - anchor[i];
            f[i].force = -(k * r + c * s[i].lin_vel + ma * s[i].lin_acc) * (1 + t);
            f[i].torque = -(kr * s[i].ang_vel + mr * s[i].ang_acc) + t * r.Cross(ChVector3d(0.3, -0.2, 0.1));
        }
    }
    virtual void OnExchangeSolidForces() override {}
    virtual void OnExchangeSolidStates() override {}
    virtual void LoadSolidStates(const std::vector<FsiBodyState>& b) override { s = b; }
    virtual void StoreSolidForces(std::vector<FsiBodyForce>& b) override { b = f; }
    virtual void LoadSolidStates(const std::vector<FsiBodyState>& b, const std::vector<FsiMeshState>&, const std::vector<FsiMeshState>&) override { s = b; }
    virtual void StoreSolidForces(std::vector<FsiBodyForce>& b, std::vector<FsiMeshForce>&, std::vector<FsiMeshForce>&) override { b = f; }
    virtual void Initialize(const std::vector<FsiBodyState>& b) override {
        s = b;
        f.assign(b.size(), FsiBodyForce());
        m_is_initialized = true;
    }
    virtual void Initialize(const std::vector<FsiBodyState>& b, const std::vector<FsiMeshState>&, const std::vector<FsiMeshState>&) override { Initialize(b); }
};

class TestFsi : public ChFsiSystem {
  public:
    TestFsi(ChSystem* mbs, ChFsiFluidSystem* cfd) : ChFsiSystem(mbs, cfd) { m_fsi_interface = chrono_types::make_shared<ChFsiInterfaceGeneric>(mbs, cfd); }
    void Scheme(int s) { SetCouplingScheme(s == 0 ? CouplingScheme::CONCURRENT : CouplingScheme::SEQUENTIAL); }
};

static void v(std::ostream& o, const ChVector3d& x) { o << ',' << x.x() << ',' << x.y() << ',' << x.z(); }

int main(int, char** argv) {
    std::ifstream in(argv[1]);
    std::ofstream out(argv[2]);
    out << std::setprecision(17);
    int id, scheme, steps;
    double step_cfd, step_mbd, h, short_step;
    while (in >> id >> scheme >> step_cfd >> step_mbd >> h >> steps >> short_step) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        std::shared_ptr<ChBody> b[2];
        const double mass[2] = {2, 3.5};
        const ChVector3d inertia[2] = {ChVector3d(0.02, 0.03, 0.04), ChVector3d(0.05, 0.04, 0.06)};
        const ChVector3d pos[2] = {ChVector3d(0.1, -0.2, 0.3), ChVector3d(-0.25, 0.15, 0.45)};
        const ChQuaterniond rot[2] = {QuatFromAngleAxis(0.4, ChVector3d(1, 2, 3).GetNormalized()), QuatFromAngleAxis(-0.7, ChVector3d(-1, 0.5, 2).GetNormalized())};
        const ChVector3d vel[2] = {ChVector3d(0.3, -0.1, 0.2), ChVector3d(-0.2, 0.25, -0.1)};
        const ChVector3d w[2] = {ChVector3d(1.5, -0.5, 2.0), ChVector3d(-0.8, 1.2, 0.3)};
        StubFluid fluid;
        TestFsi fsi(&sys, &fluid);
        fsi.SetVerbose(false);
        for (int i = 0; i < 2; i++) {
            b[i] = chrono_types::make_shared<ChBody>();
            b[i]->SetMass(mass[i]);
            b[i]->SetInertiaXX(inertia[i]);
            b[i]->SetPos(pos[i]);
            b[i]->SetRot(rot[i]);
            b[i]->SetPosDt(vel[i]);
            b[i]->SetAngVelParent(w[i]);
            sys.AddBody(b[i]);
            fsi.AddRigidBody(b[i], nullptr, false);
        }
        fsi.Scheme(scheme);
        if (id == 6) fsi.SetGravitationalAcceleration(ChVector3d(0.5, -0.3, -9.0));
        if (id == 6) fluid.refresh = &sys;
        if (id >= 6) fsi.SetFrameAcceleration(ChVector3d(1, 1, 0), chrono_types::make_shared<ChFunctionSine>(2.0, 3.0, 0.4, 0.5));
        struct OneStep : public ChFsiSystem::MBDCallback {
            ChSystem* sys;
            explicit OneStep(ChSystem* s) : sys(s) {}
            void Advance(double step, double) override {
                sys->Update();  // the gravity force of the frame acceleration, as in StubFluid::refresh
                sys->DoStepDynamics(step);
            }
        };
        if (id == 7) fsi.RegisterMBDCallback(chrono_types::make_shared<OneStep>(&sys));
        fsi.SetStepSizeCFD(step_cfd);
        fsi.SetStepsizeMBD(step_mbd);
        fsi.Initialize();
        auto row = [&](int k) {
            for (int i = 0; i < 2; i++) {
                out << id << ',' << k << ',' << i << ',' << fsi.GetSimTime();
                v(out, b[i]->GetPos());
                const auto q = b[i]->GetRot();
                out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                v(out, b[i]->GetPosDt());
                v(out, b[i]->GetAngVelParent());
                v(out, b[i]->GetPosDt2());
                v(out, b[i]->GetAngAccParent());
                v(out, b[i]->GetAccumulatedForce(0));
                v(out, b[i]->GetAccumulatedTorque(0));
                out << ',' << fluid.clock() << ',' << fluid.frames();
                v(out, fluid.g);
                out << '\n';
            }
        };
        row(0);
        for (int k = 1; k <= steps; k++) {
            fsi.DoStepDynamics(short_step > 0 && k == 5 ? short_step : h);
            row(k);
        }
    }
    return 0;
}
CPP
fsi="$root/src/chrono_fsi"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DCH_API_COMPILE_FSI -I"$root/src" -I"$build" -I"$eigen" \
    "$tmp/main.cpp" "$fsi/ChFsiSystem.cpp" "$fsi/ChFsiInterface.cpp" "$fsi/ChFsiFluidSystem.cpp" \
    -o "$tmp/fsi" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/fsi" "$tmp/cases.txt" "$out/fsi-coupling.csv"
