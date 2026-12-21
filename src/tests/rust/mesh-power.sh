#!/usr/bin/env bash
# bash mesh-power.sh BUILD OUT [--group]
# Contact power from ChContactContainer after each NSC solve. Positive
# values add energy to a body. Check net forces against GetContactForce().
# --group adds a second tip, edits live masks and checks the power from
# GetContactTorque() separately from direct rolling and spinning couples.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ $(setting CH_USE_BULLET_DOUBLE) != OFF ]]; then
    echo 'Use a build with CH_USE_BULLET_DOUBLE=OFF' >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-power.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChSystemNSC.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace chrono;
void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}


struct Meter {
    double pf = 0, pt = 0, wf = 0, wt = 0;
    void sample(double dt) {
        wf += dt * pf;
        wt += dt * pt;
        for (auto w : {pf+pt, pf, pt, wf+wt, wf, wt})
            std::cout << ',' << w;
        pf = pt = 0;
    }
};

struct Witness {
    ChVector3d force, torque;
    int idx;
    double pa, pb, normal, sliding, rolling, spinning;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChBody *plate, *tip, *second;
    Meter ma, mb1, mb2;
    std::vector<Witness> hits;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& force, const ChVector3d& torque,
                         ChContactable* first, ChContactable* other, int) override {
        const bool forward = first == plate;
        const bool extra = (forward ? other : first) == second;
        auto upper = extra ? second : tip;
        auto& mb = extra ? mb2 : mb1;
        const double sign = forward ? 1. : -1.;
        const ChVector3d f = (plane * force) * sign;
        const ChVector3d t = (plane * torque) * sign;
        auto n = plane.GetAxisX().GetNormalized() * sign;
        auto wa = plate->GetAngVelParent(), wb = upper->GetAngVelParent();
        auto va = plate->GetPosDt() + Vcross(wa, (forward?a:b)-plate->GetPos());
        auto vb = upper->GetPosDt() + Vcross(wb, (forward?b:a)-upper->GetPos());
        ma.pf -= Vdot(f, va);
        ma.pt -= Vdot(t, wa);
        mb.pf += Vdot(f, vb);
        mb.pt += Vdot(t, wb);
        auto vn = n * Vdot(vb-va,n);
        auto wn = n * Vdot(wb-wa,n);
        Witness w{f, t, extra ? 3 : 2, -Vdot(f,va)-Vdot(t,wa), Vdot(f,vb)+Vdot(t,wb),
                  Vdot(f,vn), Vdot(f,vb-va-vn), Vdot(t,wb-wa-wn), Vdot(t,wn)};
        if (std::abs(w.pa+w.pb-w.normal-w.sliding-w.rolling-w.spinning) > 1e-10)
            throw std::runtime_error("power imbalance");
        hits.push_back(w);
        return true;
    }
};

void run(bool resistance, bool group) {
    const double dt = 1./1024;
    ChSystemNSC sys;
    sys.SetMaxPenetrationRecoverySpeed(.01);
    sys.SetSolverType(ChSolver::Type::PSOR);
    auto solver = sys.GetSolver()->AsIterative();
    solver->SetMaxIterations(group ? 12 : 50);
    solver->SetTolerance(0);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(.125f);
    material->SetRestitution(0);
    if (resistance || group) {
        material->SetRollingFriction(1.f/32);
        material->SetSpinningFriction(1.f/64);
    }
    auto sliding = std::make_shared<ChContactMaterialNSC>();
    sliding->SetFriction(.125f);
    sliding->SetRestitution(0);
    auto ground = std::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto make_body = [&](bool lower, bool extra=false) {
        auto body = std::make_shared<ChBody>();
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        if (lower) {
            body->SetMass(5);
            body->SetInertiaXX({1,1,1});
            mesh->GetCoordsVertices() = {{-2,-2,0},{2,-2,0},{0,2,0}};
        } else {
            body->SetMass(3);
            body->SetInertiaXX({1,1,1});
            mesh->GetCoordsVertices() = {{.0625,0,0},{-.2,.2,.25},{.2,.2,.25}};
            body->SetAngVelParent({.5,1,2});
            body->SetPos({-.0625,0,.0625-dt});
            body->SetPosDt({.125,.125,-.125});
        }
        if (group && !lower) {
            body->SetPos({-.0625,extra ? .5 : -.5,.0625-4*dt});
            if (extra) {
                body->SetMass(4);
                body->SetPosDt({-.125,.25,-.25});
                body->SetAngVelParent({-.5,.75,-1.25});
            }
        }
        auto surface = group && !lower && !extra && !resistance ? sliding : material;
        mesh->GetIndicesVertices()={{0,1,2}};
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(surface,mesh,false,false,1./32));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        return body;
    };
    auto plate = make_body(true);
    auto tip = make_body(false);
    sys.AddBody(plate);
    sys.AddBody(tip);
    auto second = group ? make_body(false,true) : nullptr;
    if (second) sys.AddBody(second);
    ChFramed mount(VNULL, ChQuaterniond(.5,.5,.5,.5));  // local Z along X
    auto guide = std::make_shared<ChLinkLockPrismatic>();
    guide->Initialize(plate,ground,mount);
    sys.AddLink(guide);
    auto drive = std::make_shared<ChLinkMotorLinearSpeed>();
    auto command = std::make_shared<ChFunctionConst>(0.);
    drive->SetSpeedFunction(command);
    drive->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
    drive->SetAvoidPositionDrift(false);
    drive->Initialize(plate,ground,mount);
    sys.AddLink(drive);
    auto report = std::make_shared<Report>();
    report->plate=plate.get();
    report->tip=tip.get();
    report->second=second.get();
    auto id = tip->AddAccumulator();
    auto extra = second ? second->AddAccumulator() : 0;
    double motor_work=0;
    for (int step=1;step<=40;++step) {
        double speed=step<=8 ? .5 : step<=16 ? -.75 : step<=24 ? .25 : 0.;
        double load=step<=28 ? -96. : 1024.;
        command->SetConstant(speed);
        tip->EmptyAccumulator(id);
        tip->AccumulateForce(id,{0,0,load},tip->GetPos(),false);
        if (second) {
            if (step==5 || step==18) tip->GetCollisionModel()->SetFamilyMask(0);
            if (step==8 || step==19) tip->GetCollisionModel()->SetFamilyMask(0x7fff);
            if (step==27 || step==30) second->GetCollisionModel()->SetFamilyMask(step==27 ? 0 : 0x7fff);
            second->EmptyAccumulator(extra);
            second->AccumulateForce(extra,{0,0,step<=32 ? -256. : 1024.},second->GetPos(),false);
        }
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        report->hits.clear();
        sys.GetContactContainer()->ReportAllContacts(report);
        double power = drive->GetMotorForce()*drive->GetMotorPosDt();
        motor_work += dt * power;
        std::cout << resistance << ',' << step << ',' << speed << ',' << load
                  << ',' << report->hits.size() << ',' << drive->GetMotorForce()
                  << ',' << drive->GetMotorPosDt() << ',' << power << ',' << motor_work;
        for (auto body : {plate,tip,second}) {
            if (!body) continue;
            xyz(body->GetPos()); xyz(body->GetPosDt()); xyz(body->GetAngVelParent());
            xyz(body->GetContactForce());
            if (group) {
                // GetContactTorque() includes the force moments at updated
                // COMs. ReportAllContacts supplies the additional couples.
                xyz(body->GetContactTorque());
                ChVector3d couple(0);
                for (const auto& h : report->hits) {
                    if (body==plate) couple -= h.torque;
                    else if (body==(h.idx==2 ? tip : second)) couple += h.torque;
                }
                xyz(couple);
                const auto& meter = body == plate ? report->ma : body == tip ? report->mb1 : report->mb2;
                double pf = Vdot(body->GetContactForce(), body->GetPosDt()) +
                            Vdot(body->GetContactTorque(), body->GetAngVelParent());
                double pt = Vdot(couple, body->GetAngVelParent());
                if (std::abs(pf - meter.pf) > 1e-10 || std::abs(pt - meter.pt) > 1e-10)
                    throw std::runtime_error("wrench power mismatch");
            }
        }
        report->ma.sample(dt);
        report->mb1.sample(dt);
        if (group) report->mb2.sample(dt);
        ChVector3d total(0);
        for (const auto& h : report->hits) {
            if(group) std::cout << ',' << h.idx;
            xyz(h.force); xyz(h.torque);
            total += h.force;
            for (auto w : {h.pa,h.pb,h.normal,h.sliding,h.rolling,h.spinning})
                std::cout << ',' << w;
        }
        if ((total-tip->GetContactForce()-(group ? second->GetContactForce() : VNULL)).Length() > 1e-10 ||
            (total+plate->GetContactForce()).Length() > 1e-10)
            throw std::runtime_error("reaction imbalance");
        std::cout << '\n';
    }
}
int main(int argc, char**) {
    std::cout << std::setprecision(17);
    run(false,argc>1);
    run(true,argc>1);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
case "${3:-}" in
    "") "$tmp/reference" > "$out/cpp.csv" ;;
    --group) "$tmp/reference" --group > "$out/cpp.csv" ;;
    *) exit 2 ;;
esac
