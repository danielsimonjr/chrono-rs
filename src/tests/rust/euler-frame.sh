#!/usr/bin/env bash
# Usage: bash euler-frame.sh BUILD OUT (shared Chrono_core with FEA).
# Case, step, time, four nodes (p, q, v, w_local, world support force,
# local support torque), then one block per member in insertion order
# (A and B reference quaternions, element rest and current quaternion,
# 12 end-load components, midpoint world position and orientation).
# The driven frame appends two speed commands, actuator force, torque,
# total instantaneous power and cumulative end-step work.
# The hinged frame has five nodes and appends relative angle, speed, acceleration
# then the reaction on the second hinge node in world coordinates.
# Offset hinges append both world attachment positions plus the force
# and torque at each node origin, world axes throughout.
# The spring case also reports the outgoing RSDA angle, deformation,
# speed, torque and world axis, after the passive joint reactions.
# The stiff case appends 6x6 row-major K then R blocks for the two
# nodes' local rotational DOFs. Both use Chrono's KRM sign convention.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/euler.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
using namespace chrono;
using namespace chrono::fea;


// The stiff RSDA requires actual ChBody objects. Mirror the nodal
// poses on bodies outside the system. Both the residual and the KRM
// block then target the mesh variables without any extra mass or DOFs.
struct NodeBody final : ChBody {
    ChNodeFEAxyzrot& node;
    explicit NodeBody(ChNodeFEAxyzrot& n) : node(n) { Sync(); }
    void Sync() {
        SetCoordsys(node.GetCoordsys());
        SetCoordsysDt(node.GetCoordsysDt());
    }
    ChVariables& Variables() override { return node.Variables(); }
};

struct Probe final : ChSystemDescriptor {
    ChKRMBlock* block=nullptr;
    void InsertKRMBlock(ChKRMBlock* b) override { block=b; }
};

int main(int argc, char** argv) {
    if (argc!=7) return 1;
    std::ofstream driven(argv[1]), released(argv[2]), pivot(argv[3]), sprung(argv[4]), stiff(argv[6]);
    if (!driven || !released || !pivot || !sprung || !stiff) return 1;
    std::ostream* files[]={&std::cout,&std::cout,&driven,&released,&pivot,&sprung,&stiff};
    for (int trial=0;trial<=6;++trial) {
        std::ostream& out=*files[trial];
        out << std::setprecision(17);
        auto xyz=[&](const ChVector3d& p){out << ',' << p.x() << ',' << p.y() << ',' << p.z();};
        auto quat=[&](const ChQuaternion<>& q){
            out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        };
        ChSystemSMC sys;
        sys.SetNumThreads(1,1,1);
        sys.SetGravitationalAcceleration({0,0,-9.81});
        sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        auto mesh=std::make_shared<ChMesh>();
        using Node=std::shared_ptr<ChNodeFEAxyzrot>;
        auto node=[&](ChVector3d position, ChQuaternion<> q){
            auto n=std::make_shared<ChNodeFEAxyzrot>(ChFrame<>(position,q));
            mesh->AddNode(n);
            return n;
        };
        std::vector<Node> nodes{
            node(VNULL,QUNIT),
            node({.375,0,.0625},{.8,0,.6,0}),
            node({.5,.25,-.25},{.8,.6,0,0}),
            node({.25,-.25,-.125},{.8,0,0,-.6})};
        if (trial>=3) {
            ChVector3d end=trial>=4 ? ChVector3d(.4375,.0625,-.03125) : nodes[1]->GetPos();
            nodes.push_back(node(end,{.6,0,.8,0}));
        }
        auto round=std::make_shared<ChBeamSectionEulerSimple>();
        round->SetAsCircularSection(.035);
        round->SetDensity(1000.);
        round->SetYoungModulus(2e7);
        round->SetShearModulus(8e6);
        round->SetRayleighDamping(.002,.125);
        auto offset=std::make_shared<ChBeamSectionEulerAdvanced>();
        offset->SetAsRectangularSection(.04,.025);
        offset->SetDensity(1000.);
        offset->SetYoungModulus(2e7);
        offset->SetShearModulus(8e6);
        offset->SetRayleighDamping(.004,.5);
        offset->SetSectionRotation(.37);
        offset->SetCentroid(.004,-.007);
        offset->SetShearCenter(-.01,.003);
        auto direct=std::make_shared<ChBeamSectionEulerAdvancedGeneric>(
            18000.,1.2,1.35,2.5,.37,.004,-.007,-.01,.003,1.125,.00025,.007,-.004);
        direct->SetInertiaJxxPerUnitLengthInMassReference(.00025);
        direct->SetRayleighDamping(.003,.25);
        std::vector<std::shared_ptr<ChElementBeamEuler>> members;
        ChBuilderBeamEuler builder;
        auto add=[&](std::shared_ptr<ChBeamSectionEuler> section, int a,int b,ChVector3d up){
            builder.BuildBeam(mesh,section,1,nodes[a],nodes[b],up);
            members.push_back(builder.GetLastBeamElements()[0]);
        };
        add(round,0,1,VECT_Y);
        add(offset,trial>=3 ? 4 : 1,2,VECT_Z);
        add(direct,3,trial>=3 ? 4 : 1,VECT_X);
        if (trial) add(round,2,3,VECT_Z);
        sys.Add(mesh);
        auto ground=std::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        std::vector<std::shared_ptr<ChLink>> clamps(nodes.size());
        auto hinge=std::make_shared<ChLinkMateRevolute>();
        std::shared_ptr<NodeBody> a,b;
        auto spring=std::make_shared<ChLinkRSDA>();
        if (trial>=3) {
            ChVector3d point=trial>=4 ? ChVector3d(.34375,.09375,.03125) : nodes[1]->GetPos();
            hinge->Initialize(nodes[1],nodes[4],ChFramed(point,{.8,.6,0,0}));
            sys.Add(hinge);
            if (trial>=5) {
                spring->SetSpringCoefficient(trial==6 ? 64. : 8.);
                spring->SetDampingCoefficient(trial==6 ? 1.5 : .1875);
                spring->SetRestAngle(trial==6 ? 1./128 : .0625);
                spring->SetActuatorTorque(.125);
                a=std::make_shared<NodeBody>(*nodes[1]);
                b=std::make_shared<NodeBody>(*nodes[4]);
                spring->IsStiff(trial==6);
                spring->Initialize(a,b,ChFramed(point,{.8,.6,0,0}));
                sys.Add(spring);
            }
        }
        auto linear=std::make_shared<ChLinkMotorLinearSpeed>();
        auto rotary=std::make_shared<ChLinkMotorRotationSpeed>();
        auto translation=std::make_shared<ChFunctionConst>(0.);
        auto rotation=std::make_shared<ChFunctionConst>(0.);
        if (trial==2) {
            linear->SetSpeedFunction(translation);
            linear->SetAvoidPositionDrift(false);
            linear->Initialize(nodes[0],ground,ChFramed(nodes[0]->GetPos(),QUNIT));
            rotary->SetSpeedFunction(rotation);
            rotary->AvoidAngleDrift(false);
            rotary->Initialize(nodes[3],ground,ChFramed(nodes[3]->GetPos(),QuatFromAngleX(-CH_PI_2)));
            sys.Add(linear);
            sys.Add(rotary);
            clamps[0]=linear;
            clamps[3]=rotary;
        } else {
            for (int i : {0,3}) {
                if (i && (!trial || trial>=3)) continue;
                auto clamp=std::make_shared<ChLinkMateFix>();
                clamp->Initialize(nodes[i],ground);
                sys.Add(clamp);
                clamps[i]=clamp;
            }
        }
        double work=0.;
        for(int step=0;step<=64;++step) {
            auto incoming=nodes[3]->GetRot();
            const double v=step==0 ? 0. : step<=16 ? .125 : step<=32 ? -.25 : step<=48 ? 0. : .0625;
            const double w=step==0 ? 0. : step<=24 ? .5 : step<=40 ? -.75 : step<=56 ? .25 : 0.;
            translation->SetConstant(v);
            rotation->SetConstant(w);
            if (!step) {
                sys.Setup();
                sys.Update();
            } else {
                nodes[2]->SetForce(step<=32 ? ChVector3d(1.,2.,-1.) : ChVector3d(-2.,-1.,.25));
                nodes[1]->SetTorque(step<=32 ? ChVector3d(.2,-.05,.125) : ChVector3d(-.125,.25,0));
                sys.DoStepDynamics(1./512);
            }
            // Refresh after the solve, ready for sampling and the next step.
            if (trial>=5) {
                a->Sync();
                b->Sync();
                static_cast<ChLink&>(*spring).Update(sys.GetChTime(),UpdateFlags::UPDATE_ALL);
            }
            double power=0.;
            if (trial==2) {
                power=linear->GetMotorForce()*linear->GetMotorPosDt()
                      + rotary->GetMotorTorque()*rotary->GetMotorAngleDt();
                work+=power/512;
            } else if (trial<3 && step!=1 && step!=33 && step%8) continue;
            out << trial << ',' << step << ',' << sys.GetChTime();
            for (size_t i=0;i<nodes.size();++i) {
                auto n=nodes[i];
                xyz(n->GetPos());
                quat(n->GetRot());
                xyz(n->GetPosDt());
                xyz(n->GetAngVelLocal());
                if (clamps[i]) {
                    auto reaction=clamps[i]->GetReaction1();
                    if (trial==2) {
                        // GetReaction1 is at the current motor frame. The
                        // velocity equation used the incoming nodal frame.
                        auto q=clamps[i]->GetFrame1Abs().GetRot();
                        xyz(q.Rotate(reaction.force));
                        auto t=q.Rotate(reaction.torque);
                        xyz(i==3 ? incoming.RotateBack(t) : t);
                    } else {
                        xyz(n->GetRot().Rotate(reaction.force));
                        xyz(reaction.torque);
                    }
                } else {
                    xyz(VNULL);
                    xyz(VNULL);
                }
            }
            for (auto& e: members) {
                quat(e->GetNodeAreferenceRot());
                quat(e->GetNodeBreferenceRot());
                quat(e->GetRefRotation());
                quat(e->GetAbsoluteRotation());
                ChVectorDynamic<> f(12);
                e->ComputeInternalForces(f);
                for(int j=0;j<12;++j) out << ',' << f(j);
                ChVector3d p;
                ChQuaternion<> q;
                e->EvaluateSectionFrame(0.,p,q);
                xyz(p);
                quat(q);
            }
            if (trial==2) {
                out << ',' << v << ',' << w << ',' << linear->GetMotorForce() << ','
                    << rotary->GetMotorTorque() << ',' << power << ',' << work;
            }
            if (trial>=3) {
                auto reaction=hinge->GetReaction2();
                auto q=hinge->GetFrame2Abs().GetRot();
                out << ',' << hinge->GetRelativeAngle() << ',' << hinge->GetRelativeAngleDt() << ',' << hinge->GetRelativeAngleDt2();
                xyz(q.Rotate(reaction.force));
                xyz(q.Rotate(reaction.torque));
                if (trial>=4) {
                    auto report=[&](Node n, const ChFramed& marker, const ChWrenchd& load){
                        xyz(marker.GetPos());
                        auto at_node=n->TransformWrenchParentToLocal(marker.TransformWrenchLocalToParent(load));
                        xyz(n->GetRot().Rotate(at_node.force));
                        xyz(n->GetRot().Rotate(at_node.torque));
                    };
                    report(nodes[1],hinge->GetFrame1Abs(),hinge->GetReaction1());
                    report(nodes[4],hinge->GetFrame2Abs(),reaction);
                }
            }
            if (trial>=5) {
                out << ',' << spring->GetAngle() << ',' << spring->GetDeformation()
                    << ',' << spring->GetVelocity() << ',' << spring->GetTorque();
                xyz(spring->GetFrame1Abs().GetRot().GetAxisZ());
            }
            if (trial==6) {
                Probe probe;
                auto& link=static_cast<ChLink&>(*spring);
                link.InjectKRMMatrices(probe);
                if (!probe.block) return 1;
                for (int i=0;i<2;++i) {
                    link.LoadKRMMatrices(1-i,i,0.);
                    const auto& matrix=probe.block->GetMatrix();
                    for (int r : {3,4,5,9,10,11}) for (int c : {3,4,5,9,10,11}) out << ',' << matrix(r,c);
                }
            }
            out << '\n';
        }
    }

    // A separate kinematic probe exercises winding past a full turn in
    // both directions without any adapter or beam dynamics. Only A
    // rotates, about the same X axis as the corresponding beam fixture.
    std::ofstream winding(argv[5]);
    if (!winding) return 1;
    winding << std::setprecision(17);
    auto a=std::make_shared<ChBody>(), b=std::make_shared<ChBody>();
    auto link=std::make_shared<ChLinkRSDA>();
    link->Initialize(a,b,ChFramed(VNULL,QuatFromAngleY(CH_PI_2)));
    link->SetSpringCoefficient(2.);
    link->SetDampingCoefficient(.125);
    link->SetRestAngle(-.25);
    link->SetActuatorTorque(.5);
    double theta=0.;
    for (int step=1;step<=120;++step) {
        double speed=step<=40 ? 8. : -8.;
        theta+=speed/32.;
        a->SetRot(QuatFromAngleX(theta));
        a->SetAngVelLocal({speed,0,0});
        static_cast<ChLink&>(*link).Update(step/32.,UpdateFlags::UPDATE_ALL);
        winding << step << ',' << speed << ',' << link->GetAngle() << ',' << link->GetDeformation()
                << ',' << link->GetVelocity() << ',' << link->GetTorque() << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out/euler-support.csv" "$out/euler-hinge.csv" "$out/euler-pivot.csv" "$out/euler-spring.csv" "$out/euler-winding.csv" "$out/euler-stiff.csv" > "$out/euler-frame.csv"
awk -F, 'NF!=184+35*$1 || /nan|inf/ {exit 1} END {if (NR!=22) exit 1}' "$out/euler-frame.csv"
awk -F, 'NF!=225 || /nan|inf/ {exit 1} END {if (NR!=65) exit 1}' "$out/euler-support.csv"
awk -F, 'NF!=247 || /nan|inf/ {exit 1} END {if (NR!=65) exit 1}' "$out/euler-hinge.csv"
awk -F, 'NF!=265 || /nan|inf/ {exit 1} END {if (NR!=65) exit 1}' "$out/euler-pivot.csv"
awk -F, 'NF!=272 || /nan|inf/ {exit 1} END {if (NR!=65) exit 1}' "$out/euler-spring.csv"
awk -F, 'NF!=6 || /nan|inf/ {exit 1} END {if (NR!=120) exit 1}' "$out/euler-winding.csv"
awk -F, 'NF!=344 || /nan|inf/ {exit 1} END {if (NR!=65) exit 1}' "$out/euler-stiff.csv"
