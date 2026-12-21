#!/usr/bin/env bash
# Usage: bash euler-frame.sh BUILD OUT (shared Chrono_core with FEA).
# Case, step, time, four nodes (p, q, v, w_local, world support force,
# local support torque), then one block per member in insertion order
# (A and B reference quaternions, element rest and current quaternion,
# 12 end-load components, midpoint world position and orientation).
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
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
using namespace chrono;
using namespace chrono::fea;


int main() {
    std::cout << std::setprecision(17);
    auto xyz=[](const ChVector3d& p){std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();};
    auto quat=[](const ChQuaternion<>& q){
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
    };
    for (int trial : {0,1}) {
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
        std::array<Node,4> nodes{
            node(VNULL,QUNIT),
            node({.375,0,.0625},{.8,0,.6,0}),
            node({.5,.25,-.25},{.8,.6,0,0}),
            node({.25,-.25,-.125},{.8,0,0,-.6})};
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
        add(offset,1,2,VECT_Z);
        add(direct,3,1,VECT_X);
        if (trial) add(round,2,3,VECT_Z);
        sys.Add(mesh);
        auto ground=std::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        std::array<std::shared_ptr<ChLinkMateFix>,4> clamps;
        for (int i : {0,3}) {
            if (i && !trial) continue;
            auto clamp=std::make_shared<ChLinkMateFix>();
            clamp->Initialize(nodes[i],ground);
            sys.Add(clamp);
            clamps[i]=clamp;
        }
        for(int step=0;step<=64;++step) {
            if (!step) {
                sys.Setup();
                sys.Update();
            } else {
                nodes[2]->SetForce(step<=32 ? ChVector3d(1.,2.,-1.) : ChVector3d(-2.,-1.,.25));
                nodes[1]->SetTorque(step<=32 ? ChVector3d(.2,-.05,.125) : ChVector3d(-.125,.25,0));
                sys.DoStepDynamics(1./512);
            }
            if (step!=1 && step!=33 && step%8) continue;
            std::cout << trial << ',' << step << ',' << sys.GetChTime();
            for (size_t i=0;i<nodes.size();++i) {
                auto n=nodes[i];
                xyz(n->GetPos());
                quat(n->GetRot());
                xyz(n->GetPosDt());
                xyz(n->GetAngVelLocal());
                if (clamps[i]) {
                    auto reaction=clamps[i]->GetReaction1();
                    xyz(n->GetRot().Rotate(reaction.force));
                    xyz(reaction.torque);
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
                for(int j=0;j<12;++j) std::cout << ',' << f(j);
                ChVector3d p;
                ChQuaternion<> q;
                e->EvaluateSectionFrame(0.,p,q);
                xyz(p);
                quat(q);
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/euler-frame.csv"
awk -F, 'NF!=184+35*$1 || /nan|inf/ {exit 1} END {if (NR!=22) exit 1}' "$out/euler-frame.csv"
