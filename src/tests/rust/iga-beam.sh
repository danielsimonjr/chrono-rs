#!/usr/bin/env bash
# Usage: bash iga-beam.sh BUILD OUT with Chrono_core.
# Rows: trial, step, node count, integration points, rest length, mass,
# 13 inputs/node (position, quaternion, velocity, local spin), 6 internal
# loads/node, 12 values/point (strain6, stress6), then SaveInternalState.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/iga.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChElementBeamIGA.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/input_output/ChCheckpointBlock.h"
using namespace chrono;
using namespace chrono::fea;

int main() {
    std::cout << std::setprecision(17);
    auto vec=[](ChVector3d v){std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();};
    for (int trial=0;trial<5;++trial) {
        ChElementBeamIGA::add_gyroscopic_terms = trial!=0;
        ChElementBeamIGA::lumped_mass = trial!=2;
        int n=std::min(4,trial+2);
        ChMesh mesh;
        auto beam=std::make_shared<ChElementBeamIGA>();
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
        for (int i=0;i<n;++i) {
            double s=double(i)/(n-1);
            ChQuaternion<> q;
            q.SetFromRotVec({.07*s,-.15*s*s,.12*s});
            auto node=std::make_shared<ChNodeFEAxyzrot>(
                ChFrame<>(ChVector3d(s,.08*s*s,-.05*s),q));
            nodes.push_back(node);
            mesh.AddNode(node);
        }
        std::vector<double> knots(2*n,0.);
        for (int i=n;i<2*n;++i) knots[i]=1.;
        if (trial==1) knots={-2,-1,0,1,2,2};
        if (trial==2) knots={0,1,2,2,4,5,6,7};
        if (trial==3) {
            beam->SetNodesCubic(nodes[0],nodes[1],nodes[2],nodes[3],0,0,0,0,1,1,1,1);
        } else {
            beam->SetNodesGenericOrder(nodes,knots,n-1);
        }
        if (trial==2) beam->SetIntegrationPoints(4,4);
        if (trial==4) beam->SetIntegrationPoints(3,3);
        auto k=std::make_shared<ChElasticityCosseratGeneric>();
        k->Ematrix().setZero();
        for (int i=0;i<6;++i) k->Ematrix()(i,i)=(64+32*i)*(trial==4 ? 512 : 1);
        auto m=std::make_shared<ChInertiaCosseratMassref>(7,-.04,.1,-.56,.35,.09);
        auto r=std::make_shared<ChDampingCosseratLinear>();
        r->SetDampingCoefficientsRe({1,2,3});
        r->SetDampingCoefficientsRk({.25,.375,.5});
        auto p=trial==4 ? std::make_shared<ChPlasticityCosseratLumped>() : nullptr;
        beam->SetSection(std::make_shared<ChBeamSectionCosserat>(m,k,p,r));
        mesh.AddElement(beam);
        mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        int step=0;
        for (double level:{0.,1.,2.,3.,1.,0.,-1.,-2.,-3.,0.,2.}) {
            int points=beam->GetStrainE().size();
            std::cout << trial << ',' << step << ',' << n << ',' << points << ','
                      << beam->GetRestLength() << ',' << beam->GetMass();
            for (int i=0;i<n;++i) {
                auto node=nodes[i];
                double s=double(i)/(n-1), a=level*s, speed=step==0 ? 0 : (step<5 ? 1. : -.75);
                auto x0=node->GetX0();
                auto x=x0.GetPos()+ChVector3d(.015625*a*s,.01875*a,-.025*a*s);
                ChQuaternion<> dq;
                dq.SetFromRotVec({.032*a,-.015*a,.022*a*s});
                auto q=x0.GetRot()*dq;
                ChVector3d v=speed*ChVector3d(.125*s, .2*s*s,-.25*s);
                ChVector3d w=speed*ChVector3d(1.-s, .25+s*s, -.75*s);
                node->SetPos(x);
                node->SetRot(q);
                node->SetPosDt(v);
                node->SetAngVelLocal(w);
                vec(x);
                for (int j=0;j<4;++j) std::cout << ',' << q[j];
                vec(v); vec(w);
            }
            ChVectorDynamic<> Fi(n*6);
            beam->ComputeInternalForces(Fi);
            for (int i=0;i<n*6;++i) std::cout << ',' << Fi(i);
            for (int i=0;i<points;++i) {
                vec(beam->GetStrainE()[i]); vec(beam->GetStrainK()[i]);
                vec(beam->GetStressN()[i]); vec(beam->GetStressM()[i]);
            }
            beam->EleDoIntegration();
            ChCheckpointWriter writer;
            beam->SaveInternalState(writer);
            for (const auto& item:writer.GetEntries()) std::cout << ',' << item.value;
            std::cout << '\n';
            ++step;
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/iga-beam.csv"
awk -F, 'NF!=7+19*$3+12*$4+($1==4?26*$4:0) || /nan|inf/ {exit 1} END {if (NR!=55) exit 1}' "$out/iga-beam.csv"
