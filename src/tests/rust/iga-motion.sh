#!/usr/bin/env bash
# Usage: bash iga-motion.sh BUILD OUT with shared Chrono_core.
# Rows: trial, step, time, n, n*13(p,q,velocity,spin), clamp force/torque.
# Plastic trial 3 also reports the six Gauss-point flow accumulators.
# iga-curve.csv contains the same fields for a spline with atomic and line loads.
# iga-project.csv contains step, element, eta, pose, reference Jacobians
# for line and volume, and 24 projected force and torque components.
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
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChLoadsBeam.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
using namespace chrono;
using namespace chrono::fea;

int main(int argc, char** argv) {
    if (argc!=3) return 1;
    std::ofstream curve(argv[1]), project(argv[2]);
    curve << std::setprecision(17);
    project << std::setprecision(17);
    if (!curve || !project) return 1;
    std::cout << std::setprecision(17);
    for (int trial=0; trial<5; ++trial) {
        auto& out=trial==4 ? curve : std::cout;
        const auto xyz = [&](ChVector3d v){out << ',' << v.x() << ',' << v.y() << ',' << v.z();};
        ChSystemSMC sys;
        sys.SetNumThreads(1,1,1);
        sys.SetGravitationalAcceleration({0,0,-9.81});
        sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        ChElementBeamIGA::Delta=1e-6;
        ChElementBeamIGA::lumped_mass=trial!=2;
        auto mesh=std::make_shared<ChMesh>();
        auto k=std::make_shared<ChElasticityCosseratGeneric>();
        k->Ematrix().setZero();
        k->Ematrix().diagonal()<<4000.,1200.,1050.,10.,15.,20.;
        auto m=std::make_shared<ChInertiaCosseratMassref>(2.,-.01,.02,-.3,.025,.04);
        auto r=std::make_shared<ChDampingCosseratLinear>();
        r->SetDampingCoefficientsRe({2,3,5});
        r->SetDampingCoefficientsRk({.125,.25,.375});
        std::shared_ptr<ChPlasticityCosseratLumped> law;
        if (trial==3) {
            law=std::make_shared<ChPlasticityCosseratLumped>();
            law->n_yeld_My=std::make_shared<ChFunctionConst>(.5);
        }
        auto section=std::make_shared<ChBeamSectionCosserat>(m,k,law,r);
        ChBuilderBeamIGA builder;
        int spans=trial==0?1:3;
        int degree=trial==1?2:3;
        if (trial==4) {
            std::vector<ChVector3d> controls={{0,0,0},{.25,.125,0},{.375,.375,.125},
                                              {.625,.25,.375},{.75,0,.25},{1.,-.125,.25}};
            ChVectorDynamic<> knots(10);
            knots << -1,-1,-1,-1,.25,2,3,3,3,3;
            ChLineBSpline spline(degree,controls,&knots);
            builder.BuildBeam(mesh,section,spline,VECT_Z);
        } else {
            builder.BuildBeam(mesh,section,spans,VNULL,VECT_X,VECT_Y,degree);
        }
        if (trial==2)
            for (auto& element:builder.GetLastBeamElements())
                element->SetIntegrationPoints(4,4);
        auto& nodes=builder.GetLastBeamNodes();
        sys.Add(mesh);
        auto ground=std::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        auto clamp=std::make_shared<ChLinkMateFix>();
        clamp->Initialize(nodes.front(),ground);
        sys.Add(clamp);
        auto& elements=builder.GetLastBeamElements();
        if (trial==4) {
            auto loads=std::make_shared<ChLoadContainer>();
            auto point=std::make_shared<ChLoadBeamWrench>(elements[1]);
            point->GetLoader()->SetApplication(-.375);
            point->GetLoader()->SetForce({-.75,.5,-1.25});
            point->GetLoader()->SetTorque({.125,.25,-.0625});
            loads->Add(point);
            auto line=std::make_shared<ChLoadBeamWrenchDistributed>(elements[2]);
            line->GetLoader()->SetForcePerUnit({2.,-4.,.5});
            line->GetLoader()->SetTorquePerUnit({-.25,.375,.125});
            loads->Add(line);
            sys.Add(loads);
        }
        sys.Setup();
        sys.Update();
        for (int step=1;step<=64;++step) {
            nodes.back()->SetForce(step<=32 ? ChVector3d(1,2,-3) : ChVector3d(-2,-1,4));
            nodes.back()->SetTorque(step<=32 ? ChVector3d(.2,-.05,.125) : ChVector3d(-.125,.25,0));
            sys.DoStepDynamics(1./512);
            if (step!=1 && step!=33 && step%4) continue;
            if (trial==4 && (step==1 || step==32 || step==64)) {
                for (int i=0;i<3;++i) for (double eta:{-1.,-.375,0.,.625,1.}) {
                    auto e=elements[i];
                    ChVector3d p;
                    ChQuaternion<> q;
                    e->EvaluateSectionFrame(eta,p,q);
                    ChVectorDynamic<> F(6), Q(24), Qv(24);
                    F << -.75,.5,-1.25,.125,.25,-.0625;
                    double jac,volume;
                    e->ComputeNF(eta,Q,jac,F,nullptr,nullptr);
                    e->ComputeNF(eta,.5,-.25,Qv,volume,F,nullptr,nullptr);
                    if ((Q-Qv).squaredNorm()!=0) return 1;
                    project << step << ',' << i << ',' << eta << ',' << p.x() << ',' << p.y() << ',' << p.z();
                    for(int j=0;j<4;++j) project << ',' << q[j];
                    project << ',' << jac << ',' << volume;
                    for(int j=0;j<24;++j) project << ',' << Q(j);
                    project << '\n';
                }
            }
            out << trial << ',' << step << ',' << sys.GetChTime() << ',' << nodes.size();
            for (auto& node:nodes) {
                xyz(node->GetPos());
                for(int j=0;j<4;++j) out << ',' << node->GetRot()[j];
                xyz(node->GetPosDt());
                xyz(node->GetAngVelLocal());
            }
            auto reaction=clamp->GetReaction1();
            xyz(nodes.front()->GetRot().Rotate(reaction.force));
            xyz(reaction.torque);
            if (law)
                for (auto& e:builder.GetLastBeamElements())
                    for (auto& gp:e->GetPlasticData())
                        out << ',' << gp->p_strain_acc;
            out << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out/iga-curve.csv" "$out/iga-project.csv" > "$out/iga-motion.csv"
awk -F, 'NF!=10+13*$4+($1==3?6:0) || /nan|inf/ {exit 1} END {if (NR!=72) exit 1}' "$out/iga-motion.csv"
awk -F, 'NF!=88 || /nan|inf/ {exit 1} END {if (NR!=18) exit 1}' "$out/iga-curve.csv"
awk -F, 'NF!=36 || /nan|inf/ {exit 1} END {if (NR!=45) exit 1}' "$out/iga-project.csv"
