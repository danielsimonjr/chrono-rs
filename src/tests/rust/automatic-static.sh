#!/usr/bin/env bash
# Usage: bash automatic-static.sh BUILD OUT (FEA-enabled Chrono_core).
# automatic-static.csv columns: model, iteration budget, solves, setups,
# convergence, imposed Ct xyz, position, velocity and acceleration of both
# active nodes, and the constraint reaction on the first active node.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/tetra.cpp" <<'CPP'
#include <array>
#include <sstream>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChLinkNodeNode.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChStaticAnalysis.h"

using namespace chrono;
using namespace chrono::fea;

// Inject only the constant partial time derivative of the constraint,
// as for C(x,t) = x3 - x4 + Ct*t at t=0. The base link supplies all
// Jacobians, position constraints and reaction handling. Chrono performs
// every derivative, position and multiplier solve.
class PrescribedRate : public ChLinkNodeNode {
  public:
    ChVector3d ct;
    void IntLoadConstraint_Ct(const unsigned int off, ChVectorDynamic<>& Qc,
                              const double c, const double c_vel) override {
        if (!IsActive()) return;
        Qc(off)+=c*ct.x();
        Qc(off+1)+=c*ct.y();
        Qc(off+2)+=c*ct.z();
    }
};

void run(int model,int limit) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetNumThreads(1,1,1);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto mesh=std::make_shared<ChMesh>();
    const ChVector3d initial[]={VNULL,VECT_X,VECT_Y,VECT_Z,VECT_Z};
    std::array<std::shared_ptr<ChNodeFEAxyz>,5> nodes;
    for (int i=0;i<5;++i) {
        nodes[i]=std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetFixed(i<3);
        nodes[i]->SetMass(i==4?2.:0.);
        mesh->AddNode(nodes[i]);
    }
    for (int i=3;i<=(model==0?3:4);++i) {
        auto material=std::make_shared<ChContinuumElastic>();
        material->SetYoungModulus(i==3?400.:240.);
        material->SetPoissonRatio(.25);
        material->SetDensity(i==3?16.:8.);
        material->SetRayleighDampingAlpha(model==2?.3:0.);
        material->SetRayleighDampingBeta(model==2?.015:0.);
        auto tetra=std::make_shared<ChElementTetraCorot_4>();
        tetra->SetNodes(nodes[0],nodes[1],nodes[2],nodes[i]);
        tetra->SetMaterial(material);
        mesh->AddElement(tetra);
    }
    sys.Add(mesh);
    auto link=std::make_shared<PrescribedRate>();
    link->ct=model==3?VNULL:ChVector3d(.4,-.15,.2);
    if (!link->Initialize(nodes[3],nodes[4]))
        throw std::runtime_error("Unable to attach tips");
    sys.AddLink(link);
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
    nodes[1]->SetPos({.8,.6,0.});
    nodes[2]->SetPos({-.6,.8,0.});
    nodes[3]->SetPos({.035,-.025,.95});
    nodes[4]->SetPos({-.01,.01,1.02});
    nodes[3]->SetPosDt({.5,-1.,.25});
    nodes[4]->SetPosDt({-.5,.2,1.});
    nodes[3]->SetForce({1.,-1.,.25});
    nodes[4]->SetForce({.5,1.,-.25});
    ChStaticNonLinearRheonomicAnalysis analysis;
    analysis.SetMaxIterations(limit);
    if (limit==20) analysis.SetResidualTolerance(1e-9);
    analysis.SetAutomaticSpeedAndAccelerationComputation(true);
    analysis.SetVerbose(true);
    std::ostringstream log;
    auto out=std::cout.rdbuf(log.rdbuf());
    bool success=sys.DoStaticAnalysis(analysis);
    std::cout.rdbuf(out);
    if (!success || !analysis.GetStatePos().allFinite() || !analysis.GetLagrangeMultipliers().allFinite())
        throw std::runtime_error("Invalid automatic rheonomic state");
    bool converged=log.str().find("Newton procedure converged")!=std::string::npos;
    std::cout << model << ',' << limit << ',' << sys.GetSolverSolveCount()
              << ',' << sys.GetSolverSetupCount() << ',' << converged;
    auto xyz=[](const ChVector3d& v) {
        if (!v.eigen().allFinite()) throw std::runtime_error("Invalid vector");
        std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    xyz(link->ct);
    for (int i:{3,4}) xyz(nodes[i]->GetPos());
    for (int i:{3,4}) xyz(nodes[i]->GetPosDt());
    for (int i:{3,4}) xyz(nodes[i]->GetPosDt2());
    xyz(link->GetReactionOnNode1());
    std::cout << '\n';
}

int main(){
    std::cout << std::setprecision(17);
    for (int model=0;model<4;model++)
        for (int limit:{1,2,5,9,20}) run(model,limit);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$out/tetra" > "$out/automatic-static.csv"
