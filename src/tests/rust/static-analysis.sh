#!/usr/bin/env bash
# Usage: bash static-analysis.sh BUILD OUT (FEA-enabled Chrono_core)
# Tied flag, method, load case, limit, solves, setups, time, loads xyz,
# tip and optional point xyz, link reaction on tip, active velocities.
# The untied case emits zeros for the absent point and reaction.
# Optional --incremental emits tied, case, load increment, scale, maximum
# Newton iterations and increments, solves, setups, halvings, convergence,
# both load vectors, positions and reaction. Absent point fields are zero.
# Optional --rheonomic emits tied, case, iteration, end flag, iteration
# limit, cumulative solves, setups, convergence, angular speed, both positions,
# velocities, accelerations and the tip reaction at each callback and exit.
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

using Incremental = ChStaticNonLinearAnalysisIncremental;

struct Loads : Incremental::LoadIncrementCallback {
    ChSystemSMC* sys;
    std::shared_ptr<ChNodeFEAxyz> tip, point;
    int scenario;
    unsigned int solves = 0, setups = 0;
    std::ostringstream log, warnings, rows;
    ChVector3d tip_force, point_force;

    void record(int i, Incremental* analysis) {
        const auto& x = analysis->GetStatePos();
        const auto& l = analysis->GetLagrangeMultipliers();
        if (!x.allFinite() || !l.allFinite() || x.size()!=(point?6:3) || l.size()!=(point?3:0))
            throw std::runtime_error("Invalid active state");
        auto end = sys->GetSolverSolveCount();
        auto built = sys->GetSolverSetupCount();
        auto text = warnings.str();
        int reductions=0;
        for (size_t pos=0; (pos=text.find("Diverges!",pos))!=std::string::npos; ++pos)
            ++reductions;
        bool converged = log.str().find("Newton procedure converged")!=std::string::npos;
        rows << std::setprecision(17) << bool(point) << ',' << scenario << ',' << i << ','
             << double(i+1)/analysis->GetIncrementalSteps() << ',' << analysis->GetMaxIterations()
             << ',' << analysis->GetIncrementalSteps() << ',' << end-solves << ',' << built-setups
             << ',' << reductions << ',' << converged;
        for (auto f : {tip_force,point_force}) rows << ',' << f.x() << ',' << f.y() << ',' << f.z();
        for (int j=0;j<6;j++) rows << ',' << (j<x.size()?x[j]:0.);
        for (int j=0;j<3;j++) rows << ',' << (j<l.size()?l[j]:0.);
        rows << '\n';
        solves=end;
        setups=built;
        log.str("");
        warnings.str("");
    }

    void OnLoadScaling(const double scale, const int i, Incremental* analysis) override {
        if (i) record(i-1,analysis);
        if (scale != double(i+1)/analysis->GetIncrementalSteps())
            throw std::runtime_error("Unexpected load scaling");
        double offset=scenario==6 ? analysis->GetStatePos()[0] : 0.;
        point_force = point ? scale*ChVector3d(.5,1.,.25) : VNULL;
        tip_force = scale*ChVector3d(3.+offset,-2.,1.)-point_force;
        tip->SetForce(tip_force);
        if (point) point->SetForce(point_force);
    }
};

using Rheonomic = ChStaticNonLinearRheonomicAnalysis;

struct Rotation : Rheonomic::IterationCallback {
    ChSystemSMC* sys;
    std::shared_ptr<ChNodeFEAxyz> tip, point;
    int scenario;
    double omega;
    int calls=0;
    int limit=0;
    ChVector3d reaction=VNULL;
    std::ostringstream rows;

    void record(int i, bool final, bool converged) {
        rows << std::setprecision(17) << bool(point) << ',' << scenario << ',' << i << ',' << final
             << ',' << limit << ',' << sys->GetSolverSolveCount() << ',' << sys->GetSolverSetupCount()
             << ',' << converged << ',' << omega;
        auto xyz=[&](const ChVector3d& v){ rows << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        xyz(tip->GetPos()); xyz(point?point->GetPos():VNULL);
        xyz(tip->GetPosDt()); xyz(point?point->GetPosDt():VNULL);
        xyz(tip->GetPosDt2()); xyz(point?point->GetPosDt2():VNULL);
        xyz(reaction);
        rows << '\n';
    }

    void OnIterationBegin(const int i, Rheonomic* analysis) override {
        if (i!=calls++) throw std::runtime_error("Unexpected iteration");
        limit=analysis->GetMaxIterations();
        const auto& x=analysis->GetStatePos();
        const auto& l=analysis->GetLagrangeMultipliers();
        if (!x.allFinite() || !l.allFinite() || x.size()!=(point?6:3) || l.size()!=(point?3:0))
            throw std::runtime_error("Invalid rheonomic state");
        for (auto node : {tip,point}) {
            if (!node) continue;
            const auto& p=node->GetPos();
            node->SetPosDt({omega*p.z(),0.,-omega*p.x()});
            node->SetPosDt2({-omega*omega*p.x(),0.,-omega*omega*p.z()});
        }
        if (point) reaction={l[0],l[1],l[2]};
        record(i,false,false);
    }
};

void run(bool tied, int method, bool incremental=false, bool rheonomic=false) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetNumThreads(1, 1, 1);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto mesh = std::make_shared<ChMesh>();
    auto material = std::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(400.);
    material->SetPoissonRatio(.25);
    material->SetDensity(16.);
    material->SetRayleighDampingAlpha(0.);
    material->SetRayleighDampingBeta(0.);
    const ChVector3d initial[] = {VNULL, VECT_X, VECT_Y, VECT_Z, VECT_Z};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 5> nodes;
    for (int i = 0; i < (tied ? 5 : 4); ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetFixed(i < 3);
        nodes[i]->SetMass(i == 4 ? 2. : 0.);
        mesh->AddNode(nodes[i]);
    }
    auto tetra = std::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    tetra->SetMaterial(material);
    mesh->AddElement(tetra);
    sys.Add(mesh);
    std::shared_ptr<ChLinkNodeNode> link;
    if (tied) {
        link = std::make_shared<ChLinkNodeNode>();
        if (!link->Initialize(nodes[3], nodes[4]))
            throw std::runtime_error("Unable to tie nodes");
        sys.AddLink(link);
    }
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
    nodes[1]->SetPos({.8,.6,0.});
    nodes[2]->SetPos({-.6,.8,0.});
    nodes[3]->SetPos({.035,-.025,.95});
    if (tied) nodes[4]->SetPos({-.01,.01,1.02});
    if (rheonomic) {
        auto callback=std::make_shared<Rotation>();
        callback->sys=&sys;
        callback->tip=nodes[3];
        callback->point=nodes[4];
        callback->scenario=method;
        callback->omega=method==6?0.:method<=1?.5:1.2;
        nodes[3]->SetPosDt({.5,-1.,.25});
        if (tied) nodes[4]->SetPosDt({-.5,.2,1.});
        if (method==6) {
            nodes[3]->SetPos(VECT_Z);
            if (tied) nodes[4]->SetPos(VECT_Z);
        } else {
            nodes[3]->SetForce({1.,-1.,.25});
            if (tied) nodes[4]->SetForce({.5,1.,-.25});
        }
        if (method==5) {
            material->SetRayleighDampingAlpha(.3);
            material->SetRayleighDampingBeta(.015);
        }
        Rheonomic analysis;
        analysis.SetCallbackIterationBegin(callback);
        analysis.SetVerbose(true);
        if (method==2) {
            analysis.SetMaxIterations(35);
            analysis.SetResidualTolerance(1e-9);
        } else if (method==3) {
            analysis.SetMaxIterations(2);
        } else if (method==4) {
            analysis.SetCorrectionTolerance(1e-7,1e-10);
        }
        std::ostringstream log;
        auto out=std::cout.rdbuf(log.rdbuf());
        bool success=method==0 ? sys.DoStaticNonlinearRheonomic(10,true,callback)
                               : sys.DoStaticAnalysis(analysis);
        std::cout.rdbuf(out);
        if (!success) throw std::runtime_error("Rheonomic analysis failed");
        if (tied) callback->reaction=link->GetReactionOnNode1();
        callback->record(callback->calls,true,log.str().find("Newton procedure converged")!=std::string::npos);
        std::cout << callback->rows.str();
        return;
    }
    if (incremental) {
        Incremental analysis;
        auto callback = std::make_shared<Loads>();
        callback->sys=&sys;
        callback->tip=nodes[3];
        callback->point=nodes[4];
        callback->scenario=method;
        analysis.SetLoadIncrementCallback(callback);
        analysis.SetVerbose(true);
        if (method==1) {
            analysis.SetMaxIterationsNewton(10);
            analysis.SetIncrementalSteps(4);
            analysis.SetCorrectionTolerance(1e-6,1e-9);
            analysis.SetNewtonDamping(.7);
        } else if (method==2) {
            analysis.SetMaxIterationsNewton(30);
            analysis.SetIncrementalSteps(3);
            analysis.SetResidualTolerance(1e-9);
        } else if (method==3 || method==4) {
            analysis.SetMaxIterationsNewton(5);
            analysis.SetIncrementalSteps(4);
            analysis.SetAdaptiveNewtonON(0,.5);
            analysis.SetNewtonDamping(1.8);
            if (method==4) analysis.SetAdaptiveNewtonOFF();
        } else if (method==5) {
            analysis.SetMaxIterationsNewton(0);
            analysis.SetIncrementalSteps(2);
        } else if (method==6) {
            analysis.SetMaxIterationsNewton(12);
            analysis.SetIncrementalSteps(3);
        }
        nodes[3]->SetPosDt({.5,-1.,.25});
        if (tied) nodes[4]->SetPosDt({-.5,.2,1.});
        // Capture C++'s actual convergence and skipped-iteration diagnostics.
        auto output=std::cout.rdbuf(callback->log.rdbuf());
        auto warnings=std::cerr.rdbuf(callback->warnings.rdbuf());
        bool success=sys.DoStaticAnalysis(analysis);
        std::cout.rdbuf(output);
        std::cerr.rdbuf(warnings);
        if (!success) throw std::runtime_error("Incremental analysis failed");
        callback->record(analysis.GetIncrementalSteps()-1,&analysis);
        std::cout << callback->rows.str();
        return;
    }
    const ChVector3d loads[] = {{1.,2.,-.5}, {-2.,1.,-1.}, {.5,-1.,1.}, VNULL, VNULL};
    const ChVector3d point_loads[] = {{.5,1.,.25}, {1.,-.25,.5}, VNULL, {1.,2.,-.5}, VNULL};
    int sample=0;
    for (const auto& load : loads) {
        const ChVector3d point = tied ? point_loads[sample] : VNULL;
        const ChVector3d tip = load - point;
        nodes[3]->SetForce(tip);
        nodes[3]->SetPosDt({.5,-1.,.25});
        if (tied) {
            nodes[4]->SetForce(point);
            nodes[4]->SetPosDt({-.5,.2,1.});
        }
        bool success;
        ChStaticLinearAnalysis linear;
        ChStaticNonLinearAnalysis nonlinear;
        int limit = 1;
        ChStaticAnalysis* analysis=nullptr;
        if (method == 0) {
            success=sys.DoStaticLinear();
        } else if (method == 1) {
            analysis=&linear;
            success=sys.DoStaticAnalysis(linear);
        } else if (method == 2 || method == 3) {
            limit=method==2 ? 1 : 10;
            success=sys.DoStaticNonlinear(limit);
        } else {
            analysis=&nonlinear;
            if (method==4) nonlinear.SetMaxIterations(0);
            if (method==6) {
                nonlinear.SetMaxIterations(4);
                nonlinear.SetCorrectionTolerance(1e-6,1e-10);
            }
            if (method==7 || method==8) {
                nonlinear.SetMaxIterations(method==7 ? 2 : 60);
                nonlinear.SetResidualTolerance(1e-10);
            }
            limit=nonlinear.GetMaxIterations();
            success=sys.DoStaticAnalysis(nonlinear);
        }
        if (!success || (analysis && analysis->GetIntegrable()!=&sys))
            throw std::runtime_error("Static analysis failed");
        const auto reaction=tied ? link->GetReactionOnNode1() : VNULL;
        if (analysis) {
            const auto& pos=analysis->GetStatePos();
            const auto& l=analysis->GetLagrangeMultipliers();
            if (pos.size()!=(tied?6:3) || l.size()!=(tied?3:0) || !pos.allFinite() || !l.allFinite() ||
                (pos.head<3>()-nodes[3]->GetPos().eigen()).norm()>1e-12 ||
                (tied && ((l-reaction.eigen()).norm()>1e-12 ||
                          (pos.tail<3>()-nodes[4]->GetPos().eigen()).norm()>1e-12)))
                throw std::runtime_error("Mismatched analysis state");
        }
        std::cout << tied << ',' << method << ',' << sample << ',' << limit << ','
                  << sys.GetSolverSolveCount() << ',' << sys.GetSolverSetupCount() << ',' << sys.GetChTime();
        auto write=[](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        write(tip); write(point);
        write(nodes[3]->GetPos()); write(tied?nodes[4]->GetPos():VNULL);
        write(reaction);
        write(nodes[3]->GetPosDt()); write(tied?nodes[4]->GetPosDt():VNULL);
        std::cout << '\n';
        ++sample;
    }
}

int main(int argc, char** argv) {
    bool rheonomic=argc>1 && std::string(argv[1])=="--rheonomic";
    std::cout << std::setprecision(17);
    for (bool tied : {false,true})
        for (int method=0;method<=(argc>1?6:8);method++) run(tied,method,argc>1 && !rheonomic,rheonomic);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
if [[ ${3:-} == --rheonomic ]]; then
    "$out/tetra" --rheonomic > "$out/rheonomic-static.csv"
elif [[ ${3:-} == --incremental ]]; then
    "$out/tetra" --incremental > "$out/incremental-static.csv"
else
    "$out/tetra" > "$out/static-analysis.csv"
fi
