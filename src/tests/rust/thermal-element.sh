#!/usr/bin/env bash
# Usage: bash thermal-element.sh BUILD OUT [chrono_rs.wasm]
# Initial and five evolving snapshots per case. Rows contain case,step,
# IDs[4], active[4], offsets[4], T[4], rate[4], incremented T[4], V,k,rho,cp,
# nodal capacity, grad(T), B columns, K rows, internal[4], KRM rows,
# N[4], NF[4], detJ, interpolated T, rotation columns.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/thermal-element.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/fea/ChContinuumThermal.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/physics/ChSystemSMC.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace chrono;
using namespace chrono::fea;

void run(int kind) {
    ChSystemSMC sys;
    sys.SetNumThreads(1);
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    std::array<ChVector3d,4> xyz{VNULL,VECT_X,VECT_Y,VECT_Z};
    if (kind) xyz = {{{1,-2,3},{3,-1,3},{1,-0.25,3.5},{0.5,-2.25,4.125}}};
    const int ids[4][4] = {{0,1,2,3},{3,2,0,1},{1,2,3,0},{2,0,1,3}};
    const int mask[] = {1,10,0,12};
    const int* order = ids[kind];
    std::array<std::shared_ptr<ChNodeFEAxyzP>,4> nodes;
    for (int i=0;i<4;++i) {
        auto n = chrono_types::make_shared<ChNodeFEAxyzP>(xyz[i]);
        n->SetFieldVal(10+4*i*i);
        n->SetFieldValDt(0.25-i*0.125);
        n->SetFixed(mask[kind] & (1 << i));
        mesh->AddNode(n);
        nodes[i] = n;
    }
    auto e = chrono_types::make_shared<ChElementTetraCorot_4_P>();
    e->SetNodes(nodes[order[0]],nodes[order[1]],nodes[order[2]],nodes[order[3]]);
    auto edit = [&](double k,double rho,double cp) {
        auto m = chrono_types::make_shared<ChContinuumThermal>();
        m->SetThermalConductivity(k);
        m->SetDensity(rho);
        m->SetSpecificHeatCapacity(cp);
        e->SetMaterial(m);
    };
    edit(3,4,6);
    mesh->AddElement(e);
    sys.Add(mesh);
    sys.Setup();
    // The loadable reports 12 slots, but both block methods populate
    // only 4 scalars. Probe sentinel values to document this distinction.
    if (e->GetLoadableNumCoordsPosLevel()!=12 || e->GetLoadableNumCoordsVelLevel()!=12 ||
        e->GetNumCoordsPosLevel()!=4 || e->GetNumNodes()!=4 || e->GetNumFieldCoords()!=1 ||
        e->GetNumSubBlocks()!=4 || e->GetDensity()!=0 || !e->IsTetrahedronIntegrationNeeded())
        throw std::runtime_error("unexpected metadata");
    std::vector<ChVariables*> vars;
    e->LoadableGetVariables(vars);
    for (int i=0;i<4;++i)
        if (e->GetNode(i)!=nodes[order[i]] || e->GetNodeNumCoordsPosLevel(i)!=1 ||
            e->GetSubBlockSize(i)!=1 || vars.at(i)!=&nodes[order[i]]->Variables())
            throw std::runtime_error("node order mismatch");

    const double uvw[6][3] = {{1,0,0},{0,0.5,0.5},{0.25,0.25,0.25},{0,0,0},{0.125,0.25,0.5},{0.6,0.5,-0.2}};
    const double powers[] = {4,-3,9,0.75,1.125,-2};
    auto print = [](double x) {
        if (!std::isfinite(x)) throw std::runtime_error("nonfinite");
        std::cout << ',' << x;
    };
    for (int j=0;j<=5;++j) {
        if (j==3) {
            edit(7,2,5);
            e->ComputeStiffnessMatrix();
        }
        if (j==4) {
            nodes[0]->SetFixed(!nodes[0]->IsFixed());
            sys.Setup();
        }
        if (j && !sys.DoStepDynamics(1./32.)) throw std::runtime_error("solve failed");
        std::cout << kind << ',' << j;
        for (int i=0;i<4;++i) print(order[i]);
        for (int i=0;i<4;++i) print(e->IsSubBlockActive(i));
        for (int i=0;i<4;++i) print(e->GetSubBlockOffset(i));
        ChVectorDynamic<> T;
        e->GetStateBlock(T);
        ChState state(16,nullptr), changed(16,nullptr);
        ChStateDelta speed(16,nullptr), delta(16,nullptr);
        state.setConstant(-999);
        speed.setConstant(-999);
        changed.setConstant(-999);
        delta.setConstant(-999);
        e->LoadableGetStateBlockPosLevel(2,state);
        e->LoadableGetStateBlockVelLevel(3,speed);
        for (int i=0;i<4;++i) {
            if (state[i+2]!=T[i]) throw std::runtime_error("state block mismatch");
            print(T[i]);
            delta[i+3] = (i-1.5)*(j+1);
        }
        e->LoadableStateIncrement(2,changed,state,3,delta);
        for (int i=0;i<4;++i) print(speed[i+3]);
        for (int i=0;i<4;++i) print(changed[i+2]);
        for (int i=4;i<12;++i)
            if (state[i+2]!=-999 || speed[i+3]!=-999 || changed[i+2]!=-999)
                throw std::runtime_error("changed packing");
        auto mat = std::dynamic_pointer_cast<ChContinuumThermal>(e->GetMaterial());
        print(e->GetVolume());
        print(mat->GetThermalConductivity());
        print(mat->GetDensity());
        print(mat->GetSpecificHeatCapacity());
        ChMatrixDynamic<> H(4,4);
        e->ComputeKRMmatricesGlobal(H,0,1,0);
        print(H(0,0));
        auto grad = e->GetPgradient();
        for (int i=0;i<3;++i) print(grad[i]);
        for (int i=0;i<4;++i) for (int d=0;d<3;++d) print(e->GetMatrB()(d,i));
        for (int i=0;i<4;++i) for (int d=0;d<4;++d) print(e->GetStiffnessMatrix()(i,d));
        ChVectorDynamic<> internal(4);
        e->ComputeInternalForces(internal);
        for (int i=0;i<4;++i) print(internal[i]);
        e->ComputeKRMmatricesGlobal(H,j-2.,0.125*j,-50.);
        for (int i=0;i<4;++i) for (int d=0;d<4;++d) print(H(i,d));
        ChElementTetraCorot_4_P::ShapeVector N;
        auto t = uvw[j];
        e->ShapeFunctions(N,t[0],t[1],t[2]);
        ChVectorDynamic<> F(1), NF(4);
        F[0] = powers[j];
        double detJ;
        e->ComputeNF(t[0],t[1],t[2],NF,detJ,F,nullptr,nullptr);
        for (int i=0;i<4;++i) print(N[i]);
        for (int i=0;i<4;++i) print(NF[i]);
        print(detJ);
        print((N*T)[0]);

        // Evaluate the informational corotational frame independently.
        // It has no effect on the thermal matrices. Restore geometry
        // before loading the actual time step.
        for (int i=0;i<4;++i) {
            auto x = xyz[i];
            nodes[i]->SetPos(ChVector3d(-x.y()+0.125*j*x.x(),x.x(),x.z()*(1+0.05*j))+ChVector3d(4,5,6));
        }
        e->Update();
        for (int i=0;i<3;++i) for (int d=0;d<3;++d) print(e->Rotation()(d,i));
        std::cout << '\n';
        for (int i=0;i<4;++i) nodes[i]->SetPos(xyz[i]);
        for (int i=0;i<4;++i) {
            auto n = nodes[order[i]];
            if (j<5) n->SetLoad(n->GetLoad()+NF[i]);
        }
    }
}
int main() {
    std::cout << std::setprecision(17);
    for (int kind=0;kind<4;++kind) run(kind);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$tmp/thermal-element.csv"
cp "$tmp/thermal-element.csv" "$out/"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/thermal_element.mjs" "$3" "$out/thermal-element.csv"
fi
