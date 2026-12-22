#!/usr/bin/env bash
# Usage: bash tapered-fpm.sh BUILD OUT (shared Chrono_core with FEA).
# Row: trial, length, quadrature order, A and B (K, M, rotation, centroid,
# shear center, bx/by/bz/bt/alpha/shear correction), 12 local displacements,
# local K,R,M, then 5 stations (eta, sectional K,R,M, N, B, displacement,
# strain, force/torque). Matrices are flattened in row-major order.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/tapered.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChElementBeamTaperedTimoshenkoFPM.h"
#include "chrono/fea/ChMesh.h"

using namespace chrono;
using namespace chrono::fea;

void emit(const ChVector3d& x) {
    std::cout << ',' << x.x() << ',' << x.y() << ',' << x.z();
}
template<class Matrix>
void emit(const Matrix& x) {
    for (int i=0;i<x.rows();++i)
        for (int j=0;j<x.cols();++j) std::cout << ',' << x(i,j);
}

auto section(int trial, int end) {
    auto s=std::make_shared<ChBeamSectionTimoshenkoAdvancedGenericFPM>();
    ChMatrix66d K=ChMatrix66d::Zero();
    K.diagonal()<<4000.,1200.,1050.,10.,15.,20.;
    if (trial) {
        for (int i=0;i<6;++i) {
            if (end) K(i,i)*=.5+.125*i;
            for (int j=0;j<i;++j) K(i,j)=K(j,i)=(i+j+1)*.125*(end ? -1 : 1);
        }
    }
    s->SetStiffnessMatrixFPM(K);
    if (!trial) s->SetMassMatrixFPM(2.,.025,.04,0.,0.,0.);
    else if (!end) s->SetMassMatrixFPM(2.,.025,.04,.003,.02,-.03);
    else s->SetMassMatrixFPM(1.,.035,.055,-.006,.01,.04);
    if (trial==2) {
        s->SetSectionRotation(end ? .25 : -.375);
        s->SetCentroidY(end ? .04 : -.01);
        s->SetCentroidZ(end ? -.03 : .02);
        s->SetShearCenterY(end ? -.02 : .03);
        s->SetShearCenterZ(end ? .05 : -.05);
    }
    if (trial) {
        s->SetRayleighDamping(end ? DampingCoefficients{.08,.03,.06,.01,.25}
                                   : DampingCoefficients{.04,.06,.09,.05,.125});
        s->SetArtificialFactorForShearDamping(end ? 1.5 : .875);
    }
    emit(s->GetStiffnessMatrixFPM()); emit(s->GetMassMatrixFPM());
    auto r=s->GetRayleighDamping();
    for (double x:{s->GetSectionRotation(),s->GetCentroidY(),s->GetCentroidZ(),
                   s->GetShearCenterY(),s->GetShearCenterZ(),r.bx,r.by,r.bz,r.bt,r.alpha,
                   s->GetArtificialFactorForShearDamping()})
        std::cout << ',' << x;
    return s;
}

int main() {
    std::cout << std::setprecision(17);
    for (int trial=0;trial<3;++trial) {
        double L=trial==0 ? 2. : trial==1 ? 1.125 : .875;
        int order=trial==2 ? 6 : 4;
        std::cout << trial << ',' << L << ',' << order;
        auto tapered=std::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM>();
        tapered->SetSectionA(section(trial,0));
        tapered->SetSectionB(section(trial,1));
        tapered->SetLength(L);
        tapered->SetLumpedMassMatrixType(false);
        ChMesh mesh;
        auto a=std::make_shared<ChNodeFEAxyzrot>(ChFramed(VNULL,QUNIT));
        auto b=std::make_shared<ChNodeFEAxyzrot>(ChFramed({L,0,0},QUNIT));
        auto e=std::make_shared<ChElementBeamTaperedTimoshenkoFPM>();
        e->SetNodes(a,b);
        e->SetTaperedSection(tapered);
        e->SetIntegrationPoints(order);
        mesh.AddNode(a);
        mesh.AddNode(b);
        mesh.AddElement(e);
        mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        a->SetPos({.002,-.003,.004});
        b->SetPos({L+.006,.01,-.003});
        a->SetRot(QuatFromAngleX(.025));
        b->SetRot(QuatFromAngleY(.04)*QuatFromAngleZ(-.015));
        e->Update();
        ChVectorDynamic<> u(12);
        e->GetStateBlock(u);
        emit(u);
        ChMatrixDynamic<> H(12,12);
        for (int i=0;i<3;++i) {
            e->GetKRMmatricesLocal(H,i==0,0,i==1,i==2);
            emit(H);
        }
        for (double eta:{-1.,-.625,0.,.375,1.}) {
            std::cout << ',' << eta;
            emit(tapered->GetKlawAtPoint(eta));
            emit(tapered->GetRlawAtPoint(eta));
            emit(tapered->GetMlawAtPoint(eta));
            ChElementBeamTaperedTimoshenkoFPM::ShapeFunctionGroupFPM NB;
            e->ShapeFunctionsTimoshenkoFPM(NB,eta);
            emit(std::get<0>(NB)); emit(std::get<1>(NB));
            ChVector3d t,r;
            e->EvaluateSectionDisplacement(eta,t,r); emit(t); emit(r);
            e->EvaluateSectionStrain(eta,t,r); emit(t); emit(r);
            e->EvaluateSectionForceTorque(eta,t,r); emit(t); emit(r);
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/tapered-fpm.csv"
awk -F, 'NF!=1968 || /nan|inf/ {exit 1} END {if (NR!=3) exit 1}' "$out/tapered-fpm.csv"
