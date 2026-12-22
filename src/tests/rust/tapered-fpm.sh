#!/usr/bin/env bash
# Usage: bash tapered-fpm.sh BUILD OUT (shared Chrono_core with FEA).
# Row: trial, length, quadrature order, A and B (K, M, rotation, centroid,
# shear center, bx/by/bz/bt/alpha/shear correction), 12 local displacements,
# local K,R,M, then 5 stations (eta, sectional K,R,M, N, B, displacement,
# strain, force/torque). Matrices are flattened in row-major order.
# tapered-lumped.csv uses the same trial geometry, stiffness and damping.
# Trial, two ends (mass/length, Jyy,Jzz,Jyz,phi,Qy,Qz,My,Mz,artificial factor,
# Mlaw, recovered Jyy,Jzz,Jyz,phi,Qy,Qz), averaged FPM, geometric K per
# unit tension, local damping, unscaled lumped mass from GetKRMmatricesLocal.
# tapered-frames.csv: trial,lumped,corotate, reference poses, two rotational
# offsets, two poses with world velocity, angular velocity, acceleration and
# angular acceleration. Then reference and current axes, d, d_dt, d_dtdt,
# internal loads (world force and node-local moment) and eta=.25 elastic wrench.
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
void emit(const ChQuaterniond& q) {
    for (double x:{q.e0(),q.e1(),q.e2(),q.e3()}) std::cout << ',' << x;
}
template<class Matrix>
void emit(const Matrix& x) {
    for (int i=0;i<x.rows();++i)
        for (int j=0;j<x.cols();++j) std::cout << ',' << x(i,j);
}

auto section(int trial, int end, bool lumped, bool report) {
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
    if (lumped) {
        double mu=end ? .95 : 1.75;
        double jyy=end ? .025 : .04, jzz=end ? .055 : .065;
        double jyz=trial==2 ? (end ? -.003 : .006) : 0.;
        double phi=trial ? (end ? -.4 : .3) : 0.;
        double qy=trial==2 ? (end ? .007 : -.003) : 0.;
        double qz=trial==2 ? (end ? -.009 : .005) : 0.;
        double my=trial ? (end ? -.025 : .04) : 0.;
        double mz=trial ? (end ? .02 : -.015) : 0.;
        double artificial=trial==2 ? (end ? .01 : 0.) : s->GetArtificialJyyJzzFactor();
        s->SetArtificialJyyJzzFactor(artificial);
        if (!trial) s->SetMassMatrixFPM(mu,jyy,jzz,jyz,qy,qz);
        else s->SetMassMatrixFPM(mu,jyy,jzz,jyz,phi,qy,qz,my,mz);
        if (!report) return s;
        for (double x:{mu,jyy,jzz,jyz,phi,qy,qz,my,mz,artificial}) std::cout << ',' << x;
        emit(s->GetMassMatrixFPM());
        s->GetMainInertiasInMassReference(jyy,jzz,jyz,phi,qy,qz);
        for (double x:{jyy,jzz,jyz,phi,qy,qz}) std::cout << ',' << x;
        return s;
    }
    if (!report) return s;
    emit(s->GetStiffnessMatrixFPM()); emit(s->GetMassMatrixFPM());
    auto r=s->GetRayleighDamping();
    for (double x:{s->GetSectionRotation(),s->GetCentroidY(),s->GetCentroidZ(),
                   s->GetShearCenterY(),s->GetShearCenterZ(),r.bx,r.by,r.bz,r.bt,r.alpha,
                   s->GetArtificialFactorForShearDamping()})
        std::cout << ',' << x;
    return s;
}

int main(int argc,char**) {
    const bool frames=argc==3;
    std::cout << std::setprecision(17);
    for (int sample=0;sample<(frames?8:3);++sample) {
        int trial=sample%3;
        bool lumped=frames ? sample/3==1 : argc==2;
        bool corotate=sample<6;
        double L=trial==0 ? 2. : trial==1 ? 1.125 : .875;
        int order=trial==2 ? 6 : 4;
        if (frames) std::cout << trial << ',' << lumped << ',' << corotate;
        else if (lumped) std::cout << trial;
        else std::cout << trial << ',' << L << ',' << order;
        auto tapered=std::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM>();
        tapered->SetSectionA(section(trial,0,lumped,!frames));
        tapered->SetSectionB(section(trial,1,lumped,!frames));
        tapered->SetLength(L);
        tapered->SetLumpedMassMatrixType(lumped);
        ChMesh mesh;
        auto base=frames ? QuatFromAngleZ(.75)*QuatFromAngleX(-.25) : QUNIT;
        auto offset=frames && trial ? QuatFromAngleX(.2) : QUNIT;
        ChVector3d origin=frames ? ChVector3d{.125,-.5,.25} : VNULL;
        auto a=std::make_shared<ChNodeFEAxyzrot>(ChFramed(origin,base*offset));
        auto b=std::make_shared<ChNodeFEAxyzrot>(ChFramed(origin+base.Rotate({L,0,0}),base*offset.GetConjugate()));
        auto e=std::make_shared<ChElementBeamTaperedTimoshenkoFPM>();
        e->SetNodes(a,b);
        e->SetTaperedSection(tapered);
        e->SetIntegrationPoints(order);
        e->SetDisableCorotate(!corotate);
        e->SetNodeAreferenceRot(offset);
        e->SetNodeBreferenceRot(offset.GetConjugate());
        mesh.AddNode(a);
        mesh.AddNode(b);
        mesh.AddElement(e);
        mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        if (frames) {
            for (auto n:{a,b}) { emit(n->GetPos()); emit(n->GetRot()); }
            emit(offset); emit(offset.GetConjugate());
            auto rotation=QuatFromAngleY(1.375)*base;
            a->SetPos({.5,-.25,.375});
            b->SetPos(a->GetPos()+rotation.Rotate({L+.006,.01,-.003}));
            a->SetRot(rotation*QuatFromAngleX(.025)*offset);
            b->SetRot(rotation*QuatFromAngleY(.04)*QuatFromAngleZ(-.015)*offset.GetConjugate());
            if (trial==2) b->SetRot(-b->GetRot());
            a->SetPosDt({.125,.25,-.5}); b->SetPosDt({-.2,-.6,.1});
            a->SetAngVelParent({1.,-2.,1.5}); b->SetAngVelParent({-3.,.75,.5});
            a->SetPosDt2({-4.,5.,6.}); b->SetPosDt2({3.,2.,-1.});
            a->SetAngAccParent({.75,-1.,-2.}); b->SetAngAccParent({2.,6.,.25});
            for (auto n:{a,b}) {
                emit(n->GetPos()); emit(n->GetRot()); emit(n->GetPosDt());
                emit(n->GetAngVelParent()); emit(n->GetPosDt2()); emit(n->GetAngAccParent());
            }
            e->Update();
            emit(e->GetRefRotation()); emit(e->GetAbsoluteRotation());
            ChVectorDynamic<> x(12);
            e->GetStateBlock(x); emit(x); e->GetFieldDt(x); emit(x);
            e->GetFieldDt2(x); emit(x); e->ComputeInternalForces(x); emit(x);
            ChVector3d f,t;
            e->EvaluateSectionForceTorque(.25,f,t); emit(f); emit(t);
            std::cout << '\n';
            continue;
        }
        if (lumped) {
            emit(tapered->GetAverageFPM());
            ChMatrixDynamic<> H(12,12);
            for (int i=0;i<3;++i) {
                e->GetKRMmatricesLocal(H,0,i==0,i==1,i==2);
                emit(H);
            }
            std::cout << '\n';
            continue;
        }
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
"$tmp/probe" --lumped > "$out/tapered-lumped.csv"
awk -F, 'NF!=573 || /nan|inf/ {exit 1} END {if (NR!=3) exit 1}' "$out/tapered-lumped.csv"
"$tmp/probe" --frames all > "$out/tapered-frames.csv"
awk -F, 'NF!=125 || /nan|inf/ {exit 1} END {if (NR!=8) exit 1}' "$out/tapered-frames.csv"
