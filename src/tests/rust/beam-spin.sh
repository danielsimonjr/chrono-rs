#!/usr/bin/env bash
# Usage: bash src/tests/rust/beam-spin.sh BUILD OUT [WASM]
# beam-spin.csv: case, step, t, root frame (p,q,v,w,a,alpha), support
# force, torque, power, kinetic and gravitational potential energy.
# beam-inertia.csv: case, step, local w, alpha, acceleration, quadratic
# and full wrenches per unit length, then row-major M, Ri, Ki and the six
# undamped clamped frequencies from the undeformed element.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/beam-spin.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/physics/ChSystemNSC.h"
#include <Eigen/Eigenvalues>
using namespace chrono;
using namespace chrono::fea;
using Matrix = ChMatrixDynamic<>;
using Vector = ChVectorDynamic<>;

struct System : ChSystemNSC { using ChSystemNSC::Initialize; };
void emit(std::ostream& out, const ChVector3d& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void run(int kind, std::ostream& spin, std::ostream& local) {
    System sys;
    sys.SetNumThreads(1);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    sys.Add(mesh);
    std::shared_ptr<ChBeamSectionEuler> section;
    const double my = kind ? .05 : 0., mz = kind ? -.06 : 0.;
    if (kind == 2) {
        auto s = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>(
            24000.,40.,75.,120.,.35,.02,-.03,-.025,.01,3.,.01,.02,0.,my,mz);
        s->SetMainInertiasInMassReference(.01,.02,.42);
        s->SetArtificialJyyJzzFactor(0);
        section = s;
    } else {
        auto s = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>(
            24000.,40.,75.,120.,kind*.35,kind*.02,kind*-.03,kind*-.025,kind*.01,3.,.03,my,mz);
        s->SetInertiaJxxPerUnitLengthInMassReference(.03);
        section = s;
    }
    section->SetRayleighDamping(0.,0.);
    const double length = 1.5;
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, 1, VNULL, VECT_X*length, VECT_Y);
    auto e=builder.GetLastBeamElements().front();
    e->SetUseGeometricStiffness(false);
    sys.Initialize();
    e->Update();
    Matrix M(12,12),K(12,12);
    e->ComputeKRMmatricesGlobal(M,0.,0.,1.);
    e->ComputeKRMmatricesGlobal(K,1.,0.,0.);
    // Clamp the root by retaining only the tip rows and columns.
    Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> modes(
        K.bottomRightCorner(6,6), M.bottomRightCorner(6,6), Eigen::EigenvaluesOnly);
    if (modes.info()!=Eigen::Success || modes.eigenvalues().minCoeff()<=0)
        throw std::runtime_error("clamped modes");

    // Exact prescribed rigid motion. All 12 velocities and accelerations
    // are imposed. Pull the two required nodal loads back to the root.
    const ChVector3d axis(2./3.,-1./3.,2./3.), gravity(0.,0.,-9.81);
    for (int i=0; i<=64; ++i) {
        const double t=i/128.;
        const auto q=QuatFromAngleAxis(t+2*t*t,axis);
        const ChVector3d x(.125*t,-.25*t*t,.5*t*t), v(.125,-.5*t,t), a(0.,-.5,1.);
        const auto w=axis*(1+4*t), alpha=axis*4.;
        const auto wl=q.RotateBack(w), al=q.RotateBack(alpha);
        const auto arm=q.Rotate(VECT_X*length);
        Vector vel(12),acc(12),fi(12),fg(12);
        for (int j=0; j<2; ++j) {
            auto node=builder.GetLastBeamNodes()[j];
            const auto d=arm*double(j);
            const auto vj=v+Vcross(w,d), aj=a+Vcross(alpha,d)+Vcross(w,Vcross(w,d));
            node->SetPos(x+d);
            node->SetRot(q);
            node->SetPosDt(vj);
            node->SetAngVelLocal(wl);
            node->SetPosDt2(aj);
            node->SetAngAccLocal(al);
            vel.segment(6*j,3)=vj.eigen();
            vel.segment(6*j+3,3)=wl.eigen();
            acc.segment(6*j,3)=aj.eigen();
            acc.segment(6*j+3,3)=al.eigen();
        }
        e->Update();
        e->ComputeKRMmatricesGlobal(M,0.,0.,1.);
        e->ComputeInternalForces(fi);
        e->ComputeGravityForces(fg,gravity);
        const Vector support=M*acc-fi-fg;
        const ChVector3d fb(support.segment(6,3));
        const auto force=ChVector3d(support.segment(0,3))+fb;
        const auto torque=q.Rotate(ChVector3d(support.segment(3,3)+support.segment(9,3)))+Vcross(arm,fb);
        const auto center=x+q.Rotate(ChVector3d(.5*length,my,mz));
        const double kinetic=.5*vel.dot(M*vel), potential=-3.*length*Vdot(gravity,center);
        const double power=support.dot(vel);
        if (!support.allFinite() || std::abs(power-Vdot(force,v)-Vdot(torque,w))>1e-10)
            throw std::runtime_error("power");
        spin << kind << ',' << i << ',' << t;
        emit(spin,x);
        spin << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        for (auto vec : {v,w,a,alpha,force,torque}) emit(spin,vec);
        spin << ',' << power << ',' << kinetic << ',' << potential << '\n';
        if (i%32==0) {
            const auto ax=q.RotateBack(a);
            ChVector3d f,tau,fq,tq;
            ChMatrix66d mass,damping,stiffness;
            section->ComputeInertiaMatrix(mass);
            section->ComputeInertiaDampingMatrix(damping,wl);
            section->ComputeInertiaStiffnessMatrix(stiffness,wl,al,ax);
            section->ComputeQuadraticTerms(fq,tq,wl);
            section->ComputeInertialForce(f,tau,wl,al,ax);
            local << kind << ',' << i;
            for (auto vec : {wl,al,ax,fq,tq,f,tau}) emit(local,vec);
            for (auto mat : {&mass,&damping,&stiffness})
                for(int r=0;r<6;++r)
                    for(int c=0;c<6;++c) local << ',' << (*mat)(r,c);
            for (int j=0; j<6; ++j)
                local << ',' << std::sqrt(modes.eigenvalues()(j))/(2*CH_PI);
            local << '\n';
        }
    }
}

int main(){
    std::ofstream spin("beam-spin.csv"), local("beam-inertia.csv");
    spin << std::setprecision(17);
    local << std::setprecision(17);
    for (int kind=0; kind<3; ++kind) run(kind,spin,local);
    return spin.good() && local.good() ? 0 : 1;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
(cd "$out" && "$tmp/check")
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/beam_spin.mjs" "$3" "$out"
fi
