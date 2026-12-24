#!/usr/bin/env bash
# Usage: bash modal-ffrf.sh BUILD OUT
# One actual 5-element part from the eight-part slewing beam. Evaluate
# independent frozen states, without advancing the test's coupled mechanism.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
testfile="$root/src/tests/unit_tests/modal/utest_MOD_slewing_beam.cpp"
sed -n '/^#include <cmath>/,/^#include "chrono\/physics\/ChSystemNSC.h"/p; /^using namespace chrono;/,/^std::shared_ptr<ChNodeFEAxyzrot> MakeNode/{ /MakeNode/!{ /chrono::modal/!p; }; }' "$testfile" > "$tmp/model.cpp"
cat >> "$tmp/model.cpp" <<'CPP'
template<class Matrix>
void emit(const Matrix& m) {
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j)
            std::cout << ',' << m(i,j);
}
}
int main() {
    ChSystemNSC source;
    source.SetGravitationalAcceleration(VNULL);
    auto mesh = MakeMesh();
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, MakeSection(), kElements/kParts, VNULL, ChVector3d(kLength/kParts,0,0), VECT_Y);
    source.Add(mesh);
    source.Setup();
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    const auto& nodes = builder.GetLastBeamNodes();
    auto reduction = ChFfrfReduction::BuildWithRotations(*mesh, {nodes.front(),nodes.back()}, kModes,false);
    auto& m = reduction.model;
    ChFfrfReduction::SetRayleighDamping(m,0,kBeta);
    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChFfrfBody>(m);
    sys.Add(body);
    std::cout << std::setprecision(17) << m.Kbar.rows() << ',' << m.boundary_reference.rows();
    emit(m.boundary_reference);
    for (auto& q : m.boundary_rotations) emit(q.eigen());
    emit(m.Kbar); emit(m.Rbar); emit(m.Gamma); emit(m.M0); emit(m.C); emit(m.H);
    std::cout << '\n';
    SlewAngle angle;
    for (double t : {0.,7.5,15.,25.,26.}) {
        auto g = t==26. ? ChVector3d(1,-2,-9.81) : VNULL;
        sys.SetGravitationalAcceleration(g);
        ChQuaternion<> rot=QuatFromAngleZ(angle.GetVal(t));
        ChVector3d spin(0,0,angle.GetDer(t)), vel=spin.Cross(rot.Rotate(reduction.reference_center));
        ChVectorDynamic<> eta = ChVectorDynamic<>::Zero(kModes), rate=eta;
        if (t>0) {eta[0]=2e-6;eta[3]=-3e-7;rate[1]=.001;rate[4]=-.0002;}
        if (t==26.) {spin=ChVector3d(1,-2,.5);vel=ChVector3d(.5,.3,-.1);}
        body->Initialize(ChFrame<>(rot.Rotate(reduction.reference_center),rot),vel,spin,eta,rate);
        if (t==26.) {
            const auto& node = body->GetBoundaryNodesXYZrot().back();
            node->SetPos(node->GetPos()+ChVector3d(.002,.001,-.001));
            node->SetRot(node->GetRot()*QuatFromAngleX(.23));
            node->SetAngVelLocal(ChVector3d(.4,-.1,.9));
        }
        const auto& e=body->Evaluate();
        std::cout << t;
        emit(rot.eigen()); emit(g.eigen()); emit(e.q); emit(body->GetLocalSpeed());
        emit(e.qd); emit(e.conv); emit(e.Mz); emit(e.mass); emit(e.force);
        emit(e.constraint); emit(e.constraint_rate); emit(e.jac);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/model.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/model"
"$tmp/model" > "$out/cpp.csv"
