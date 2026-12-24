#!/usr/bin/env bash
# bash src/tests/rust/field-thermoelastic.sh BUILD OUT [WASM]
# Shared TET4 mesh with the original multiphysics element and material kernels.
# Columns: case, step, time, 5x(T, heat reaction, u[3], v[3], reaction[3]),
# then 2x(heat flux[3], volume-averaged PK2[xx,yy,zz,yz,xz,xy]).
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/field-thermoelastic.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# A standard core build omits the optional multiphysics implementations.
# Compile just the original files needed by this model when not in the library.
extra=()
if [[ $(setting CH_ENABLE_MODULE_FEA_MULTIPHYSICS) != ON ]]; then
    cat > "$tmp/elements.cpp" <<'CPP'
#include "chrono/fea/multiphysics/ChFieldElement.cpp"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.cpp"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.cpp"
#include "chrono/fea/multiphysics/ChFieldElementLoadableVolume.cpp"
CPP
    extra+=("$tmp/elements.cpp")
fi
cat > "$tmp/main.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"

using namespace chrono;
using namespace chrono::fea;
using Matrix = ChMatrixDynamic<>;
using Vector = ChVectorDynamic<>;
constexpr double dt=1./64.;
constexpr int n=5, nd=4*n;
const std::array<ChVector3d,n> X={VNULL,VECT_X,VECT_Y,VECT_Z,ChVector3d(1,1,1)};
// ChFieldElementTetrahedron4 measures determinant relative to the fourth node.
const int cells[2][4]={{1,2,3,0},{1,3,2,4}};

void run(int kind) {
    auto thermal=chrono_types::make_shared<ChFieldTemperature>();
    auto mech=chrono_types::make_shared<ChFieldDisplacement3D>();
    ChFEModelThermoDeformation model(thermal,mech);
    auto heat=chrono_types::make_shared<ChMaterial3DThermalLinear>();
    heat->SetSpecificHeatCapacity(2.);
    heat->SetThermalConductivity(5.);
    auto solid=chrono_types::make_shared<ChMaterial3DStressStVenant>();
    solid->SetYoungModulus(4000.);
    solid->SetPoissonRatio(.3);
    auto mat=model.material_thermalstress;
    mat->material_thermal=heat;
    mat->material_stress=solid;
    mat->SetDensity(4.);
    mat->SetRestTemperature(20.);
    mat->SetThermalExpansionCoefficient(kind ? .0025 : 0.);
    std::shared_ptr<ChNodeFEAfieldXYZ> node[n];
    for (int i=0;i<n;i++) {
        node[i]=chrono_types::make_shared<ChNodeFEAfieldXYZ>(X[i]);
        thermal->AddNode(node[i]);
        mech->AddNode(node[i]);
    }
    std::shared_ptr<ChFieldElementTetrahedron4> tet[2];
    for (int i=0;i<2;i++) {
        tet[i]=chrono_types::make_shared<ChFieldElementTetrahedron4>();
        tet[i]->SetQuadratureOrder(2);
        for(int j=0;j<4;j++) tet[i]->SetTetrahedronNode(j,node[cells[i][j]]);
        model.AddElement(tet[i]);
    }
    model.InitialDataSetup();
    // Small global backward Euler solve using the two actual local kernels.
    // y = [T,v], u_new = u_old + dt*v_new. The model's tangent omits
    // off-diagonal coupling blocks. Iterate until both residuals vanish.
    Vector y=Vector::Zero(nd), u=Vector::Zero(3*n);
    y.head(n).setConstant(20.);
    for(int step=1;step<=32;step++) {
        Vector old=y, f=Vector::Zero(nd), residual(nd);
        y(0)=step<=16 ? 20.+.25*step : 24.-.25*(step-16);
        if(step<=16) { f(3)=20.; f(4)=12.; }
        if(step>=9 && step<=24) f.tail(3)<<1.,-1.5,-.5;
        for(int iter=0;;iter++) {
            if(iter>40) throw std::runtime_error("Newton iteration failed");
            for(int i=0;i<n;i++) {
                thermal->NodeData(node[i]).T()=y(i);
                auto x=X[i]+ChVector3d(u.segment(3*i,3)+dt*y.segment(n+3*i,3));
                mech->NodeData(node[i]).SetPos(x);
            }
            Vector total=f;
            Matrix M=Matrix::Zero(nd,nd), H=Matrix::Zero(nd,nd);
            for(int i=0;i<2;i++) {
                auto& data=model.ElementData(tet[i]);
                Vector fi;
                Matrix m(16,16), h(16,16);
                model.ElementComputeInternalLoads(tet[i],data,fi);
                model.ElementComputeKRMmatrices(tet[i],data,m,0,0,1);
                model.ElementComputeKRMmatrices(tet[i],data,h,dt*dt,dt,1);
                auto id=[&](int k){return k<4 ? cells[i][k] : n+3*cells[i][(k-4)/3]+(k-4)%3;};
                for(int r=0;r<16;r++) {
                    total(id(r))+=fi(r);
                    for(int c=0;c<16;c++) {
                        M(id(r),id(c))+=m(r,c);
                        H(id(r),id(c))+=h(r,c);
                    }
                }
            }
            residual=M*(y-old)/dt-total;
            Vector b=-dt*residual;
            // Thermal node 0 prescribed, mechanical nodes 0,1,2 clamped.
            for(int i=0;i<nd;i++) if(i==0 || (i>=n && i<n+9)) {
                H.row(i).setZero(); H.col(i).setZero(); H(i,i)=1; b(i)=0;
            }
            if(!b.allFinite()) throw std::runtime_error("invalid load");
            if(b.cwiseAbs().maxCoeff()<=dt*1e-11) break;
            y+=H.ldlt().solve(b);
        }
        u+=dt*y.tail(3*n);
        std::cout<<kind<<','<<step<<','<<step*dt;
        auto emit=[](const auto& vector) {
            for(int k=0;k<vector.size();k++) std::cout<<','<<vector(k);
        };
        for(int i=0;i<n;i++) {
            std::cout<<','<<y(i)<<','<<residual(i);
            emit(u.segment(3*i,3)); emit(y.segment(n+3*i,3)); emit(residual.segment(n+3*i,3));
        }
        for(auto e:tet) {
            auto& data=model.ElementData(e);
            ChVectorN<double,6> stress=ChVectorN<double,6>::Zero();
            for(auto& p:data.matpoints_data_aux) stress+=.25*p.S_pk2;
            emit(data.matpoints_data_aux[0].q_flux.eigen());
            emit(stress);
        }
        std::cout<<'\n';
    }
}
int main() {
    std::cout<<std::setprecision(17);
    run(0); run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" "${extra[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/field-thermoelastic.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/field_thermoelastic.mjs" "$3" "$out/field-thermoelastic.csv"
fi
