#!/usr/bin/env bash
# Build with an existing Chrono_core and write the section-law oracle.
# Each row: case, sample, strain6, rate6, force3, moment3, viscous force3,
# viscous moment3, K36, R36 (row major). FPM also appends transform36.
# Mesh rows: trial, sample, strain6, force3, moment3.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/cosserat.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBeamSectionCosserat.h"
using namespace chrono;
using namespace chrono::fea;

// Compute the columns of the linear tangent from unit strains. Avoid the
// upstream numerical derivative, whose curvature assignments use 3x3
// destination blocks for 3x1 vectors.
static void mesh_cases(std::ostream& out) {
    using Mesh = ChElasticityCosseratMesh;
    out << std::setprecision(17);
    for (int trial=0; trial<6; ++trial) {
        Mesh mesh;
        auto& v=mesh.Vertices();
        auto& t=mesh.Triangles();
        if (trial==0) {
            mesh.SetAsRectangularSection(.04,.025);
        } else if (trial==1) {
            mesh.SetAsCircularSection(.035);
        } else {
            v={{0,0},{.04,0},{.04,.01},{.01,.01},{.01,.03},{0,.03}};
            t={{0,1,3},{1,2,3},{0,3,5},{3,4,5}};
            if (trial==4) {
                for (auto& f:t) std::swap(f.y(),f.z());
            } else if (trial==5) {
                v.emplace_back(-.01,-.02);
                v.emplace_back(-.02,-.01);
                v.emplace_back(-.01,-.01);
                t.emplace_back(6,7,8);
            }
        }
        if (trial<3) {
            mesh.Materials().push_back(std::make_shared<Mesh::ChSectionMaterial>(2e7,8e6));
        } else {
            for (int i=0; i<int(v.size()); ++i)
                mesh.Materials().push_back(std::make_shared<Mesh::ChSectionMaterial>(2e7+1e6*i,8e6-2e5*i));
        }
        for (int k=0; k<8; ++k) {
            ChVector3d strain,curvature,force,moment;
            if (k<6) {
                (k<3 ? strain : curvature)[k%3]=1;
            } else {
                double scale=(k==6 ? 1. : -1.);
                strain=scale*ChVector3d(.004,-.003,.006);
                curvature=scale*ChVector3d(-.25,.15,-.125);
            }
            mesh.ComputeStress(force,moment,strain,curvature);
            out << trial << ',' << k;
            for (auto vec : {strain,curvature,force,moment})
                out << ',' << vec.x() << ',' << vec.y() << ',' << vec.z();
            out << '\n';
        }
    }
}

int main(int argc,char** argv) {
    if (argc!=2) return 1;
    std::ofstream mesh(argv[1]);
    if (!mesh) return 1;
    mesh_cases(mesh);
    std::cout << std::setprecision(17);
    ChMatrix66d law;
    for (int i=0; i<6; ++i)
        for (int j=0; j<6; ++j)
            law(i,j)=(i==j ? 100.+10.*i : .125*(i+1)*(j+1));
    for (int trial=0; trial<=5; ++trial) {
        std::shared_ptr<ChElasticityCosserat> elasticity;
        std::shared_ptr<ChDampingCosserat> damping;
        ChMatrix66d transform;
        if (trial<2) {
            auto simple=std::make_shared<ChElasticityCosseratSimple>();
            simple->SetYoungModulus(2e7);
            simple->SetShearModulus(8e6);
            if (trial==0) simple->SetAsCircularSection(.035);
            else simple->SetAsRectangularSection(.025,.04);
            elasticity=simple;
        } else if (trial==2) {
            auto advanced=std::make_shared<ChElasticityCosseratAdvanced>();
            advanced->SetYoungModulus(2e7);
            advanced->SetShearModulus(8e6);
            advanced->SetAsRectangularSection(.04,.025);
            advanced->SetSectionRotation(.37);
            advanced->SetShearRotation(-.25);
            advanced->SetCentroid(.004,-.007);
            advanced->SetShearCenter(-.01,.003);
            elasticity=advanced;
        } else if (trial==3) {
            elasticity=std::make_shared<ChElasticityCosseratAdvancedGeneric>(
                18000.,1.2,1.35,2.5,7400.,5100.,.37,.004,-.007,-.25,-.01,.003);
        } else if (trial==4) {
            auto generic=std::make_shared<ChElasticityCosseratGeneric>();
            generic->Ematrix()=law;
            elasticity=generic;
        } else {
            auto full=std::make_shared<ChElasticityCosseratAdvancedGenericFPM>(
                law,.37,.004,-.007,-.25,-.01,.003);
            full->UpdateStiffnessMatrix();
            transform=full->GetTransformMatrix();
            elasticity=full;
        }
        if (trial%2==0) {
            auto linear=std::make_shared<ChDampingCosseratLinear>();
            linear->SetDampingCoefficientsRe({1,2,3});
            linear->SetDampingCoefficientsRk({.25,.375,.5});
            damping=linear;
        } else {
            damping=std::make_shared<ChDampingCosseratRayleigh>(elasticity,1./128);
        }
        ChBeamSectionCosserat section(std::make_shared<ChInertiaCosseratSimple>(),elasticity,nullptr,damping);
        for (int k=0; k<8; ++k) {
            ChVector3d strain, curvature, rate, spin;
            if (k<6) {
                (k<3 ? strain : curvature)[k%3]=1./32;
                (k<3 ? spin : rate)[k%3]=-1./8;
            } else {
                double scale=(k==6 ? 1. : -1.);
                strain=scale*ChVector3d(.004,-.003,.006);
                curvature=scale*ChVector3d(-.25,.15,-.125);
                rate=scale*ChVector3d(.01,.25,-.2);
                spin=scale*ChVector3d(.5,-.375,.125);
            }
            ChVector3d force, moment, fd, md;
            ChMatrix66d K,R;
            section.ComputeStress(force,moment,strain,curvature);
            section.ComputeStiffnessMatrix(K,strain,curvature);
            damping->ComputeStress(fd,md,rate,spin);
            damping->ComputeDampingMatrix(R,rate,spin);
            std::cout << trial << ',' << k;
            for (auto v : {strain,curvature,rate,spin,force,moment,fd,md})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            auto print=[](const ChMatrix66d& m) {
                for (int i=0; i<6; ++i) for (int j=0; j<6; ++j) std::cout << ',' << m(i,j);
            };
            print(K); print(R);
            if (trial==5) print(transform);
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out/cosserat-mesh.csv" > "$out/cosserat-section.csv"
awk -F, 'NF!=($1==5 ? 134 : 98) || /nan|inf/ {exit 1} END {if (NR!=48) exit 1}' "$out/cosserat-section.csv"
awk -F, 'NF!=14 || /nan|inf/ {exit 1} END {if (NR!=48) exit 1}' "$out/cosserat-mesh.csv"
