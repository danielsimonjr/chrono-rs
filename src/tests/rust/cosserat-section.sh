#!/usr/bin/env bash
# Build with an existing Chrono_core and write the section-law oracle.
# Each row: case, sample, strain6, rate6, force3, moment3, viscous force3,
# viscous moment3, K36, R36 (row major). FPM also appends transform36.
# Mesh rows: trial, sample, strain6, force3, moment3.
# Plastic rows: trial, sample, total strain6, stress6, elastic strain6,
# checkpoint13, elastoplastic tangent36 (row major).
# Inertia rows: trial, sample, mass, reference Jyy Jzz Jyz, principal Jyy
# Jzz angle, omega3 alpha3 acceleration3, quadratic6 total6, Mi36 Ri36 Ki36.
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
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/input_output/ChCheckpointBlock.h"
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

static void inertia_cases(std::ostream& out) {
    out << std::setprecision(17);
    for (int trial=0;trial<8;++trial) {
        ChInertiaCosseratSimple uniform(16,.25,.015625,.03125);
        ChInertiaCosseratAdvanced ref;
        ChInertiaCosseratMassref principal(7,-.04,.1,-.56,.35,.09);
        ChInertiaCosserat* section;
        double yy,zz,phi;
        if (trial<3) {
            if (trial==0) uniform.SetAsRectangularSection(.04,.025,2000);
            if (trial==1) uniform.SetAsCircularSection(.035,2700);
            section=&uniform;
            yy=uniform.GetInertiaJyyPerUnitLength();
            zz=uniform.GetInertiaJzzPerUnitLength();
            phi=0;
        } else if (trial==3) {
            section=&principal;
            principal.GetMainInertiasInMassReference(yy,zz,phi);
        } else {
            ref.SetMassPerUnitLength(4);
            ref.SetCenterOfMass(.125,-.25);
            if (trial==4) ref.SetInertiasPerUnitLength(.75,.25,-.1875);
            if (trial==5) ref.SetInertiasPerUnitLength(.5,.3125,-.125); // isotropic at COM
            if (trial==6) ref.SetInertiasPerUnitLength(.3125,.625,.0125);
            if (trial==7) ref.SetMainInertiasInMassReference(.075,.35,.65);
            section=&ref;
            ref.GetMainInertiasInMassReference(yy,zz,phi);
        }
        for (int sample=0;sample<5;++sample) {
            ChVector3d w(2.125,-.5,1.25),alpha(-.25,.5,-1),acc(1,2,-3);
            if (sample==0) w=VNULL;
            if (sample==3) w=-w;
            if (sample==4) alpha=acc=VNULL;
            section->compute_Ri_Ki_by_num_diff=sample==2;
            section->compute_inertia_damping_matrix=sample!=3;
            section->compute_inertia_stiffness_matrix=sample!=4;
            ChMatrix66d M,R,K;
            ChVector3d f,t,F,T;
            section->ComputeInertiaMatrix(M);
            section->ComputeInertiaDampingMatrix(R,w);
            section->ComputeInertiaStiffnessMatrix(K,w,alpha,acc);
            section->ComputeQuadraticTerms(f,t,w);
            section->ComputeInertialForce(F,T,w,alpha,acc);
            out << trial << ',' << sample << ',' << section->GetMassPerUnitLength()
                << ',' << M(4,4) << ',' << M(5,5) << ',' << -M(4,5)
                << ',' << yy << ',' << zz << ',' << phi;
            for (auto v:{w,alpha,acc,f,t,F,T})
                out << ',' << v.x() << ',' << v.y() << ',' << v.z();
            for (auto m:{&M,&R,&K})
                for (int i=0;i<6;++i) for (int j=0;j<6;++j) out << ',' << (*m)(i,j);
            out << '\n';
        }
    }
}

static void plastic_cases(std::ostream& out) {
    out << std::setprecision(17);
    for (int trial=0; trial<3; ++trial) {
        auto p=std::make_shared<ChPlasticityCosseratLumped>();
        auto m=std::make_shared<ChInertiaCosseratSimple>();
        auto k=std::make_shared<ChElasticityCosseratGeneric>();
        k->Ematrix().setZero();
        for (int i=0;i<6;++i) k->Ematrix()(i,i)=(64+32*i)*(trial ? 1 : 256);
        if (trial==2) k->Ematrix()(0,1)=k->Ematrix()(1,0)=.5;
        if (trial) {
            int i=0;
            for (auto a:{&p->n_yeld_x,&p->n_yeld_y,&p->n_yeld_z,&p->n_yeld_Mx,&p->n_yeld_My,&p->n_yeld_Mz}) {
                *a=std::make_shared<ChFunctionRamp>(2.+i,4.+i);
                ++i;
            }
            i=0;
            for (auto a:{&p->n_beta_x,&p->n_beta_y,&p->n_beta_z,&p->n_beta_Mx,&p->n_beta_My,&p->n_beta_Mz}) {
                *a=std::make_shared<ChFunctionRamp>(0.,1.+i);
                ++i;
            }
            p->nr_yeld_maxiters=15;
        }
        ChBeamSectionCosserat section(m,k,p);
        std::vector<std::unique_ptr<ChBeamMaterialInternalData>> states;
        p->CreatePlasticityData(2, states);
        int sample=0;
        for (double level:{0.,.5,1.,2.,3.,2.,1.,0.,-1.,-2.,-3.,-2.,0.,2.,3.,0.}) {
            const double a=level/32.;
            ChVector3d e(a,-2*a,1.25*a),curvature(-1.125*a,1.5*a,-.875*a),f,t,ee,ek;
            ChMatrix66d tangent;
            section.ComputeStiffnessMatrix(tangent,e,curvature,states[0].get());
            // Chrono writes the active channels and leaves the others as-is.
            states[1]->Copy(*states[0]);
            p->ComputeStressWithReturnMapping(f,t,ee,ek,*states[1],e,curvature,*states[0]);
            ChCheckpointWriter writer;
            states[1]->SaveCheckpoint(writer);
            ChCheckpointReader reader(writer.GetEntries());
            states[0]->LoadCheckpoint(reader);
            out << trial << ',' << sample++;
            for (auto v:{e,curvature,f,t,ee,ek})
                out << ',' << v.x() << ',' << v.y() << ',' << v.z();
            for (const auto& item:writer.GetEntries()) out << ',' << item.value;
            for (int i=0;i<6;++i) for (int j=0;j<6;++j) out << ',' << tangent(i,j);
            out << '\n';
        }
    }
}

int main(int argc,char** argv) {
    if (argc!=4) return 1;
    std::ofstream plastic(argv[3]);
    if (!plastic) return 1;
    plastic_cases(plastic);
    std::ofstream inertia(argv[2]);
    if (!inertia) return 1;
    inertia_cases(inertia);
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
"$tmp/probe" "$out/cosserat-mesh.csv" "$out/cosserat-inertia.csv" "$out/cosserat-plastic.csv" > "$out/cosserat-section.csv"
awk -F, 'NF!=($1==5 ? 134 : 98) || /nan|inf/ {exit 1} END {if (NR!=48) exit 1}' "$out/cosserat-section.csv"
awk -F, 'NF!=14 || /nan|inf/ {exit 1} END {if (NR!=48) exit 1}' "$out/cosserat-mesh.csv"
awk -F, 'NF!=138 || /nan|inf/ {exit 1} END {if (NR!=40) exit 1}' "$out/cosserat-inertia.csv"
awk -F, 'NF!=69 || /nan|inf/ {exit 1} END {if (NR!=48) exit 1}' "$out/cosserat-plastic.csv"
