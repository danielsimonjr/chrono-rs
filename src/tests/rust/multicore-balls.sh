#!/usr/bin/env bash
# Usage: bash multicore-balls.sh BUILD OUT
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
# Normal-only NSC harness. Exercise original PRIMS, normal projection,
# inverse diagonal and Jacobi solver. Build the tiny dense Schur reference
# independently of the Rust sweep, sparse contact rows and matrix-free product.
prims="$root/src/chrono/collision/multicore"
mc="$root/src/chrono_multicore"
cat >"$tmp/config.h" <<'CPP'
#include "chrono/ChConfig.h"
#undef USE_COLLISION_DOUBLE
#define USE_COLLISION_DOUBLE
#undef CHRONO_SIMD_ENABLED
CPP
{
cat <<'CPP'
#include "chrono/multicore_math/utility.h"
#include <Eigen/Dense>
#include <iomanip>
#include <iostream>
#include <vector>
#include <omp.h>
using namespace chrono;
static_assert(sizeof(real)==8);
static real edge_radius=0.1;
using VectorType=Eigen::VectorXd;
using SparseMatrixType=Eigen::MatrixXd;
CPP
sed -n '/^inline uint snap_to_box(/,/^}/p' "$prims/ChCollisionUtils.h"
sed -n '/^bool sphere_sphere(/,/^}/p; /^bool box_sphere(/,/^}/p' "$prims/ChNarrowphasePRIMS.cpp"
sed -n '/^enum class SolverMode {/,/^};/p' "$mc/ChMulticoreDefines.h"
cat <<'CPP'
struct Collision {
    uint num_rigid_contacts, num_rigid_particle_contacts=0;
};
struct Manager {
    Collision *cd_data;
    uint num_constraints, num_unilaterals, num_bilaterals=0, num_particles=0;
    struct {
        struct {
            SolverMode solver_mode=SolverMode::NORMAL, local_solver_mode=SolverMode::NORMAL;
            bool compute_N=true, test_objective=false;
            real tolerance_objective=0, tol_speed=0;
        } solver;
    } settings;
    struct { struct { real residual, objective_value; } solver; } measures;
    struct { SparseMatrixType Nschur, D_T, M_invD; VectorType E; } host_data;
    struct Particle { real contact_mu; } *node_container=nullptr;
};
struct ChConstraintRigidRigid {
    Manager *data_manager;
    void func_Project_normal(int, const vec2*, const real*, real*);
};
struct ChProjectConstraints {
    ChConstraintRigidRigid c;
    VectorType cohesion;
    void operator()(real* gamma) {
        for(int i=0;i<cohesion.size();++i)
            c.func_Project_normal(i,nullptr,cohesion.data(),gamma);
    }
};
struct ChSchurProduct {
    Manager *m;
    void operator()(const VectorType& v,VectorType& out) { out=m->host_data.Nschur*v; }
};
struct ChSolverMulticore {
    Manager* data_manager;
    void ComputeInverseDiagonal(const SparseMatrixType&, VectorType&);
};
struct ChSolverMulticoreJacobi:ChSolverMulticore {
    int current_iteration;
    VectorType ml,ml_old;
    void AtIterationEnd(real,real){}
    uint Solve(ChSchurProduct&, ChProjectConstraints&, const uint, const uint, const VectorType&, VectorType&);
};
CPP
sed -n '/^void ChConstraintRigidRigid::func_Project_normal(/,/^}/p' "$mc/constraints/ChConstraintRigidRigid.cpp"
sed -n '/^void ChSolverMulticore::ComputeInverseDiagonal(/,/^}/p' "$mc/solver/ChSolverMulticore.cpp"
sed -n '/^uint ChSolverMulticoreJacobi::Solve(/,/^}/p' "$mc/solver/ChSolverMulticoreJacobi.cpp"
cat <<'CPP'
struct Ball { real3 x,v; real mass=1; };
struct Box { real3 x,half; };
struct Row { int i,j; real3 n; real gap; };
int main(){
    std::cout<<std::setprecision(17);
    int actual=0;
    #pragma omp parallel
    {
        #pragma omp single
        actual=omp_get_num_threads();
    }
    if(actual!=omp_get_max_threads()) return 1;
    Eigen::setNbThreads(1);
    const real h=0.002, radius=.15, separation=.02;
    const std::vector<Box> boxes={
        {{0,0,-.1},{2,2,.1}}, {{-2.1,0,.5},{.1,2, .5}}, {{2.1,0,.5},{.1,2,.5}},
        {{0,-2.1,.5},{2,.1,.5}}, {{0,2.1,.5},{2,.1,.5}}
    };
    for(int scene=0;scene<2;++scene){
        std::vector<Ball> balls;
        for(int x=-2;x<=2;++x)
            for(int y=-2;y<=2;++y)
                balls.push_back({real3(.4*x,.4*y,1),real3(0)});
        // Two layers, unequal masses, plus a separate ball approaching a wall.
        if(scene){
            balls.resize(8);
            for(int i=0;i<8;++i)
                balls.push_back({balls[i].x+real3(0,0,.31),real3(0),2});
            balls.push_back({real3(1.5,0,.5),real3(1,0,0)});
        }
        int count=balls.size();
        for(int step=1;step<=384;++step){
            std::vector<std::vector<Row>> rows(count);
            #pragma omp parallel for schedule(static)
            for(int i=0;i<count;++i){
                real3 n,a,b;
                real gap,eff;
                for(int k=0;k<(int)boxes.size();++k)
                    if(box_sphere(boxes[k].x,quaternion(1,0,0,0),boxes[k].half,balls[i].x,radius,
                                  separation,n,gap,a,b,eff))
                        rows[i].push_back({i,-1-k,n,gap});
                for(int j=0;j<i;++j)
                    if(sphere_sphere(balls[j].x,radius,balls[i].x,radius,separation,n,gap,a,b,eff))
                        rows[i].push_back({i,j,n,gap});
            }
            std::vector<Row> contacts;
            for(auto& block:rows) contacts.insert(contacts.end(),block.begin(),block.end());
            const uint m=contacts.size();
            Collision cd{m};
            Manager state{&cd,m,m};
            auto& data=state.host_data;
            data.D_T.setZero(m,3*count);
            VectorType bias(m),free_v(3*count),inverse(3*count);
            for(int i=0;i<count;++i){
                for(int k=0;k<3;++k){
                    free_v[3*i+k]=balls[i].v[k]-(k==2?h*9.81:0);
                    inverse[3*i+k]=1./balls[i].mass;
                }
            }
            for(int row=0;row<(int)m;++row){
                auto& c=contacts[row];
                for(int k=0;k<3;++k){
                    data.D_T(row,3*c.i+k)=c.n[k];
                    if(c.j>=0) data.D_T(row,3*c.j+k)=-c.n[k];
                }
                bias[row]=std::max(c.gap*(1/h),-10000.);
            }
            data.M_invD=inverse.asDiagonal()*data.D_T.transpose();
            data.Nschur=data.D_T*data.M_invD;
            data.E.setZero(m);
            ChProjectConstraints project{{&state},VectorType::Zero(m)};
            ChSchurProduct product{&state};
            ChSolverMulticoreJacobi solver;
            solver.data_manager=&state;
            VectorType gamma=VectorType::Zero(m);
            solver.Solve(product,project,64,m,-data.D_T*free_v-bias,gamma);
            const VectorType v=free_v+data.M_invD*gamma;
            for(int i=0;i<count;++i){
                balls[i].v=real3(v[3*i],v[3*i+1],v[3*i+2]);
                balls[i].x+=balls[i].v*h;
            }
            // Every pre-step count, total impulse and probe trajectory.
            // Additional probes cover both layers and the wall.
            std::cout<<scene<<','<<step<<','<<m<<','<<gamma.sum();
            for(int i:{0,8,count-1}){
                auto& s=balls[i];
                std::cout<<','<<s.x.x<<','<<s.x.y<<','<<s.x.z<<','<<s.v.x<<','<<s.v.y<<','<<s.v.z;
            }
            std::cout<<'\n';
        }
    }
}
CPP
} >"$tmp/reference.cpp"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -ffp-contract=off -fopenmp \
    -I"$root/src" -I"$build" -isystem "$eigen" -include "$tmp/config.h" \
    "$tmp/reference.cpp" "$root/src/chrono/multicore_math/"{real3,real4}.cpp -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" >"$out/cpp.csv"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=8 "$tmp/reference" >"$tmp/eight.csv"
cmp "$out/cpp.csv" "$tmp/eight.csv"
