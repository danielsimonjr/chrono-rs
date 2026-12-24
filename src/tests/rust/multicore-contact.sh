#!/usr/bin/env bash
# Usage: bash multicore-contact.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Exercise upstream projection, bias and compliance bodies verbatim. Supply
# just the arrays they consume instead of constructing the whole data manager.
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
constraints="$root/src/chrono_multicore/constraints"
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono/ChConfig.h"
#undef USE_COLLISION_DOUBLE
#define USE_COLLISION_DOUBLE
#undef CHRONO_SIMD_ENABLED
#include "chrono/multicore_math/types.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>
#include <omp.h>
using namespace chrono;
static_assert(sizeof(real)==8);
template<class T> using custom_vector=std::vector<T>;
using VectorType=std::vector<real>;
CPP
sed -n '/^enum class SolverMode {/,/^};/p' "$root/src/chrono_multicore/ChMulticoreDefines.h" >>"$tmp/reference.cpp"
cat >>"$tmp/reference.cpp" <<'CPP'
struct Collision {
    uint num_rigid_contacts;
    std::vector<vec2> bids_rigid_rigid;
    VectorType dpth_rigid_rigid;
};
struct Manager {
    Collision* cd_data;
    struct {
        struct {
            SolverMode solver_mode,local_solver_mode;
            real alpha,contact_recovery_speed;
        } solver;
    } settings;
    struct {
        std::vector<real3> fric_rigid_rigid;
        std::vector<real4> compliance_rigid_rigid;
        VectorType coh_rigid_rigid,b,E;
    } host_data;
};
struct ChConstraintRigidRigid {
    Manager* data_manager;
    real inv_h,inv_hpa,inv_hhpa;
    void func_Project_normal(int,const vec2*,const real*,real*);
    void func_Project_sliding(int,const vec2*,const real3*,const real*,real*);
    void func_Project_spinning(int,const vec2*,const real3*,real*);
    void Project(real*);
    void Build_b();
    void Build_E();
};
CPP
sed -n '/^bool Cone_generalized_rigid(/,/^}/p' "$constraints/ChConstraintUtils.cpp" >>"$tmp/reference.cpp"
sed -n -E '/^void ChConstraintRigidRigid::(func_Project_[a-z]+|Project|Build_b|Build_E)\(/,/^}/p' \
    "$constraints/ChConstraintRigidRigid.cpp" >>"$tmp/reference.cpp"
cat >>"$tmp/reference.cpp" <<'CPP'
void emit(const VectorType& a) {
    for (auto x:a) std::cout << ',' << x;
}
void run(int layout,int stage,double dt,double alpha,double speed) {
    // N, U, V, spin, roll-U, roll-V, slide, roll, spin, cohesion.
    const double rows[][10] = {
        { 1, .2, -.1, .1, 0, .05, .4f, .2, .15, 0},
        {-3, .5, .5, -1, 0, 1, .4f, 0, 0, .7},
        { 0, 1, -1, -.2, -.5, 1, .4f, .1, .2, 0},
        {-2, 3, 4, 6, 3, -4, .8, .2, .3, .25},
        { 2, -1, .7, 3, -1, 4, .7, .25, .08, .9},
        { 2, 3, 4, -2, .1, 0, 0, .1, .25, .1},
        {-.1, 4, 0, 1, 1, 1, 0, 0, 0, .3},
        {-.6, 0, 0, 1, 2, -1, .33, .1, .1, 1},
        { 3, 1, 0, 2, 0, 0, .3, 0, 0, .7},
        { 1e-15, 1e-5, 1e-6, .4, 1, 1, .3, .2, .3, 0},
        { 1e-15, 1e-17, 0, 0, 0, 0, .9, .3, .1, 0},
        {-1, -2, 0, 0, 0, 2, .5, .02, .3, 0},
        { 4, 1, 0, -3, -.6, .8, .25, .25, .1, 0},
    };
    const uint n=sizeof(rows)/sizeof(rows[0]);
    Collision cd{n};
    cd.bids_rigid_rigid.resize(n);
    Manager data{&cd};
    data.settings.solver={SolverMode(layout),SolverMode(stage),alpha,speed};
    auto& h=data.host_data;
    VectorType gamma((layout==0?1:layout==1?3:6)*n);
    h.b.resize(gamma.size());
    h.E.resize(gamma.size());
    std::cout << layout << ',' << stage << ',' << dt << ',' << alpha << ',' << speed << ',' << n;
    for(uint i=0;i<n;i++){
        const auto& r=rows[i];
        gamma[i]=r[0];
        if(layout>=1) std::copy_n(r+1,2,&gamma[n+2*i]);
        if(layout==2) std::copy_n(r+3,3,&gamma[3*n+3*i]);
        real depth=(int(i)-9)*.013;
        cd.dpth_rigid_rigid.push_back(depth);
        h.fric_rigid_rigid.emplace_back(r[6],r[7],r[8]);
        h.coh_rigid_rigid.push_back(r[9]);
        real c=i*1e-7;
        h.compliance_rigid_rigid.emplace_back(c,2*c,3*c,4*c);
        emit({depth,r[9],r[6],r[7],r[8],c,2*c,3*c,4*c});
    }
    ChConstraintRigidRigid constraint{&data,1/dt,1/(dt+alpha),(1/dt)*(1/(dt+alpha))};
    emit(gamma);
    constraint.Build_b();
    constraint.Build_E();
    constraint.Project(gamma.data());
    emit(h.b);
    emit(h.E);
    emit(gamma);
    std::cout << '\n';
}
int main(){
    std::cout << std::setprecision(17);
    for(int layout=0;layout<=2;layout++)
        for(int stage=0;stage<=layout;stage++){
            run(layout,stage,.001,0.,10000.); // demo_MCORE_ballsNSC settings
            run(layout,stage,.002,0.,1.7);
            run(layout,stage,.01,.03,.25);
            run(layout,stage,.01,0.,-1.);
        }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -ffp-contract=off -fopenmp \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" >"$out/cpp.csv"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=8 "$tmp/reference" >"$tmp/eight.csv"
cmp "$out/cpp.csv" "$tmp/eight.csv"
