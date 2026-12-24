#!/usr/bin/env bash
# bash fluid-piston.sh BUILD OUT [--tank]
# Host replay of the original demo's delayed wave and CfdCalcDvDt_D pair
# force. The marker projection, kernel weights and RK2 loop are independent.
# Default: four fluid samples between one piston and one fixed wall, no gravity.
# --tank: three-dimensional gravity tank and five free-surface gauges.
# Each tank row contains step, piston force, fixed-wall force, piston impulse,
# fixed-wall impulse (each XYZ), then five pairs of count and max height.
set -euo pipefail
case "${3:-}" in
    "") name=fluid-piston; opt=-O0 ;;
    --tank) name=fluid-tank; opt=-O2 ;;
    *) echo "unknown scenario" >&2; exit 1 ;;
esac
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/host.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <iomanip>
#include "chrono/functions/ChFunctionBase.h"
#include "chrono/utils/ChConstants.h"
using namespace chrono;
using Real = double;
struct Real3 { Real x,y,z; };
struct Real4 { Real x,y,z,w; };
Real3 operator*(Real s,Real3 v){return {s*v.x,s*v.y,s*v.z};}
Real3 operator/(Real3 v,Real s){return (1/s)*v;}
Real3 operator-(Real3 v, Real3 w){return {v.x-w.x,v.y-w.y,v.z-w.z};}
Real3 operator+(Real3 v, Real3 w){return {v.x+w.x,v.y+w.y,v.z+w.z};}
Real dot(Real3 v,Real3 w){return v.x*w.x+v.y*w.y+v.z*w.z;}
Real4 mR4(Real3 v,Real w){return {v.x,v.y,v.z,w};}
Real4 mR4(Real x){return {x,x,x,x};}
Real square(Real x){return x*x;}
bool IsBceMarker(Real x){return x>=0;}
bool IsFluidParticle(Real x){return x<0;}
enum class ViscosityMethod {ARTIFICIAL_UNILATERAL, LAMINAR};
struct {
    Real volume0=0, free_surface_threshold=2.4;
    Real h=0.025, markerMass=0.015625, Cs=40, epsMinMarkersDis=0.01;
    Real density_delta=0.1, artificial_viscosity=0.02, mu0=1;
    bool use_delta_sph=true;
    ViscosityMethod viscosity_method;
} paramsD;
CPP
sed -n '/^class WaveFunction : public ChFunction {/,/^};/p' \
    "$root/src/demos/fsi/sph/demo_FSI-SPH_WaveTank.cpp" >> "$tmp/host.cpp"
echo 'Real4' >> "$tmp/host.cpp"
sed -n '/^CfdCalcDvDt_D(Real3/,/^}/p' "$root/src/chrono_fsi/sph/physics/SphForceWCSPH.cu" >> "$tmp/host.cpp"
if [[ $name == fluid-tank ]]; then
    rhs="$root/src/chrono_fsi/sph/physics/SphForceWCSPH.cu"
    cat >> "$tmp/host.cpp" <<'CPP'
Real3 operator-(Real3 v) { return {-v.x,-v.y,-v.z}; }
void accumulate(Real& nabla_r, Real3 dist3, Real3 gradW) {
CPP
    sed -n '/^__global__ void CfdCalcRHS_D(/,/^}/ {
        /nabla_r += paramsD.volume0/p
    }' "$rhs" >> "$tmp/host.cpp"
    cat >> "$tmp/host.cpp" <<'CPP'
}
bool is_surface(Real nabla_r) {
    constexpr int index=0;
    int sortedFreeSurfaceIdD[1];
CPP
    sed -n '/^__global__ void CfdCalcRHS_D(/,/^}/ {
        /sortedFreeSurfaceIdD\[index\] = /p
    }' "$rhs" >> "$tmp/host.cpp"
    echo '    return sortedFreeSurfaceIdD[index] != 0; }' >> "$tmp/host.cpp"
    cat "$(dirname "$0")/fluid-tank.cpp" >> "$tmp/host.cpp"
else
cat >> "$tmp/host.cpp" <<'CPP'
constexpr double dt=1./4096, h=.025, stroke=.001, delay=.125, hz=2;
struct State {double x,v,rho;};
using Row=std::array<State,6>;
double weight(double r){
    double q=std::abs(r)/h;
    return q>=2 ? 0 : (std::pow(2-q,3)-4*std::pow(std::max(1-q,0.),3))/(4*CH_PI*h*h*h);
}
double derivative(double r){
    double q=std::abs(r)/h;
    if (q>=2 || q<1e-8) return 0;
    return r*(q<1 ? .75*(3*q-4) : -.75*square(2-q)/q)/(CH_PI*std::pow(h,5));
}
double rates(Row p,Row& out,double piston_acc) {
    double pressure[6]={};
    const double scale=1000*1600./7;
    for(int i=0;i<4;++i) pressure[i]=scale*(std::pow(p[i].rho/1000,7)-1);
    for(int i=4;i<6;++i){
        double sum=0, speed=0;
        for(int j=0;j<4;++j){
            double r=p[i].x-p[j].x, w=weight(r);
            sum+=w;
            speed+=p[j].v*w;
            pressure[i]+=w*(pressure[j]-(i==4?piston_acc:0)*r*p[j].rho);
        }
        if(sum<=1e-8) throw std::runtime_error("uncovered wall");
        p[i].v=2*p[i].v-speed/sum;
        pressure[i]/=sum;
        p[i].rho=1000*std::pow(1+pressure[i]/scale,1./7);
    }
    double reaction=0, max_speed=0;
    for(int i=0;i<4;++i){
        out[i]={p[i].v,0,0};
        for(int j=0;j<6;++j) if(j!=i){
            double r=p[i].x-p[j].x;
            if(std::abs(r)>=2*h) continue;
            auto k=CfdCalcDvDt_D({derivative(r),0,0},{r,0,0},std::abs(r),{}, {},
                {p[i].v,0,0},{p[j].v,0,0},{p[i].rho,pressure[i],1,-1},
                {p[j].rho,pressure[j],1,j<4 ? -1. : (j==4 ? 1. : 0.)}, &max_speed);
            out[i].v+=k.x;
            out[i].rho+=k.w;
            if(j==4) reaction-=paramsD.markerMass*k.x;
        }
    }
    return reaction;
}
Row advance(Row p,const Row& k,double t){
    for(int i=0;i<4;++i){
        p[i].x+=t*k[i].x;
        p[i].v+=t*k[i].v;
        p[i].rho+=t*k[i].rho;
    }
    return p;
}
CPP
cat >> "$tmp/host.cpp" <<'CPP'
int main() {
    std::cout<<std::setprecision(17);
    WaveFunction wave(delay,stroke,hz);
    for(int mode=0;mode<2;++mode) {
        paramsD.viscosity_method=mode ? ViscosityMethod::ARTIFICIAL_UNILATERAL : ViscosityMethod::LAMINAR;
        Row p={}, k={};
        for(int i=0;i<4;++i) p[i]={(1+i)*h,0,1000};
        p[5]={5*h,0,0};
        double impulse=0;
        for(int i=0;i<4608;++i){
            const double t=i*dt, omega=CH_2PI*hz;
            const double phase=omega*(t-delay);
            // Exact derivatives of the active cosine segment, right limit at onset.
            const double v=t<delay?0:.5*stroke*omega*std::sin(phase);
            const double a=t<delay?0:.5*stroke*omega*omega*std::cos(phase);
            p[4]={wave.GetVal(t),v,0};
            rates(p,k,a);
            auto mid=advance(p,k,dt/2);
            mid[4].x+=(v+a*dt/4)*dt/2;
            mid[4].v+=a*dt/2;
            double f=rates(mid,k,a);
            p=advance(p,k,dt);
            impulse+=dt*f;
            if(i==512 || (i+1)%64==0){
                std::cout<<mode<<','<<i+1<<','<<p[4].x<<','<<v<<','<<a<<','<<f<<','<<impulse;
                for(int j=0;j<4;++j) std::cout<<','<<p[j].x<<','<<p[j].v<<','<<p[j].rho;
                std::cout<<'\n';
            }
            if(i==2559) impulse=0;
        }
    }
}
CPP
fi
"${CXX:-$compiler}" -std=c++17 "$opt" -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/host.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/host"
"$tmp/host" > "$out/$name.csv"
