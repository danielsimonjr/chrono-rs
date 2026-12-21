#!/usr/bin/env bash
# Host reference for utest_DEM_meshrolling. No CUDA compiler or device required.
# Run: [CHRONO_ROOT=/path/to/chrono] dem-mesh-rolling.sh OUT [--seam]
# Rows: step,time,xyz,vxyz,omegaY,KE (unit test convention),normal load.
# --seam uses two triangles sharing one friction history in both face orders.
# Rows contain order, step, time, post-step position, velocity, spin, physical KE,
# test KE, mesh force, mesh torque, grain torque, hit count, then per incoming
# hit its face, overlap, world point and world normal into the grain.
set -euo pipefail
case "${2:-}" in
    "") seam=0 ;;
    --seam) seam=1 ;;
    *) echo "unknown scenario" >&2; exit 1 ;;
esac
root=${CHRONO_ROOT:-$(cd "$(dirname "$0")/../../.." && pwd)}
mkdir -p "${1:?Provide the output directory}"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-mesh-rolling.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
src=$root/src/chrono_dem/gpu
# Run the helper arithmetic in unscaled double precision like the Rust
# backend. No quantized subdomain indexing, atomics or SU conversion.
host() { sed -E 's/__device__//g; s/\bfloat\b/double/g; s/([0-9.])f\b/\1/g'; }
sed -n '/float3 computeFrictionForces_matBased(/q;
    /void computeSingleStepDisplacement(/,/^}/p;
    /void computeMultiStepDisplacement(/,/^}/p;
    /void updateMultiStepDisplacement(/,/^}/p;
    /float3 computeFrictionForces(/,/^}/p;
    /float3 computeRollingAngAcc(/,/^}/p' "$src/ChDemHelpers.cuh" | host > "$tmp/helpers.inc"
mesh=$src/ChDemSMCtrimesh.cu
sed -n '/^ *float hertz_force_factor = sqrt(abs(depth)/p;
    /^ *float3 force_accum = hertz_force_factor/p;
    /force_accum = force_accum - hertz_force_factor .*Gamma_n_s2m_SU/p' "$mesh" | host > "$tmp/mesh.inc"
sed -n '/^ *float hertz_force_factor = sqrt(abs(depth)/,$ {
    /sphere_AngAcc = sphere_AngAcc + Cross(-1.f \* normal, tangent_force)/p
}' "$mesh" | host > "$tmp/torque.inc"
test "$(wc -l < "$tmp/mesh.inc")" -eq 3
test "$(wc -l < "$tmp/torque.inc")" -eq 1
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>
using std::abs;

struct float3 { double x,y,z; };
float3 make_float3(double x,double y,double z){return {x,y,z};}
float3 operator+(float3 a,float3 b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
float3 operator-(float3 a,float3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
float3 operator*(float3 a,double b){return {a.x*b,a.y*b,a.z*b};}
float3 operator*(double b,float3 a){return a*b;}
float3 operator/(float3 a,double b){return {a.x/b,a.y/b,a.z/b};}
double Dot(float3 a,float3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
double Length(float3 a){return std::sqrt(Dot(a,a));}
float3 Cross(float3 a,float3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}

enum class CHDEM_FRICTION_MODE {FRICTIONLESS,SINGLE_STEP,MULTI_STEP};
enum class CHDEM_ROLLING_MODE {NO_RESISTANCE,SCHWARTZ};
constexpr double radius=.5, mass=6*4*3.141592653589793/3*radius*radius*radius;
constexpr double inertia=.4*mass*radius*radius, dt=1e-4;
struct Params {
    CHDEM_FRICTION_MODE friction_mode=CHDEM_FRICTION_MODE::MULTI_STEP;
    CHDEM_ROLLING_MODE rolling_mode=CHDEM_ROLLING_MODE::SCHWARTZ;
    double TIME_UNIT=1, LENGTH_UNIT=1, sphereInertia_by_r=inertia/radius, sphereRadius_SU=radius;
    double stepSize_SU=dt, K_n_s2m_SU=1e11, Gamma_n_s2m_SU=1e4;
};
struct Data { float3 contact_history_map[1]{}; };
namespace ChSystemDem_impl { using GranSphereDataPtr=Data*; using GranParamsPtr=Params*; }
#define ABORTABORTABORT(msg) throw std::runtime_error(msg)
#include "helpers.inc"

CPP
if (( seam )); then
    # Preserve user units in the CPU replay. The device contact routine
    # normally receives an integer radius in internal simulation units.
    sed -n '/double3 face_normal(/,/^}/p' "$src/ChDemGpuMathUtils.cuh" | host > "$tmp/collision.inc"
    sed -n '/bool snap_to_face(/,/^}/p; /bool face_sphere_cd(/,/^}/p' "$src/ChDemCollision.cuh" | host |
        sed 's/const int radius/const double radius/' >> "$tmp/collision.inc"
    sed -n '/^float ChSystemDem_impl::ComputeTotalKE(/,/^}/ {
        /return 0.5 \* m \* v2_UU/p
    }' "$root/src/chrono_dem/physics/ChSystemDem_impl.cpp" > "$tmp/energy.inc"
    test "$(wc -l < "$tmp/energy.inc")" -eq 1
    cat "$(dirname "$0")/dem-mesh-seam.cpp" >> "$tmp/reference.cpp"
else
cat >> "$tmp/reference.cpp" <<'CPP'
int main(int argc, char** argv) {
    // The fixture stays in the strict interior of the single horizontal
    // triangle, so its closest point is the vertical projection.
    std::ifstream input(argv[1]);
    float3 vertices[3]{};
    int count=0, faces=0;
    for (std::string token;input>>token;) {
        if (token=="v" && count<3) {
            auto& v=vertices[count++];
            input>>v.x>>v.y>>v.z;
        } else if (token=="f") {
            std::string a,b,c;
            input>>a>>b>>c;
            if (a!="1//1" || b!="2//1" || c!="3//1") return 1;
            ++faces;
        }
    }
    if (count!=3 || faces!=1) return 1;
    Params params;
    Params *gran_params=&params, *mesh_params=&params;
    Data history;
    const float3 normal{0,0,1};
    const double m_eff=mass*100/(100+mass);
    float3 p{1,-1,.5}, v{1,0,0}, spin{};
    std::cout<<std::setprecision(17);
    for (int i=1;i<=30000;++i) {
        const double depth=p.z-radius;
        for(int j=0;j<3;++j){
            auto a=vertices[j], b=vertices[(j+1)%3];
            if (a.z!=0 || Cross(b-a,p-a).z<=0) return 2;
        }
        float3 force{}, sphere_AngAcc{};
        if (depth<0) {
            const auto delta=-depth*normal, Rc=(radius+depth/2)*normal;
            auto relative=v-Cross(spin,Rc);
            auto vrel_n=Dot(relative,normal)*normal;
            #include "mesh.inc"
            auto rolling=computeRollingAngAcc(&history,&params,.0008,0,force_accum,spin,{},Rc);
            auto tangent_force=computeFrictionForces(&params,&history,0,.2,1e7,1e4,
                hertz_force_factor,m_eff,force_accum,relative-vrel_n,normal);
            #include "torque.inc"
            sphere_AngAcc=sphere_AngAcc+rolling;
            force=force_accum+tangent_force;
        } else {
            history={};
        }
        v=v+dt*(force/mass-980*normal);
        spin=spin+dt*sphere_AngAcc;
        p=p+dt*v;
        // The upstream acceptance test uses mesh mass 100
        // here, although the actual sphere mass from density is pi.
        const double ke=50*Dot(v,v)+5*Dot(spin,spin);
        bool stop=i*dt>.1 && ke<.001;
        if (i<=8 || i%250==0 || ke<.0011 || stop)
            std::cout<<i<<','<<i*dt<<','<<p.x<<','<<p.y<<','<<p.z<<','
                     <<v.x<<','<<v.y<<','<<v.z<<','<<spin.y<<','<<ke<<','<<force.z<<'\n';
        if (stop) return p.x>1 && abs(p.z-(.5-std::pow(98000./1e11,2./3)))<1e-3 ? 0:3;
    }
    return 4;
}
CPP
fi
"${CXX:-c++}" -std=c++17 -O0 -g0 "$tmp/reference.cpp" -o "$tmp/reference"
"$tmp/reference" "$root/data/testing/dem/one_facet.obj" > "$1/cpp.csv"
