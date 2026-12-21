#!/usr/bin/env bash
# CPU host probe of Chrono's LiDAR raygen and box slab predicates in the
# demo_SEN_lidar.cpp scene. Does not require or exercise an OptiX device.
# CSV: case,row,column,first,last,time,body(-1 miss),range,intensity,point xyz.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/lidar-window.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
shaders=$root/src/chrono_sensor/optix/shaders
sed -n '/void basis_from_quaternion(/,/^}/p; /float4 nlerp(/,/^}/p' "$shaders/device_utils.cuh" > "$tmp/device.inc"
sed -n '/void __raygen__lidar_single()/,/PerRayData_lidar prd_lidar =/p' "$shaders/lidar_raygen.cu" |
    sed -n '/float phi =/,/float3 ray_direction =/p' > "$tmp/rays.inc"
sed -n '/float3 t0 =/,/float dist_far =/p' "$shaders/box.cu" > "$tmp/slabs.inc"
sed -n '/m_end_time = m_end_time >/p' "$shaders/../ChOptixGeometry.cpp" > "$tmp/interval.inc"
test -s "$tmp/interval.inc"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemSMC.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>

using namespace chrono;
using std::max;

// Host equivalents of the CUDA vector operations used by the extracted snippets.
namespace host {
struct float3 { float x,y,z; };
float3 make_float3(float x,float y,float z) {return {x,y,z};}
float3 make_float3(float n) {return {n,n,n};}
float3 vec(const ChVector3d& v) {return {float(v.x()),float(v.y()),float(v.z())};}
ChVector3d world(float3 v) {return {v.x,v.y,v.z};}
float3 operator+(float3 a,float3 b) {return {a.x+b.x,a.y+b.y,a.z+b.z};}
float3 operator-(float3 a,float3 b) {return {a.x-b.x,a.y-b.y,a.z-b.z};}
float3 operator*(float3 a,float t) {return {a.x*t,a.y*t,a.z*t};}
float3 operator/(float3 a,float3 b) {return {a.x/b.x,a.y/b.y,a.z/b.z};}
float3 fminf(float3 a,float3 b) {return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)};}
float3 fmaxf(float3 a,float3 b) {return {max(a.x,b.x),max(a.y,b.y),max(a.z,b.z)};}
float fminf(float3 a) {return std::min({a.x,a.y,a.z});}
float fmaxf(float3 a) {return max({a.x,a.y,a.z});}
float3 normalize(float3 v) {return vec(world(v).GetNormalized());}
template <typename T> T lerp(T a,T b,float t) {return a+(b-a)*t;}
struct float4 {float x,y,z,w;};
float4 quaternion(const ChQuaterniond& q) {return {float(q.e0()),float(q.e1()),float(q.e2()),float(q.e3())};}
float4 lerp(float4 a,float4 b,float t) {
    return {lerp(a.x,b.x,t),lerp(a.y,b.y,t),lerp(a.z,b.z,t),lerp(a.w,b.w,t)};
}
float4 normalize(float4 q) {return quaternion(ChQuaterniond(q.x,q.y,q.z,q.w).GetNormalized());}
#define __device__
#define __inline__ inline
#include "device.inc"

struct Sensor {float t0,t1;float3 pos0,pos1;float4 rot0,rot1;};
struct Box {ChFrame<> start,end;float3 size;};

void run(int mode) {
    ChSystemSMC system;
    system.SetGravitationalAcceleration(VNULL);
    system.SetChTime(0.25);
    std::array<std::shared_ptr<ChBody>,3> bodies;
    std::array<Box,3> boxes;
    for(int i=0;i<3;++i) {
        auto size = i==0 ? float3{100,100,1} : float3{100,1,100};
        auto box = std::make_shared<ChBodyEasyBox>(size.x,size.y,size.z,1000,true,false);
        box->SetPos(i==0 ? ChVector3d(0,0,-1) : ChVector3d(0,i==1?-10:10,-3));
        box->SetFixed(i!=2);
        if(i==2) box->SetPosDt({0,4,0});
        system.AddBody(box);
        bodies[i]=box;
        boxes[i].size=size;
        boxes[i].start=box->GetVisualModelFrame();
    }
    auto mount=std::make_shared<ChBody>();
    if(mode==1) mount->SetPosDt({1,-2,0});
    system.AddBody(mount);
    ChFrame<> offset({-4,0,1});
    auto start=mount->GetVisualModelFrame()*offset;
    if(!system.DoStepDynamics(mode==2 ? 0.01 : 0.125)) throw std::runtime_error("failed step");
    if(mode==1) {
        mount->SetRot(QuatFromAngleZ(0.375));
        bodies[2]->SetRot(QuatFromAngleZ(-0.25));
    }
    for(int i=0;i<3;++i) boxes[i].end=bodies[i]->GetVisualModelFrame();
    auto end=mount->GetVisualModelFrame()*offset;
    Sensor sensor{0.25f,float(system.GetChTime()),vec(start.GetPos()),vec(end.GetPos()),
                  quaternion(start.GetRot()),quaternion(end.GetRot())};
    const auto raygen=&sensor;
    // RebuildRootStructure pads object keys at the 10 ms boundary.
    float m_start_time=sensor.t0, m_end_time=sensor.t1;
    #include "interval.inc"
    struct {float min_vert_angle,max_vert_angle,hFOV;} lidar{-.125f,.125f,float(CH_PI)};
    struct Pixel {int x,y;};
    const Pixel screen{9,2};
    for(int row=0;row<screen.y;++row) for(int col=0;col<screen.x;++col) {
        Pixel idx{col,row};
        #include "rays.inc"
        int id=-1;
        float range=100, intensity=0;
        for(int i=0;i<3;++i) {
            const auto& b=boxes[i];
            // OptixMatrixMotionTransform uses linear interpolation of 3x4 keys.
            double u=(t_traverse-m_start_time)/(m_end_time-m_start_time);
            ChVector3d center=b.start.GetPos()*(1-u)+b.end.GetPos()*u;
            ChMatrix33<> rot=b.start.GetRotMat()*(1-u)+b.end.GetRotMat()*u;
            ChMatrix33<> inv=rot.inverse();
            float3 ray_orig=vec(inv*(world(ray_origin)-center))/b.size;
            float3 ray_dir=vec(inv*world(ray_direction))/b.size;
            #include "slabs.inc"
            if(dist_near<=dist_far && dist_near>0 && dist_near<range) {
                id=i;
                range=dist_near;
                ChVector3d n=range==near.x ? VECT_X : range==near.y ? VECT_Y : VECT_Z;
                intensity=std::abs(world(ray_direction).Dot(ChVector3d(inv.transpose()*n).GetNormalized()));
            }
        }
        if(id<0) range=0;
        std::cout << mode << ',' << row << ',' << col << ',' << (col==0) << ',' << (col==screen.x-1)
                  << ',' << t_traverse << ',' << id << ',' << range << ',' << intensity
                  << ',' << x*range << ',' << y*range << ',' << z*range << '\n';
    }
}
}
int main() {
    std::cout << std::setprecision(17);
    host::run(0);
    host::run(1);
    host::run(2);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/lidar-window.csv"
