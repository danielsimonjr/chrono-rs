#!/usr/bin/env bash
# Usage: bash core-triangle.sh BUILD OUT
# Query ChTriangle and scan a deforming grid with ChUtilsGeometry.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-triangle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include "chrono/geometry/ChTriangle.h"
#include "chrono/utils/ChUtilsGeometry.h"
using namespace chrono;
using V=ChVector3d;
void vec(V p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}
void sample(int stage, int face, const ChTriangle& input, V p) {
    ChTriangle temp;
    temp.SetPoints(input.p1,input.p2,input.p3);
    ChTriangle t;
    t = temp;
    auto a=t.p1, b=t.p2, c=t.p3;
    auto box=t.GetBoundingBox();
    auto bounds=ChTriangle::CalcBoundingBox(a,b,c);
    V n=VNULL, other=VNULL, projection=VNULL;
    bool good=t.Normal(n), inside=false;
    if (good!=ChTriangle::CalcNormal(a,b,c,other) || other!=n || box.min!=bounds.min ||
        box.max!=bounds.max || t.GetManifoldDimension()!=2 || t.GetType()!=ChGeometry::Type::TRIANGLE ||
        (good && (t.GetNormal()!=n || ChTriangle::CalcNormal(a,b,c)!=n)))
        throw std::runtime_error("inconsistent triangle geometry");
    double u, v, h=t.PointTrianglePlaneDistance(p,u,v,inside,projection);
    if (!good) {
        if (h!=std::numeric_limits<double>::max() || u!=-1 || v!=-1 || inside)
            throw std::runtime_error("degenerate projection");
        h=u=v=0;
    }
    auto closest=utils::ClosestTrianglePointToPoint(p,a,b,c);
    std::cout << stage << ',' << face;
    vec(a); vec(b); vec(c); vec(p); vec(box.min); vec(box.max); vec(t.Barycenter());
    std::cout << ',' << ChTriangle::CalcArea(a,b,c) << ',' << t.IsDegenerate() << ',' << good;
    vec(n);
    std::cout << ',' << h << ',' << u << ',' << v << ',' << inside;
    vec(projection); vec(closest);
    std::cout << ',' << (p-closest).Length() << '\n';
}
int main() {
    std::cout << std::setprecision(17);
    for (V p : {V(.25,.25,2),V(.5,.5,-1),V(-1,-1,.25),V(2,0,0),V(0,3,0),
                V(.25,-.5,0),V(-.5,.25,0),V(1,1,1),V(0,0,0)}) {
        sample(-1,0,{VNULL,VECT_X,VECT_Y},p);
        sample(-1,0,{VNULL,VECT_Y,VECT_X},p);
    }
    for(double y: {0.,.75e-10,1e-10,1.5e-10})
        sample(-1,0,{VNULL,VECT_X,V(0,y,y)},V(.5,0,0));
    sample(-1,0,{VNULL,VNULL,VNULL},V(1,-2,3));
    sample(-1,0,{V(-1,1,0),V(2,0,3),V(1,-1,2)},V(-.25,1,1));
    for(int stage=0; stage<3; ++stage) {
        auto at=[&](int i,int j) {return V(i,j,(stage==1? (i*j)%5 : 0)/8.);};
        for(int k=0;k<80;++k) {
            V p((k*7%37-2)/4.,(k*11%31-4)/4.,(k*13%23-11)/8.);
            int face=-1;
            double d=std::numeric_limits<double>::max();
            ChTriangle triangle;
            for(int j=0;j<6;++j) for(int i=0;i<8;++i) for(int f=0;f<2;++f) {
                V a=at(i,j),b=at(i+1,j),c=at(i,j+1);
                if(f) { a=at(i+1,j+1); std::swap(b,c); }
                auto q=utils::ClosestTrianglePointToPoint(p,a,b,c);
                if ((p-q).Length2()<d) {
                    d=(p-q).Length2();
                    face=2*(j*8+i)+f;
                    triangle.SetPoints(a,b,c);
                }
            }
            sample(stage,face,triangle,p);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/core-triangle.csv"
