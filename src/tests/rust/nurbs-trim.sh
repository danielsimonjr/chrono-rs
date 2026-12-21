#!/usr/bin/env bash
# bash nurbs-trim.sh BUILD OUT. Regeneration needs Chrono_core and Python cadquery-ocp.
# cpp.csv: patch,U,V,position xyz,normal xyz.
# cascade.csv: BRep area,meshed area,U,V,point xyz,ray count,ray distance.
set -euo pipefail
build=$(realpath "${1:?Chrono build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/trim.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/geometry/ChSurfaceNurbs.h"
using namespace chrono;

int main() {
    // demo_VSG_assets.cpp, unplaced.
    ChMatrixDynamic<ChVector3d> net(4, 2);
    net(0,0) = ChVector3d(1,2,3);
    net(1,0) = ChVector3d(1,3,3);
    net(2,0) = ChVector3d(2,3,3);
    net(3,0) = ChVector3d(2,4,3);
    net(0,1) = ChVector3d(1,2,1);
    net(1,1) = ChVector3d(1,3,1);
    net(2,1) = ChVector3d(3,3,1);
    net(3,1) = ChVector3d(2,4,1);
    ChSurfaceNurbs demo(3,1,net);

    // Rational quarter of a cylinder, with a rectangular hole in UV.
    ChMatrixDynamic<ChVector3d> poles(3, 2);
    ChMatrixDynamic<> w(3, 2);
    for (int j=0; j<2; ++j) {
        poles(0,j) = ChVector3d(1,0,2*j);
        poles(1,j) = ChVector3d(1,1,2*j);
        poles(2,j) = ChVector3d(0,1,2*j);
        w(0,j) = w(2,j) = 1;
        w(1,j) = std::sqrt(.5);
    }
    ChSurfaceNurbs cylinder(2,1,poles,nullptr,nullptr,&w);
    std::cout << std::setprecision(17);
    for (int id=0; id<2; ++id) {
        const auto& patch = id ? cylinder : demo;
        for (int i=0; i<=16; ++i) {
            for (int j=0; j<=16; ++j) {
                if (id && 4<i && i<12 && 4<j && j<12)
                    continue;
                const double u=i/16., v=j/16.;
                std::cout << id << ',' << u << ',' << v;
                for (auto p : {patch.Evaluate(u,v),patch.GetNormal(u,v)}) {
                    if (!std::isfinite(p.Length()))
                        return 1;
                    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
                }
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/trim.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/trim"
"$out/trim" > "$out/cpp.csv"

# Chrono's geometry evaluates the complete patch. Use OpenCascade to
# independently construct the trimmed face, integrate, mesh and intersect it.
python3 - > "$out/cascade.csv" <<'PY'
from OCP.gp import gp_Pnt,gp_Pnt2d
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.TColStd import TColStd_Array2OfReal,TColStd_Array1OfInteger,TColStd_Array1OfReal
from OCP.Geom import Geom_BSplineSurface
from OCP.GCE2d import GCE2d_MakeSegment
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge,BRepBuilderAPI_MakeWire,BRepBuilderAPI_MakeFace
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepLib import BRepLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from math import sqrt

poles = TColgp_Array2OfPnt(1,3,1,2)
weights = TColStd_Array2OfReal(1,3,1,2)
knots = TColStd_Array1OfReal(1,2)
um = TColStd_Array1OfInteger(1,2)
vm = TColStd_Array1OfInteger(1,2)
for j in [1,2]:
    knots.SetValue(j,j-1)
    um.SetValue(j,3)
    vm.SetValue(j,2)
    for i,(x,y,w) in enumerate([(1,0,1),(1,1,sqrt(.5)),(0,1,1)],1):
        poles.SetValue(i,j,gp_Pnt(x,y,2*(j-1)))
        weights.SetValue(i,j,w)
s = Geom_BSplineSurface(poles,weights,knots,knots,um,vm,2,1)
make = BRepBuilderAPI_MakeFace(s,0,1,0,1,1e-9)
ring = [gp_Pnt2d(u,v) for u,v in [(.25,.25),(.25,.75),(.75,.75),(.75,.25)]]
wire = BRepBuilderAPI_MakeWire()
for a,b in zip(ring,ring[1:]+ring[:1]):
    line = GCE2d_MakeSegment(a,b).Value()
    wire.Add(BRepBuilderAPI_MakeEdge(line,s).Edge())
make.Add(wire.Wire())
face = make.Face()
BRepLib.BuildCurves3d_s(face)
assert BRepCheck_Analyzer(face).IsValid()
props=GProp_GProps()
BRepGProp.SurfaceProperties_s(face,props,1e-10)
mesh=BRepMesh_IncrementalMesh(face,.001,False,.05,False)
tri=BRep_Tool.Triangulation_s(face,TopLoc_Location())
area = 0.
for k in range(1,tri.NbTriangles()+1):
    a,b,c = (tri.Node(i).XYZ() for i in tri.Triangle(k).Get())
    area += (b-a).Crossed(c-a).Modulus()*.5
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Lin,gp_Dir
test = IntCurvesFace_ShapeIntersector()
test.Load(face,1e-10)
for u,v in [(.125,.45),(.375,.125),(.41,.59),(.501,.501),(.75,.834),(.8125,.563)]:
    p = s.Value(u,v)
    ray = gp_Lin(gp_Pnt(0,0,p.Z()),gp_Dir(p.X(),p.Y(),0))
    test.Perform(ray,0,2)
    print(props.Mass(),area,u,v,p.X(),p.Y(),p.Z(),test.NbPnt(),test.WParameter(1) if test.NbPnt() else 0,sep=',')
PY
