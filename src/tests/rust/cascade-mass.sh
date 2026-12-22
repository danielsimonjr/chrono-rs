#!/usr/bin/env bash
# Usage: bash src/tests/rust/cascade-mass.sh BUILD OUT (shared Chrono_cascade, OCCT 7.6 or later;
# see cascade-lookup.sh for the library names). For every occurrence that
# ChCascadeDoc::ScanCascadeShapes visits in data/cascade/assembly.stp and in the robot of
# demo_CAS_robot.cpp, placed at its absolute location, writes one headerless row of
# cascade-mass.csv: file (0 assembly, 1 robot), scan index, then
# ChCascadeDoc::GetVolumeProperties at density 1000 (volume, mass, centroid xyz, inertia
# xx yy zz xy xz yz about the centroid), then the same from BRepGProp::VolumeProperties
# with Eps 1e-8 (volume, centroid, inertia at density 1000, and OCCT's reached relative
# error). Eps 1e-12 is not used: OCCT 7.6.3 then returns 0.045332 m^3 for IRB...-6,
# whose fine triangulation and Eps 1e-8 give 0.045262. faces.csv (not committed) lists file, scan index, face index, surface type and
# the BRepGProp area and centroid of each face of each solid-bearing leaf, to localise
# a difference.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_cascade shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
occt=${OCCT_INCLUDE_DIR:-/usr/include/opencascade}
cat > "$out/mass.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include "chrono_cascade/ChCascadeDoc.h"

using namespace chrono;
using namespace chrono::cascade;

struct Rows : public ChCascadeDoc::ScanShapesCallback {
    int file = 0, index = 0;
    std::ofstream* faces = nullptr;
    bool ForShape(TopoDS_Shape& shape, TopLoc_Location& loc, const std::string&, int, TDF_Label&) override {
        TopoDS_Shape placed = shape.Located(loc);
        ChVector3d c, xx, xy;
        double volume, mass;
        ChCascadeDoc::GetVolumeProperties(placed, 1000, c, xx, xy, volume, mass);
        std::cout << file << ',' << index << ',' << volume << ',' << mass;
        for (auto v : {c, xx, xy})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        GProp_GProps tight;
        double error = BRepGProp::VolumeProperties(placed, tight, 1e-8);
        gp_Mat m = tight.MatrixOfInertia();
        gp_Pnt g = tight.CentreOfMass();
        std::cout << ',' << tight.Mass() << ',' << g.X() << ',' << g.Y() << ',' << g.Z();
        for (auto [i, j] : {std::pair{1, 1}, {2, 2}, {3, 3}, {1, 2}, {1, 3}, {2, 3}})
            std::cout << ',' << 1000 * m(i, j);
        std::cout << ',' << error << '\n';
        int k = 0;
        for (TopExp_Explorer e(placed, TopAbs_FACE); e.More(); e.Next(), k++) {
            GProp_GProps area;
            BRepGProp::SurfaceProperties(e.Current(), area, 1e-9);
            gp_Pnt a = area.CentreOfMass();
            *faces << file << ',' << index << ',' << k << ',' << BRepAdaptor_Surface(TopoDS::Face(e.Current())).GetType()
                   << ',' << area.Mass() << ',' << a.X() << ',' << a.Y() << ',' << a.Z() << '\n';
        }
        index++;
        return true;
    }
};

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    std::ofstream faces(argv[1]);
    faces << std::setprecision(17);
    for (int f = 2; f < argc; f++) {
        ChCascadeDoc doc;
        if (!doc.LoadSTEP(argv[f]))
            return 1;
        Rows rows;
        rows.file = f - 2;
        rows.faces = &faces;
        doc.ScanCascadeShapes(rows);
    }
}
CPP
libs=(TKXDESTEP TKSTEP TKSTEP209 TKSTEPAttr TKSTEPBase TKXSBase TKXCAF TKLCAF TKCAF TKCDF TKV3d TKService
      TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel TKMesh TKPrim TKBO TKShHealing TKVCAF)
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$occt" \
    "$out/mass.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_cascade -lChrono_core \
    "${libs[@]/#/-l}" -o "$out/mass"
"$out/mass" "$out/faces.csv" "$root/data/cascade/assembly.stp" \
    "$root/data/cascade/IRB7600_23_500_m2000_rev1_01_decorated.stp" > "$out/cascade-mass.csv"
