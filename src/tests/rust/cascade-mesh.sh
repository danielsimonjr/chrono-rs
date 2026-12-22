#!/usr/bin/env bash
# Usage: bash src/tests/rust/cascade-mesh.sh BUILD OUT (shared Chrono_cascade, OCCT 7.6 or later;
# see cascade-lookup.sh for the library names). For every occurrence that
# ChCascadeDoc::ScanCascadeShapes visits in data/cascade/assembly.stp and in the robot of
# demo_CAS_robot.cpp, placed at its absolute location, and for each ChCascadeTriangulate
# setting below, runs ChCascadeMeshTools::FillTriangleMeshFromCascade and writes one
# headerless row of cascade-mesh.csv: file (0 assembly, 1 robot), scan index, deflection
# (metres, absolute), angular deflection (rad), vertex and triangle counts of the
# ChTriangleMeshConnected, its area and signed volume (m^2, m^3), then the BRepGProp surface
# area (Eps 1e-9) and volume (Eps 1e-8) of the exact shape, then the number of mesh edges,
# after merging coincident vertices, that are not used exactly once in each direction
# (Chrono gives every face its own vertices; zero means closed).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_cascade shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
occt=${OCCT_INCLUDE_DIR:-/usr/include/opencascade}
cat > "$out/mesh.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <tuple>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS_Shape.hxx>
#include "chrono_cascade/ChCascadeDoc.h"
#include "chrono_cascade/ChCascadeMeshTools.h"

using namespace chrono;
using namespace chrono::cascade;

struct Rows : public ChCascadeDoc::ScanShapesCallback {
    int file = 0, index = 0;
    bool ForShape(TopoDS_Shape& shape, TopLoc_Location& loc, const std::string&, int, TDF_Label&) override {
        TopoDS_Shape placed = shape.Located(loc);
        GProp_GProps volume, area;
        BRepGProp::VolumeProperties(placed, volume, 1e-8);
        BRepGProp::SurfaceProperties(placed, area, 1e-9);
        for (auto [defl, ang] : {std::pair{0.01, 0.5}, {0.002, 0.5}, {0.0005, 0.2}}) {
            ChTriangleMeshConnected mesh;
            ChCascadeMeshTools::FillTriangleMeshFromCascade(mesh, placed, ChCascadeTriangulate(defl, false, ang));
            const auto& v = mesh.GetCoordsVertices();
            const auto& f = mesh.GetIndicesVertices();
            double a = 0, vol = 0;
            std::map<std::tuple<double, double, double>, int> unique;
            std::vector<int> id(v.size());
            for (size_t i = 0; i < v.size(); i++)
                id[i] = unique.emplace(std::make_tuple(v[i].x(), v[i].y(), v[i].z()), (int)unique.size()).first->second;
            std::map<std::pair<int, int>, int> directed;
            for (const auto& t : f) {
                ChVector3d p = v[t[0]], q = v[t[1]], r = v[t[2]];
                a += 0.5 * Vcross(q - p, r - p).Length();
                vol += Vdot(p, Vcross(q, r)) / 6;
                for (int k = 0; k < 3; k++)
                    directed[std::make_pair(id[t[k]], id[t[(k + 1) % 3]])]++;
            }
            int open = 0;
            for (const auto& [e, n] : directed) {
                auto r = directed.find(std::make_pair(e.second, e.first));
                if (n != 1 || r == directed.end() || r->second != 1)
                    open++;
            }
            std::cout << file << ',' << index << ',' << defl << ',' << ang << ',' << v.size() << ',' << f.size()
                      << ',' << a << ',' << vol << ',' << area.Mass() << ',' << volume.Mass() << ',' << open << '\n';
        }
        index++;
        return true;
    }
};

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int f = 1; f < argc; f++) {
        ChCascadeDoc doc;
        if (!doc.LoadSTEP(argv[f]))
            return 1;
        Rows rows;
        rows.file = f - 1;
        doc.ScanCascadeShapes(rows);
    }
}
CPP
libs=(TKXDESTEP TKSTEP TKSTEP209 TKSTEPAttr TKSTEPBase TKXSBase TKXCAF TKLCAF TKCAF TKCDF TKV3d TKService
      TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel TKMesh TKPrim TKBO TKShHealing TKVCAF)
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$occt" \
    "$out/mesh.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_cascade -lChrono_core \
    "${libs[@]/#/-l}" -o "$out/mesh"
"$out/mesh" "$root/data/cascade/assembly.stp" \
    "$root/data/cascade/IRB7600_23_500_m2000_rev1_01_decorated.stp" > "$out/cascade-mesh.csv"
