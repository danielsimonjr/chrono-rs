#!/usr/bin/env bash
# Usage: bash src/tests/rust/cascade-body.sh BUILD OUT (shared Chrono_core; OCCT 7.6 or later, see cascade-lookup.sh).
# The REAL sources of src/chrono_cascade run on data/cascade/assembly.stp and on profiles that are built here.
# Rows of cascade-body.csv, the first number is the kind:
#   1 F, S, V, C, body     ChBodyEasyCascade of scan shape S of the file F (0: assembly.stp, 1: the file
#                          cascade-lookup-nested.stp), with a visual shape V and a collision shape C (0 or 1), density 7800
#   2 F, codes             the name for the next row; found, body   of the constructor with a name
#   3 S, k, deflection, nv, nt, area, center (3), area vector (3), vertex normal sum (3)   the mesh that
#                          FillTriangleMeshFromCascadeFace appends for face k of scan shape S of assembly.stp
#   4 S, k, planar, x, y, z, nx, ny, nz    the vertices of that face, for flat faces at the first deflection
#   5 S, k, codes          the text of FillObjFileFromCascade for scan shape S at the first deflection: the header with
#                          k = -1, then the lines of each face k of row kind 4
#   6 case, step, error, body, n visual, [nv, nt, area, volume]..., n collision, [sweep radius, frame (7)]..., enabled
#                          ChBodyEasyCascadeProfile after each operation; error 1: the call threw
#   7 case, step, codes    the message of that exception
# A body is mass, center of mass in the reference frame (3), inertia XX (3), XY (3) and the reference frame in the
# world (7); rows 1 and 2 then have the numbers of visual and collision shapes and whether collision is enabled.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
occt=${OCCT_INCLUDE_DIR:-/usr/include/opencascade}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/cascade-body.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <BRepAdaptor_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapePath2D.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono_cascade/ChBodyEasyCascade.h"
#include "chrono_cascade/ChCascadeDoc.h"
#include "chrono_cascade/ChCascadeMeshTools.h"
using namespace chrono;
using namespace chrono::cascade;
static std::ostream& csv = std::cout;
template <class V> static void put(const V& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void codes(const std::string& s) { for (unsigned char c : s) csv << ',' << int(c); csv << '\n'; }
static void body(const ChBodyAuxRef& b) {
    csv << ',' << b.GetMass();
    put(b.GetFrameCOMToRef().GetPos()); put(b.GetInertiaXX()); put(b.GetInertiaXY());
    const auto& f = b.GetFrameRefToAbs();
    put(f.GetPos());
    csv << ',' << f.GetRot().e0() << ',' << f.GetRot().e1() << ',' << f.GetRot().e2() << ',' << f.GetRot().e3();
}
static size_t visuals(const ChBodyAuxRef& b) { return b.GetVisualModel() ? b.GetVisualModel()->GetNumShapes() : 0; }
static size_t collisions(const ChBodyAuxRef& b) { return b.GetCollisionModel() ? b.GetCollisionModel()->GetNumShapes() : 0; }
struct Scan : public ChCascadeDoc::ScanShapesCallback {
    std::vector<TopoDS_Shape> shapes;
    bool ForShape(TopoDS_Shape& shape, TopLoc_Location& loc, const std::string&, int, TDF_Label&) override {
        shapes.push_back(shape.Located(loc));
        return true;
    }
};
struct Sums { double area = 0; ChVector3d center{0, 0, 0}, vector{0, 0, 0}; double volume = 0; };
static Sums sums(const ChTriangleMeshConnected& m, size_t first) {
    Sums s;
    const auto& v = m.GetCoordsVertices();
    for (size_t i = first; i < m.GetIndicesVertices().size(); i++) {
        auto t = m.GetIndicesVertices()[i];
        ChVector3d p = v[t[0]], q = v[t[1]], r = v[t[2]], n = 0.5 * Vcross(q - p, r - p);
        s.area += n.Length(); s.vector += n; s.center += n.Length() * (p + q + r) / 3.0; s.volume += Vdot(p, Vcross(q, r)) / 6;
    }
    s.center /= s.area;
    return s;
}
using Path = std::shared_ptr<ChLinePath>;
static Path polygon(std::vector<ChVector2d> p, double z = 0, bool close = true) {
    auto path = chrono_types::make_shared<ChLinePath>();
    for (size_t i = 0; i + (close ? 0 : 1) < p.size(); i++) {
        auto a = p[i], b = p[(i + 1) % p.size()];
        path->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(a.x(), a.y(), z), ChVector3d(b.x(), b.y(), z)));
    }
    return path;
}
static Path arc(ChCoordsysd at, double r, double a1, double a2, bool ccw) {
    auto path = chrono_types::make_shared<ChLinePath>();
    path->AddSubLine(chrono_types::make_shared<ChLineArc>(at, r, a1, a2, ccw));
    return path;
}
static ChCoordsysd at(double x, double y, double z = 0) { return ChCoordsysd(ChVector3d(x, y, z)); }
// Two half circles joined by two segments, counterclockwise.
static Path slot(double z) {
    auto path = polygon({{-1, -0.5}, {1, -0.5}}, z, false);
    path->AddSubLine(chrono_types::make_shared<ChLineArc>(at(1, 0, z), 0.5, -CH_PI_2, CH_PI_2, true));
    path->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(1, 0.5, z), ChVector3d(-1, 0.5, z)));
    path->AddSubLine(chrono_types::make_shared<ChLineArc>(at(-1, 0, z), 0.5, CH_PI_2, 3 * CH_PI_2, true));
    return path;
}
static std::shared_ptr<ChContactMaterial> material;
struct Profile { std::vector<Path> wires, holes; double thickness, density; std::shared_ptr<ChCascadeTriangulate> vis; bool collide; };
static void profile(int c, std::vector<Profile> list, bool clear = false) {
    std::shared_ptr<ChBodyEasyCascadeProfile> b;
    int step = 0;
    auto run = [&](std::function<void()> f) {
        std::string error;
        try { f(); } catch (const std::exception& e) { error = e.what(); if (error.empty()) error = "exception"; } catch (const Standard_Failure& e) { error = e.DynamicType()->Name(); }
        csv << "6," << c << ',' << step << ',' << !error.empty();
        if (error.empty()) {
            body(*b);
            csv << ',' << visuals(*b);
            for (size_t i = 0; i < visuals(*b); i++) {
                auto m = std::static_pointer_cast<ChVisualShapeTriangleMesh>(b->GetVisualModel()->GetShape((unsigned)i))->GetMesh();
                auto s = sums(*m, 0);
                csv << ',' << m->GetNumVertices() << ',' << m->GetNumTriangles() << ',' << s.area << ',' << s.volume;
            }
            csv << ',' << collisions(*b);
            for (size_t i = 0; i < collisions(*b); i++) {
                const auto& [shape, frame] = b->GetCollisionModel()->GetShapeInstance((int)i);
                csv << ',' << std::static_pointer_cast<ChCollisionShapePath2D>(shape)->GetSweepRadius();
                put(frame.GetPos());
                csv << ',' << frame.GetRot().e0() << ',' << frame.GetRot().e1() << ',' << frame.GetRot().e2() << ',' << frame.GetRot().e3();
            }
            csv << ',' << b->IsCollisionEnabled() << '\n';
        } else {
            csv << '\n' << "7," << c << ',' << step;
            codes(error);
        }
        step++;
    };
    for (auto& p : list)
        run([&] {
            if (!b) b = chrono_types::make_shared<ChBodyEasyCascadeProfile>(p.wires, p.holes, p.thickness, p.density, p.vis, p.collide, material);
            else b->AddProfile(p.wires, p.holes, p.thickness, p.density, p.vis, p.collide, material);
        });
    if (clear) run([&] { b->ClearProfiles(); });
}
int main(int argc, char** argv) {
    csv << std::setprecision(17);
    material = chrono_types::make_shared<ChContactMaterialSMC>();
    std::vector<ChCascadeDoc> docs(2);
    Scan scans[2];
    for (int f = 0; f < 2; f++) {
        if (!docs[f].LoadSTEP(argv[1 + f])) return 1;
        docs[f].ScanCascadeShapes(scans[f]);
    }
    for (int f = 0; f < 2; f++)
        for (size_t s = 0; s < scans[f].shapes.size(); s++)
            for (int k : {0, 1, 2, 3}) {
                if (k && (f || s % 2 != size_t(k) % 2)) continue;
                bool vis = k & 1, collide = k & 2;
                TopoDS_Shape shape = scans[f].shapes[s];
                ChBodyEasyCascade b(shape, 7800, vis, collide, material);
                csv << "1," << f << ',' << s << ',' << vis << ',' << collide;
                body(b);
                csv << ',' << visuals(b) << ',' << collisions(b) << ',' << b.IsCollisionEnabled() << '\n';
            }
    for (std::string name : {"Assem1", "Assem1/*", "*/*#2", "missing"}) {
        ChBodyEasyCascade b(name, docs[0], 1000, true, true, material);
        csv << "2,0"; codes(name);
        csv << "2,1," << (visuals(b) > 0); body(b);
        csv << ',' << visuals(b) << ',' << collisions(b) << ',' << b.IsCollisionEnabled() << '\n';
    }
    for (size_t s = 0; s < scans[0].shapes.size(); s++) {
        TopoDS_Shape shape = scans[0].shapes[s];
        std::vector<int> small;
        for (double deflection : {0.01, 0.0005}) {
            ChTriangleMeshConnected all, one;
            ChCascadeMeshTools::FillTriangleMeshFromCascade(all, shape, ChCascadeTriangulate(deflection, false, 0.5));
            int k = 0;
            for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), k++) {
                size_t nv = one.GetCoordsVertices().size(), nt = one.GetIndicesVertices().size();
                const auto& face = TopoDS::Face(ex.Current());
                ChCascadeMeshTools::FillTriangleMeshFromCascadeFace(one, face);
                auto sum = sums(one, nt);
                ChVector3d normals(0, 0, 0);
                for (size_t i = nv; i < one.GetCoordsNormals().size(); i++) normals += one.GetCoordsNormals()[i];
                csv << "3," << s << ',' << k << ',' << deflection << ',' << one.GetCoordsVertices().size() - nv << ',' << one.GetIndicesVertices().size() - nt << ',' << sum.area;
                put(sum.center); put(sum.vector); put(normals);
                csv << '\n';
                if (deflection == 0.01 && BRepAdaptor_Surface(face).GetType() == GeomAbs_Plane && one.GetCoordsVertices().size() - nv < 9) {
                    small.push_back(k);
                    for (size_t i = nv; i < one.GetCoordsVertices().size(); i++) {
                        csv << "4," << s << ',' << k << ",1"; put(one.GetCoordsVertices()[i]); put(one.GetCoordsNormals()[i]); csv << '\n';
                    }
                }
            }
        }
        {
            std::string file = std::string(argv[3]) + "/shape.obj";
            { std::ofstream obj(file, std::ios::binary); ChCascadeMeshTools::FillObjFileFromCascade(obj, shape, ChCascadeTriangulate(0.01, false, 0.5)); }
            std::ifstream in(file, std::ios::binary);
            std::stringstream text; text << in.rdbuf();
            // The header is two lines; a vertex line after a triangle line starts the next face.
            std::vector<std::string> blocks(1);
            std::string line, last;
            for (int n = 0; std::getline(text, line); n++) {
                if (n >= 2 && line[0] == 'v' && (n == 2 || last[0] == 'f')) blocks.push_back("");
                blocks.back() += line + "\n";
                last = line;
            }
            csv << "5," << s << ",-1"; codes(blocks[0]);
            for (int k : small) { csv << "5," << s << ',' << k; codes(blocks.at(k + 1)); }
        }
    }
    auto vis = [](double d) { return chrono_types::make_shared<ChCascadeTriangulate>(d, false, 0.3); };
    auto square = [](double z = 0) { return polygon({{0, 0}, {2, 0}, {2, 1}, {0, 1}}, z); };
    const double turn = CH_2PI;
    // 0: a plate with a round hole and a polygonal one; then a slot above it; then none.
    profile(0, {{{square()}, {arc(at(0.5, 0.5), 0.25, 0, turn, true), polygon({{1.2, 0.3}, {1.8, 0.3}, {1.5, 0.8}})}, 0.1, 1000, vis(0.01), true},
                {{slot(0.5)}, {}, 0.2, 2000, vis(0.01), true}}, true);
    // 1 and 2: the outer wire or the hole clockwise. 3: no mesh and no collision, below the plane.
    profile(1, {{{polygon({{0, 0}, {0, 1}, {2, 1}, {2, 0}})}, {}, 0.1, 1000, vis(0.01), false}});
    profile(2, {{{square()}, {polygon({{1.2, 0.3}, {1.5, 0.8}, {1.8, 0.3}})}, 0.1, 1000, vis(0.01), false}});
    profile(3, {{{slot(-1)}, {arc(at(-1, 0, -1), 0.25, 0, turn, true)}, 0.3, 500, nullptr, false}, {{square(1)}, {}, 0.1, 100, nullptr, true}});
    // 4: a circle. 5: a slice with a clockwise arc. 6: two outer wires in one face.
    profile(4, {{{arc(at(3, 1), 0.5, 0, turn, true)}, {}, 1, 1000, vis(0.001), true}});
    {
        auto slice = polygon({{0, 1}, {0, 0}, {1, 0}}, 0, false), notch = polygon({{0, 0}, {2, 0}, {2, 1}, {1.5, 1}}, 0, false);
        slice->AddSubLine(chrono_types::make_shared<ChLineArc>(at(0, 0), 1, 0, CH_PI_2, true));
        notch->AddSubLine(chrono_types::make_shared<ChLineArc>(at(1, 1), 0.5, 0, -CH_PI, false));
        notch->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(0.5, 1, 0), ChVector3d(0, 1, 0)));
        notch->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(0, 1, 0), ChVector3d(0, 0, 0)));
        profile(5, {{{slice}, {}, 0.5, 1000, vis(0.01), true}, {{notch}, {}, 0.5, 1000, vis(0.01), true}});
    }
    profile(6, {{{square(), polygon({{3, 0}, {4, 0}, {4, 1}, {3, 1}})}, {}, 0.1, 1000, vis(0.01), true}});
    // 7: open. 8: a slope. 9: a tilted arc. 10: an arc whose frame turns about Z. 11: extrusion downward. 12: a gap.
    profile(7, {{{polygon({{0, 0}, {2, 0}, {2, 1}}, 0, false)}, {}, 0.1, 1000, vis(0.01), false}});
    {
        auto slope = chrono_types::make_shared<ChLinePath>();
        slope->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(0, 0, 0), ChVector3d(1, 0, 1)));
        profile(8, {{{slope}, {}, 0.1, 1000, vis(0.01), false}});
    }
    profile(9, {{{arc(ChCoordsysd(VNULL, QuatFromAngleX(0.1)), 1, 0, turn, true)}, {}, 0.1, 1000, vis(0.01), false}});
    {
        auto half = polygon({{0, 1}, {0, -1}}, 0, false);
        half->AddSubLine(chrono_types::make_shared<ChLineArc>(ChCoordsysd(VNULL, QuatFromAngleZ(-CH_PI_2)), 1, 0, CH_PI, true));
        profile(10, {{{half}, {}, 0.1, 1000, vis(0.01), false}});
    }
    profile(11, {{{square()}, {}, -0.1, 1000, vis(0.01), true}});
    {
        auto gap = polygon({{0, 0}, {2, 0}}, 0, false);
        gap->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(2, 1, 0), ChVector3d(0, 0, 0)));
        profile(12, {{{gap}, {}, 0.1, 1000, vis(0.01), false}});
    }
}
CPP
libs=(TKXDESTEP TKSTEP TKSTEP209 TKSTEPAttr TKSTEPBase TKXSBase TKXCAF TKLCAF TKCAF TKCDF TKV3d TKService
      TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel TKMesh TKPrim TKBO TKShHealing TKVCAF)
flags=(-std=c++17 -O1 -w -DNDEBUG "-DChApiCASCADE=" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$occt")
for source in "$tmp/main.cpp" "$root"/src/chrono_cascade/Ch{BodyEasyCascade,CascadeDoc,CascadeMeshTools}.cpp; do
    "${CXX:-$compiler}" "${flags[@]}" -c "$source" -o "$tmp/$(basename "$source" .cpp).o" &
done
wait
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core "${libs[@]/#/-l}" -o "$tmp/body"
"$tmp/body" "$root/data/cascade/assembly.stp" "$root/rust/tests/cascade-lookup-nested.stp" "$tmp" > "$out/cascade-body.csv"
