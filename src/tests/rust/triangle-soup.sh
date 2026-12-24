#!/usr/bin/env bash
# bash triangle-soup.sh BUILD OUT [PORTABLE_REWRITE.json]
# Exercise both file readers and round-trip the final value through Chrono.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/triangle-soup.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshSoup.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <stdexcept>

using namespace chrono;
using Soup = ChTriangleMeshSoup;

void save(const char* file, Soup& mesh) {
    std::ofstream out(file);
    if (!out) throw std::runtime_error("write mesh");
    ChArchiveOutJSON archive(out);
    archive << CHNVP(mesh);
}

int main(int argc, char** argv) {
    if (argc != 6) return 1;
    auto obj = Soup::CreateFromWavefrontFile(argv[1]);
    auto stl = Soup::CreateFromSTLFile(argv[2]);
    if (!obj || !stl) return 2;
    auto dump = [](int step, const Soup& m) {
        std::cout << std::setprecision(17) << step << ',' << m.GetNumTriangles();
        for (unsigned i=0; i<m.GetNumTriangles(); ++i) {
            auto t = m.GetTriangle(i);
            for (const auto& p : {t.p1, t.p2, t.p3})
                std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        }
        if (m.GetNumTriangles()) {
            // ChGeometry::InflateBoundingBox uses Vmin for both endpoints,
            // leaving the soup maximum at -DBL_MAX. Record the useful
            // ChAABB union of the individual ChTriangle bounds instead.
            ChAABB bounds;
            for (unsigned i=0; i<m.GetNumTriangles(); ++i)
                bounds += m.GetTriangle(i).GetBoundingBox();
            if (!(m.GetBoundingBox().min == bounds.min))
                throw std::runtime_error("unexpected soup minimum");
            for (const auto& p : {bounds.min, bounds.max})
                std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        }
        std::cout << '\n';
    };
    dump(0,*obj);
    dump(1,*stl);
    Soup mesh(*obj);
    mesh.AddTriangle({3,0,0},{2,1,0},{1,0,1});
    mesh.AddTriangle(obj->GetTriangle(0));
    dump(2,mesh);
    if (!mesh.LoadSTLMesh(argv[2])) return 3;
    dump(3,mesh);
    if (!mesh.LoadWavefrontMesh(argv[1])) return 4;
    dump(4,mesh);
    ChMatrix33d A;
    A << 0,-2,.5, 1,0,0, 0,.25,-.5;
    mesh.Transform({.25,-.5,1}, A);
    dump(5,mesh);
    save(argv[3],mesh);
    std::unique_ptr<Soup> copy(mesh.Clone());
    mesh.Clear();
    dump(6,mesh);
    dump(7,*copy);
    std::ifstream in(argv[4]);
    if (!in) return 5;
    ChArchiveInJSON archive(in);
    archive >> CHNVP(mesh);
    dump(8,mesh);
    save(argv[5],mesh);
    mesh.GetTriangles().at(2).p1 = ChVector3d(4,-3,1);
    dump(9,mesh);
}
CPP
cat >"$tmp/faces.obj" <<'OBJ'
v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
v .125 .25 .75
g panel
f 1 2 3 4
g side
f -1 -3 -2
OBJ
python3 - "$tmp/faces.stl" <<'PY'
import struct, sys
with open(sys.argv[1], "wb") as f:
    f.write(struct.pack("<80sI",b"binary",2))
    for vertices in [(0,0,0, 2,0,0, 0,1,0), (2,0,0, 0,1,0, 0,0,-.5)]:
        f.write(struct.pack("<12fH",0,0,1,*vertices,0))
PY
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/faces.obj" "$tmp/faces.stl" "$tmp/ref.json" \
    "${3:-$tmp/ref.json}" "$tmp/restored.json" >"$out/triangle-soup.csv"
cmp "$tmp/ref.json" "$tmp/restored.json"
sed 's/[[:blank:]]*$//' "$tmp/ref.json" >"$out/triangle-soup.json"
