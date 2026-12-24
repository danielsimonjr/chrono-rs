#!/usr/bin/env bash
# bash mesh-archive.sh BUILD OUT [PORTABLE_REWRITE.json]
# Read either the newly emitted C++ document or the portable rewrite, then
# round-trip the restored mesh through the C++ writer and compare all fields.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <stdexcept>

using namespace chrono;
using Mesh=ChTriangleMeshConnected;

void save(const char* path,Mesh& mesh) {
    std::ofstream out(path);
    if(!out) throw std::runtime_error("cannot write mesh");
    ChArchiveOutJSON archive(out);
    archive << CHNVP(mesh);
}

int main(int argc,char** argv) {
    if (argc!=4) return 1;
    Mesh mesh;
    mesh.m_filename="assets/panel.obj";
    mesh.m_vertices={{0,0,0},{1,0,0},{0,1,0},{0,1,1}};
    mesh.m_face_v_indices={{0,1,2},{0,2,3}};
    mesh.m_normals={{0,0,1},{1,0,0}};
    mesh.m_face_n_indices={{0,0,0},{1,1,1}};
    mesh.m_UV={{0,0},{1,0},{0,1},{.5,.25},{1,1}};
    mesh.m_face_uv_indices={{0,1,2},{3,2,4}};
    mesh.m_colors={{1,0,0},{0,1,0},{0,0,1}};
    mesh.m_face_col_indices={{0,1,2},{2,0,1}};
    mesh.m_face_mat_indices={7,-1};

    // AddPropertyPerVertex clones into an unregistered ChPropertyT.
    // Populate the owned arrays with concrete factory-registered types.
    auto* temp=new ChPropertyScalar;
    temp->name="temperature";temp->data={12,25,30,16};temp->max=50;
    mesh.m_properties_per_vertex.push_back(temp);
    auto* axes=new ChPropertyQuaternion;
    axes->name="orientation";
    axes->data={{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}};
    mesh.m_properties_per_vertex.push_back(axes);
    auto* flow=new ChPropertyVector;
    flow->name="flow";flow->data={{1,2,-1},{-3,0,.5}};flow->min=-4;flow->max=4;
    mesh.m_properties_per_face.push_back(flow);
    auto* shade=new ChPropertyColor;
    shade->name="shade";shade->data={{1,.25,.5},{0,.75,1}};
    mesh.m_properties_per_face.push_back(shade);
    save(argv[1],mesh);

    // Always deserialize into fresh ownership, with no shared pointers.
    Mesh restored;
    std::ifstream in(argv[2]);
    if(!in) throw std::runtime_error("cannot read mesh");
    ChArchiveInJSON archive(in);
    archive >> CHNVP(restored,"mesh");
    save(argv[3],restored);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/ref.json" "${3:-$tmp/ref.json}" "$tmp/restored.json"
cmp "$tmp/ref.json" "$tmp/restored.json"
sed 's/[[:blank:]]*$//' "$tmp/ref.json" >"$out/mesh-archive.json"
