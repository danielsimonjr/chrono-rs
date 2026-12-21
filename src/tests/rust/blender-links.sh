#!/usr/bin/env bash
# Usage: bash blender-links.sh BUILD OUT
# Two moving bodies and a ChLinkMateGeneric attached in local coordinates.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/blender-export.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/blender.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono_postprocess/ChBlender.h"
using namespace chrono;

int main(int argc, char** argv) {
    ChSystemNSC system;
    auto a = std::make_shared<ChBody>();
    auto b = std::make_shared<ChBody>();
    auto mesh = std::make_shared<ChVisualShapeTriangleMesh>();
    mesh->SetMutable(false);
    mesh->GetMesh()->GetCoordsVertices() = {{-.375,-.25,0},{.375,-.25,0},{0,.25,0}};
    mesh->GetMesh()->GetIndicesVertices() = {{0,1,2}};
    mesh->AddMaterial(std::make_shared<ChVisualMaterial>());
    a->SetName("body_0");
    b->SetName("body_1");
    a->AddVisualShape(mesh);
    b->AddVisualShape(mesh);
    system.AddBody(a);
    system.AddBody(b);
    auto link = std::make_shared<ChLinkMateGeneric>();
    link->SetName("link_0");
    link->Initialize(a,b,true,ChFramed({.25,.5,0},{.8,0,.6,0}),ChFramed({-.25,-.5,.125},{.8,.6,0,0}));
    // ExportData only visits items with a visual model.
    link->AddVisualShape(mesh);
    system.AddLink(link);
    postprocess::ChBlender exporter(&system);
    if (argc==2)
        exporter.SetBlenderUp_is_ChronoZ();
    else
        exporter.SetBlenderFrame(ChFramed({.5,.125,-.25},{.8,0,0,.6}));
    exporter.SetBasePath(argv[1]);
    exporter.SetCamera({0,0,6},VNULL,40);
    exporter.SetPictureSize(128,96);
    exporter.SetShowLinksFrames(true,.625);
    exporter.AddAll();
    exporter.ExportScript();
    for(int i=0; i<4; ++i) {
        a->SetPos({-1+i/8.,.125,0});
        b->SetPos({1,0,-i/16.});
        a->SetRot(i ? ChQuaterniond(.8,0,0,.6) : QUNIT);
        b->SetRot(i ? ChQuaterniond(.8,0,.6,0) : QUNIT);
        if(i==2) exporter.Remove(link);
        if(i==3) {exporter.Add(link); exporter.Remove(b);}
        exporter.ExportData();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_POSTPROCESS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/blender.cpp" "$root/src/chrono_postprocess/ChBlender.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/blender"
mkdir -p "$out/standard" "$out/custom"
"$tmp/blender" "$out/standard"
"$tmp/blender" "$out/custom" custom
python3 - "$out" <<'PY'
import ast,csv,sys,pathlib
root=pathlib.Path(sys.argv[1])
with (root/"blender-links.csv").open("w",newline="") as f:
    writer=csv.writer(f,lineterminator="\n")
    for mode,directory in enumerate(("standard","custom")):
        folder=root/directory
        options={ast.unparse(node.targets[0]):ast.literal_eval(node.value) for node in
                 ast.parse((folder/"exported.assets.py").read_text()).body
                 if isinstance(node,ast.Assign) and ast.unparse(node.targets[0]).startswith("chrono_view_link")}
        assert options=={"chrono_view_link_csys":True,"chrono_view_link_csys_size":.625}
        for step in range(4):
            program=ast.parse((folder/"output"/f"state{step:05}.py").read_text())
            values=[]
            bodies=0
            for node in program.body:
                if isinstance(node,ast.Expr) and isinstance(node.value,ast.Call):
                    bodies+=ast.unparse(node.value.func)=="make_chrono_object_assetlist"
                if isinstance(node,ast.If):
                    # The 4.4 importer initializes singular "link", the emitted
                    # frame references plural "links". Account for this in playback.
                    assert ast.unparse(node.test)=="chrono_view_links_csys"
                    for stmt in node.body:
                        if isinstance(stmt,ast.Assign) and isinstance(stmt.value,ast.Call):
                            c=stmt.value
                            assert ast.unparse(c.func)=="make_chrono_csys"
                            assert ast.unparse(c.args[3])=="chrono_view_links_csys_size"
                            values.extend(ast.literal_eval(c.args[0]))
                            values.extend(ast.literal_eval(c.args[1]))
            assert bodies==2-(step==3) and len(values)==(0 if step==2 else 14)
            writer.writerow([mode,step,options["chrono_view_link_csys_size"],bodies,len(values)//7,*(values or [0]*14)])
PY
