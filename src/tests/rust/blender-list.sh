#!/usr/bin/env bash
# Usage: bash blender-list.sh BUILD OUT
# Changing render list with shared and mutable shapes.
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
#include "chrono_postprocess/ChBlender.h"
using namespace chrono;

int main(int argc, char** argv) {
    ChSystemNSC system;
    std::array<std::shared_ptr<ChBody>,3> bodies;
    auto make_shape = [](bool mutable_mesh) {
        auto shape = std::make_shared<ChVisualShapeTriangleMesh>();
        shape->SetMutable(mutable_mesh);
        shape->GetMesh()->GetCoordsVertices() = {{-.375,-.5,0},{.375,-.5,0},{0,.5,0}};
        shape->GetMesh()->GetIndicesVertices() = {{0,1,2}};
        auto mat = std::make_shared<ChVisualMaterial>();
        mat->SetDiffuseColor(mutable_mesh ? ChColor(.125f,.5f,1.f) : ChColor(1.f,.5f,.125f));
        shape->AddMaterial(mat);
        return shape;
    };
    auto shared = make_shape(false);
    auto moving = make_shape(true);
    for (int i=0; i<3; ++i) {
        bodies[i] = std::make_shared<ChBody>();
        bodies[i]->SetName("body_" + std::to_string(i));
        bodies[i]->SetTag(i + 101);
        bodies[i]->AddVisualShape(i<2 ? shared : moving);
        system.AddBody(bodies[i]);
    }
    postprocess::ChBlender exporter(&system);
    exporter.SetBlenderUp_is_ChronoZ();
    exporter.SetBasePath(argv[1]);
    exporter.SetCamera({0,0,6},VNULL,40);
    exporter.SetPictureSize(128,96);
    if (argc > 2) {
        exporter.SetRank(7);
        exporter.SetUseTagsAsBlenderNames(true);
    }
    exporter.Add(bodies[0]);
    exporter.ExportScript();
    for (int i=0; i<6; ++i) {
        for (int b=0; b<3; ++b)
            bodies[b]->SetPos({double(b-1),i/16.,0});
        moving->GetMesh()->GetCoordsVertices()[2].x() = i/16.;
        switch (i) {
            case 1: exporter.Add(bodies[2]); exporter.Add(bodies[2]); break;
            case 2: exporter.Remove(bodies[0]); exporter.Add(bodies[1]); break;
            case 3: exporter.RemoveAll(); break;
            case 4: exporter.AddAll(); break;
            case 5: exporter.Remove(bodies[2]); exporter.Remove(bodies[1]); shared->SetVisible(false); break;
        }
        exporter.ExportData();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_POSTPROCESS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/blender.cpp" "$root/src/chrono_postprocess/ChBlender.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/blender"
mkdir -p "$out/plain" "$out/ranked"
"$tmp/blender" "$out/plain"
"$tmp/blender" "$out/ranked" ranked
# Normalize process-local pointer IDs after verifying cache and reference identity.
python3 - "$out" <<'PY'
import ast, csv, pathlib, re, sys
root = pathlib.Path(sys.argv[1])
with (root / "blender-list.csv").open("w", newline="") as stream:
    writer = csv.writer(stream, lineterminator="\n")
    for folder, rank in (("plain",-1), ("ranked",7)):
        base = root / folder
        assets = (base/"exported.assets.py").read_text()
        static, = re.findall("new_object.name= '(shape_[0-9_]+)'",assets)
        static_mat, = re.findall("make_bsdf_material\\('(material_[0-9_]+)'",assets)
        ids = {}
        for i,active in enumerate(([0],[0,2],[1,2],[],[0,1,2],[0])):
            script = (base/"output"/f"state{i:05}.py").read_text()
            moving = 2 in active
            assert script.count("chrono_frame_assets.objects.link(") == moving
            dynamic = re.findall("new_object.name= '(shape_[0-9_]+)'",script)
            mat = re.findall("make_bsdf_material\\('(material_[0-9_]+)'",script)
            assert len(dynamic)==len(mat)==int(moving)
            values, x = {}, 0
            for s in ast.parse(script).body:
                if isinstance(s,ast.Assign) and ast.unparse(s.targets[0])=="verts":
                    x=ast.literal_eval(s.value)[2][0]
                if not (isinstance(s,ast.Expr) and isinstance(s.value,ast.Call) and
                        ast.unparse(s.value.func)=="make_chrono_object_assetlist"):
                    continue
                name,p,q,children = map(ast.literal_eval,s.value.args)
                # ChBlender computes the tag but still emits GetName().
                body = int(name.removeprefix("body_"))
                assert name==f"body_{body}" and body not in values
                child, = children
                shape,material = child[0],child[3][0]
                prefix = "" if rank==-1 else str(rank)+"_"
                for identifier,kind in ((shape,"shape"),(material,"material")):
                    assert re.fullmatch(kind+"_"+prefix+"[0-9]+",identifier)
                assert (shape,material)==((dynamic[0],mat[0]) if body==2 else (static,static_mat))
                assert ids.setdefault(body==2,(shape,material))==(shape,material)
                values[body] = list(p)
            # The final frame still references the shape with SetVisible(false).
            assert sorted(values)==active
            writer.writerow([rank,i,int(moving),x]+[v for b in range(3) for v in
                [int(b in values),*values.get(b,[0,0,0])]])
        assert len(set(ids.values()))==2
PY
