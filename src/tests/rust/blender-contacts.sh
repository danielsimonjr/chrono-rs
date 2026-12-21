#!/usr/bin/env bash
# Usage: bash blender-contacts.sh BUILD OUT
# Contact glyphs from two sliding sphere pairs and three display settings.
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
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_postprocess/ChBlender.h"

using namespace chrono;
using Export = postprocess::ChBlender;
using V = ChVector3d;

struct Report : ChContactContainer::ReportContactCallback {
    int step, count = 0;
    explicit Report(int i) : step(i) {}
    bool OnReportContact(const V& a, const V&, const ChMatrix33<>& plane,
                         double, double, const V& force, const V&,
                         ChContactable*, ChContactable*, int) override {
        std::cout << step << ',' << count++;
        for (const auto& v : {a, plane.GetAxisX(), V(plane * force)})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << '\n';
        return true;
    }
};

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    ChSystemNSC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetGravitationalAcceleration(VNULL);
    system.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    system.GetSolver()->AsIterative()->SetMaxIterations(100);
    auto mat = std::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(.5f);
    mat->SetRestitution(0);
    std::shared_ptr<ChBody> moving[2];
    const V bases[] = {{-.75,0,0},{.75,0,0}};
    const V axes[] = {VECT_Y,{.6,.8,0}};
    for (int i : {0,1}) {
        for (bool fixed : {true,false}) {
            auto body = std::make_shared<ChBody>();
            body->SetFixed(fixed);
            body->SetMass(1);
            body->SetInertiaXX({1,1,1});
            body->SetPos(bases[i] + (fixed ? 0 : .49)*axes[i]);
            body->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(mat,.25));
            body->GetCollisionModel()->SetEnvelope(0);
            body->EnableCollision(true);
            system.AddBody(body);
            if (!fixed) moving[i] = body;
        }
    }
    Export exporter(&system);
    exporter.SetBasePath(argv[1]);
    exporter.SetCamera({0,.5,4},{0,.5,0},48);
    exporter.SetPictureSize(128,96);
    const std::string mode = argv[2];
    using L = Export::ContactSymbolVectorLength;
    using W = Export::ContactSymbolVectorWidth;
    using C = Export::ContactSymbolColor;
    if (mode == "arrows") {
        exporter.SetShowContactsVectors(L::PROPERTY,.012,"F",W::CONSTANT,.045,"",
                                        C::PROPERTY,ChColor(),"F",0,100,true);
    } else if (mode == "bars") {
        exporter.SetShowContactsVectors(L::CONSTANT,.6,"",W::PROPERTY,.001,"F",
                                        C::CONSTANT,ChColor(.125f,.75f,.25f),"",0,100,false);
    } else {
        exporter.SetShowContactsSpheres(Export::ContactSymbolSphereSize::PROPERTY,.003,
                                        C::CONSTANT,ChColor(.125f,.75f,.25f),0,100,"F");
    }
    exporter.AddAll();
    exporter.ExportScript();
    for (int step=0; step<4; ++step) {
        for (int i : {0,1}) {
            moving[i]->SetPos(bases[i] + (step==2 || (step==1 && !i) ? 1. : .49)*axes[i]);
            moving[i]->SetPosDt(-(i ? 1. : .5)*axes[i] + (step ? -.25 : .25)*VECT_X + .125*VECT_Z);
            moving[i]->SetAngVelParent(VNULL);
        }
        if (!system.DoStepDynamics(1./64)) throw std::runtime_error("NSC failed");
        auto report = std::make_shared<Report>(step);
        system.GetContactContainer()->ReportAllContacts(report);
        exporter.ExportData();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_POSTPROCESS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/blender.cpp" "$root/src/chrono_postprocess/ChBlender.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/blender"
for mode in arrows bars spheres; do
    mkdir -p "$out/$mode"
    "$tmp/blender" "$out/$mode" "$mode" > "$out/$mode/world.csv"
done
# Compare actual world callback values to the original exporter. Never run
# generated scripts as part of fixture extraction.
python3 - "$out" <<'PY'
import ast, csv, pathlib, sys
root = pathlib.Path(sys.argv[1])
with (root / "blender-contacts.csv").open("w", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    for mode, name in enumerate(("arrows", "bars", "spheres")):
        folder = root / name
        with (folder / "world.csv").open() as g:
            records = [list(map(float,row)) for row in csv.reader(g)]
        for step, expected in enumerate([2,1,0,2]):
            state = ast.parse((folder / "output" / f"state{step:05}.py").read_text())
            hits = [r for r in records if r[0] == step]
            assert len(hits) == expected
            if not hits:
                assert not state.body
                continue
            assert ast.unparse(state.body[0].test) == "chrono_view_contacts"
            data = ast.literal_eval(state.body[0].body[0].value.args[0])
            calls = {node.func.id:node for node in ast.walk(state)
                     if isinstance(node,ast.Call) and isinstance(node.func,ast.Name)}
            def args(key):
                return {k.arg: ast.literal_eval(k.value) for k in calls[key].keywords}
            glyph = args("setup_glyph_setting")
            # The sphere option still writes the VECTOR LOCAL defaults. Keep
            # this difference explicit in the Rust and Wasm tests.
            assert glyph["glyph_type"] == "VECTOR LOCAL" and glyph["property_index_basis"] == 1
            assert glyph["dir_type"] == "PROPERTY" and glyph["property_index_dir"] == 0
            settings = args("setup_property_vector")
            assert settings["mcolormap"] == "colormap_cooltowarm"
            assert len(data) == len(hits)
            for hit, values in zip(hits,data):
                assert len(values) == 10
                writer.writerow([mode,*hit,*values,
                                 int(glyph["length_type"]=="PROPERTY"),glyph["length_scale"],
                                 int(glyph["width_type"]=="PROPERTY"),glyph["width_scale"],
                                 int(glyph["color_type"]=="PROPERTY"),*glyph.get("const_color",(0,0,0)),
                                 settings["min"],settings["max"],int(glyph["do_tip"]),
                                 *ast.literal_eval(calls["update_make_glyphs"].args[2]),
                                 *ast.literal_eval(calls["update_make_glyphs"].args[3])])
PY
