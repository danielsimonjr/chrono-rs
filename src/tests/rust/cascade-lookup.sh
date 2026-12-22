#!/usr/bin/env bash
# Usage: bash src/tests/rust/cascade-lookup.sh BUILD OUT (shared Chrono_cascade)
# Runs ChCascadeDoc::GetNamedShape, GetRootShape and Dump on data/cascade/assembly.stp,
# on a nested copy with a repeated subassembly (the edit of cascade_step.rs) and on the
# robot of demo_CAS_robot.cpp. OCCT 7.6 names its STEP library TKSTEP: Chrono's CMake
# links TKDESTEP, TKDEIGES and TKDESTL, which need symbolic links to the 7.6 names.
# Headerless cascade-lookup.csv: file (0 flat, 1 nested, 2 robot), pattern index, set_location_to_root,
# found, location rows (3 x 4, row-major), compound size with get_multiple and the
# summed BRepGProp volume of that compound. cascade-lookup-dump.txt holds both dumps.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_cascade shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
occt=${OCCT_INCLUDE_DIR:-/usr/include/opencascade}
python3 - "$root/data/cascade/assembly.stp" "$out/nested.stp" <<'PY'
import sys
text = open(sys.argv[1], newline="").read().replace("\r\n", "\n")
text = text.replace("#106, #107, #108", "#2000, #2001, #108").replace("ENDSEC;\nEND-ISO-10303-21;", """
#2000=MAPPED_ITEM('',#2002,#207);
#2001=MAPPED_ITEM('',#2002,#2010);
#2010=AXIS2_PLACEMENT_3D('',#2011,#209,#2012);
#2011=CARTESIAN_POINT('',(1.,2.,3.));
#2012=DIRECTION('',(0.,1.,0.));
#2002=REPRESENTATION_MAP(#108,#2003);
#2003=SHAPE_REPRESENTATION('',(#106,#107),#14);
#2004=PRODUCT('S','Sub''s; assembly','',(#202));
#2005=PRODUCT_DEFINITION_FORMATION('','',#2004);
#2006=PRODUCT_DEFINITION('','',#2005,#2);
#2007=PRODUCT_DEFINITION_SHAPE('','',#2006);
#2008=SHAPE_DEFINITION_REPRESENTATION(#2007,#2003);
ENDSEC; END-ISO-10303-21;""")
open(sys.argv[2], "w").write(text)
PY
cat > "$out/lookup.cpp" <<'CPP'
#include <iterator>
#include <iomanip>
#include <iostream>
#include <string>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shape.hxx>
#include "chrono_cascade/ChCascadeDoc.h"

using namespace chrono::cascade;

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const char* patterns[] = {"Assem1", "Assem1/body1", "Assem1/body2", "Assem1/body*", "*/*",
                              "Assem1/body#2", "Assem1/body?#1", "A*1/*2", "Assem1/S*/body2#1",
                              "Assem1/S*#2/body2", "Assem1/S*#2/*", "Assem1/*/*", "*/*/body1",
                              "Assem1/#", "Assem1/body1#0", "Assem1/body1#-1", "Assem1/body1#-2",
                              "Assem1/body1/", "/Assem1", "", "Assem1/body1/x", "Assem1/body1#1/*",
                              "*/body3", "Assem?", "Assem1/body2#2", "Assem1/*#3",
                              // demo_CAS_robot.cpp, then wildcards over the robot tree.
                              "Assem10/Assem8", "Assem10/Assem4", "Assem10/Assem1", "Assem10/Assem5",
                              "Assem10/Assem7", "Assem10/Assem6", "Assem10/Assem9", "Assem10/Assem3",
                              "Assem10/Assem2", "Assem10/Assem8/marker#1", "Assem10/Assem4/marker#2",
                              "Assem10/Assem1/marker#2", "Assem10/Assem5/marker#2", "Assem10/Assem7/marker#2",
                              "Assem10/Assem6/marker#2", "Assem10/Assem4/marker#3", "Assem10/Assem3/marker#2",
                              "Assem10/*/marker", "Assem10/Assem?/IRB*", "*/Assem1*/*-1?", "Assem10/*/marker#3",
                              "Assem10/Assem4#1/marker#2", "Assem10/Assem1?"};
    for (int f = 1; f < argc; f++) {
        ChCascadeDoc doc;
        if (!doc.LoadSTEP(argv[f]))
            return 1;
        doc.Dump(std::cerr);
        TopoDS_Shape shape;
        std::cerr << "roots " << doc.GetRootShape(shape, 1) << doc.GetRootShape(shape, 2) << "\n";
        for (int i = 0; i < int(std::size(patterns)); i++) {
            const char* p = patterns[i];
            for (bool to_root : {true, false}) {
                TopoDS_Shape one, many;
                bool found = doc.GetNamedShape(one, p, to_root, false);
                doc.GetNamedShape(many, p, to_root, true);
                std::cout << f - 1 << ',' << i << ',' << to_root << ',' << found;
                const gp_Trsf t = found ? one.Location().Transformation() : gp_Trsf();
                for (int i = 1; i <= 3; i++)
                    for (int j = 1; j <= 4; j++)
                        std::cout << ',' << t.Value(i, j);
                int count = 0;
                double volume = 0;
                if (found) {
                    for (TopoDS_Iterator it(many); it.More(); it.Next()) {
                        GProp_GProps props;
                        BRepGProp::VolumeProperties(it.Value(), props);
                        volume += props.Mass();
                        count++;
                    }
                }
                std::cout << ',' << count << ',' << volume << '\n';
            }
        }
    }
}
CPP
libs=(TKXDESTEP TKSTEP TKSTEP209 TKSTEPAttr TKSTEPBase TKXSBase TKXCAF TKLCAF TKCAF TKCDF TKV3d TKService
      TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel TKMesh TKPrim TKBO TKShHealing TKVCAF)
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$occt" \
    "$out/lookup.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_cascade -lChrono_core \
    "${libs[@]/#/-l}" -o "$out/lookup"
"$out/lookup" "$root/data/cascade/assembly.stp" "$out/nested.stp" \
    "$root/data/cascade/IRB7600_23_500_m2000_rev1_01_decorated.stp" > "$out/cascade-lookup.csv" \
    2> "$out/cascade-lookup-dump.txt"
