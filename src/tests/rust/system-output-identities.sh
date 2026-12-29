#!/usr/bin/env bash
# Usage: bash system-output-identities.sh BUILD OUT
# Frame, distinct object IDs, names matching _obj_<id> before and after hierarchy and rename.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-identities.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iostream>
#include <sstream>
#include <set>
using namespace chrono;

// IDs are process-global. Compare identity relations, never specific counter values.
int main() {
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    b->SetPos(2 * VECT_X);
    sys.AddBody(a);
    sys.AddBody(b);
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(a, b, true, VNULL, VNULL);
    sys.AddLink(spring);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(a, b, true, VNULL, VNULL);
    sys.AddLink(rod);
    auto x = chrono_types::make_shared<ChShaft>();
    auto y = chrono_types::make_shared<ChShaft>();
    sys.AddShaft(x);
    sys.AddShaft(y);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->Initialize(x, y);
    gear->SetTransmissionRatio(2.);
    sys.Add(gear);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto bush = chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(
        a, b, ChFramed(VECT_X, QUNIT), VNULL, VNULL);
    loads->Add(bush);
    sys.Setup();
    sys.Update(0., UpdateFlags::UPDATE_ALL);
    std::set<int> first;
    for (int frame = 0; frame < 3; ++frame) {
        if (frame == 1) {
            std::stringstream hierarchy;
            sys.ShowHierarchy(hierarchy);
            for (int id : {rod->GetIdentifier(), spring->GetIdentifier()}) {
                auto n = std::to_string(id);
                if (hierarchy.str().find(n + " _obj_" + n + " ") == std::string::npos)
                    return 1;
            }
        }
        if (frame == 2) {
            rod->SetName("rod");
            spring->SetName("elastic");
        }
        std::stringstream text;
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(frame, db);
        std::set<int> ids;
        auto check = [&](const char* type, int id, std::string name = "") {
            auto n = std::to_string(id);
            if (name.empty())
                name = "_obj_" + n;
            auto header = std::string(type) + " " + n + " '" + name + "'";
            if (text.str().find(header) == std::string::npos)
                throw std::runtime_error("Missing " + header + " in " + text.str());
            ids.insert(id);
        };
        check("Body", a->GetIdentifier());
        check("Body", b->GetIdentifier());
        check("Shaft", x->GetIdentifier());
        check("Shaft", y->GetIdentifier());
        check("Joint", rod->GetIdentifier(), frame == 2 ? "rod" : "");
        check("TSDA", spring->GetIdentifier(), frame == 2 ? "elastic" : "");
        check("Couple", gear->GetIdentifier());
        check("Body-body load", bush->GetIdentifier());
        if (frame == 0)
            first = ids;
        if (ids.size() != 8 || first != ids)
            return 1;
        std::cout << frame << ',' << ids.size() << ',' << (frame == 2 ? 6 : 8) << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
