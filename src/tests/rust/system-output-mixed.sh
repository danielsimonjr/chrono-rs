#!/usr/bin/env bash
# Usage: bash system-output-mixed.sh BUILD OUT
# Frame, distinct object IDs, names matching _obj_<id> before and after hierarchy and rename.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-mixed.XXXXXXXX")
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
#include <iomanip>
#include <sstream>
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkRSDA.h"
using namespace chrono;


int main() {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);
    auto body = [&](ChVector3d position) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetPos(position);
        b->SetMass(1);
        b->SetInertiaXX({1, 1, 1});
        sys.AddBody(b);
        return b;
    };
    auto base = body(VNULL);
    base->SetFixed(true);
    auto part = body(2 * VECT_X);
    auto slider = body(2 * VECT_Z);
    auto rotor = body(VNULL);
    auto speed = chrono_types::make_shared<ChFunctionConst>(2.);
    auto spin = chrono_types::make_shared<ChFunctionConst>(1.);
    // Deliberately interleave the two motors and the other links.
    auto rotary = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    rotary->Initialize(rotor, base, ChFramed(VNULL, QUNIT));
    rotary->SetSpeedFunction(spin);
    rotary->SetSpindleConstraint(ChLinkMotorRotation::SpindleConstraint::FREE);
    rotary->AvoidAngleDrift(false);
    sys.AddLink(rotary);
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(base, part, true, VNULL, VNULL);
    spring->SetRestLength(1.5);
    spring->SetSpringCoefficient(8);
    sys.AddLink(spring);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(base, part, true, VNULL, VNULL);
    sys.AddLink(rod);
    auto linear = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
    linear->Initialize(slider, base, ChFramed({0, 0, 1.5}, QUNIT));
    linear->SetSpeedFunction(speed);
    linear->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
    linear->SetAvoidPositionDrift(false);
    sys.AddLink(linear);
    auto torsion = chrono_types::make_shared<ChLinkRSDA>();
    torsion->Initialize(base, part, ChFrame<>());
    torsion->SetSpringCoefficient(3);
    torsion->SetDampingCoefficient(0.25);
    torsion->SetActuatorTorque(0.5);
    sys.AddLink(torsion);
    auto x = chrono_types::make_shared<ChShaft>();
    auto y = chrono_types::make_shared<ChShaft>();
    x->SetName("input");
    y->SetName("output");
    x->SetInertia(1);
    y->SetInertia(1);
    x->SetAppliedLoad(5);
    sys.AddShaft(x);
    sys.AddShaft(y);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->Initialize(x, y);
    gear->SetTransmissionRatio(2.);
    sys.Add(gear);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    loads->Add(chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(
        base, part, ChFramed(VECT_X, QUNIT), VNULL, VNULL));
    sys.Setup();
    sys.Update(0., UpdateFlags::UPDATE_ALL);
    std::cout << std::setprecision(17);
    ChOutputASCII db(std::cout, ChOutput::Mode::FRAMES);
    for (int i = 0; i < 5; ++i) {
        if (i == 3) {
            speed->SetConstant(-1.);
            spin->SetConstant(-2.);
        }
        if (i)
            sys.DoStepDynamics(0.125);
        sys.WriteOutput(i, db);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$tmp/frames.txt"
python3 - "$tmp/frames.txt" "$out/cpp.csv" <<'PY'
from pathlib import Path
import math, re, sys

# Process-global identifiers can differ. Keep order, multiplicity, both
# shaft names, the timestamp and every numerical field in each frame.
frames = Path(sys.argv[1]).read_text().split("=====================================\n")
assert len(frames) == 6 and not frames[0]
rows = []
for i, frame in enumerate(frames[1:]):
    types, ids, row = [], set(), []
    for line in frame.splitlines():
        if ":" not in line:
            match = re.fullmatch(r"(.+) (\d+) '([^']*)'", line)
            types.append(match[1])
            ids.add(match[2])
            continue
        key, fields = line.split(":", 1)
        if key.strip() == "SHAFTS 1/2":
            assert fields.split() == ["input", "output"]
        else:
            row.extend(fields.replace("|", " ").split())
    assert types == ["Body"] * 4 + ["Shaft"] * 2 + [
        "Joint", "Couple", "Body-body load", "TSDA", "RSDA", "Lin motor", "Rot motor"
    ]
    assert len(ids) == len(types)
    assert len(row) == 203 and float(row[0]) == i * 0.125
    assert all(math.isfinite(float(x)) for x in row)
    rows.append(",".join(row))
Path(sys.argv[2]).write_text("\n".join(rows) + "\n")
PY
