#!/usr/bin/env bash
# Linux, C++17 and a configured, built Chrono (Chrono_core).
#   bash collision-model.sh /path/to/chrono-build /path/to/output
#
# ChCollisionModel (src/chrono/collision/ChCollisionModel.h) without a
# collision system: AddShape, AddCylinder, AddShapes, the family calls,
# envelope and margin, the copy constructor, SetAllShapesMaterial and Clear.
# One row per step: step, shape count, family, family group, family mask,
# CollidesWith(3), CollidesWith(5), envelope, safe margin, local bounding box
# min xyz and max xyz, non-local bounding box min xyz and max xyz, then the
# last shape instance: frame position xyz, rotation wxyz, shape type,
# radius, height (zeros without shapes), and the number of shapes whose
# material is the replacement material of step 9.
# collision-model-defaults.csv: GetDefaultSuggestedEnvelope and -Margin, then
# GetEnvelope and GetSafeMargin of a new model: at the start, after the two
# setters, after a new ChSystemSMC and after a new ChSystemNSC.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/collision-model.cpp" <<'CPP'
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace chrono;
std::shared_ptr<ChContactMaterial> replacement = chrono_types::make_shared<ChContactMaterialNSC>();
void row(int step, const ChCollisionModel& m) {
    std::cout << step << ',' << m.GetNumShapes() << ',' << m.GetFamily() << ',' << m.GetFamilyGroup() << ',' << m.GetFamilyMask()
              << ',' << m.CollidesWith(3) << ',' << m.CollidesWith(5) << ',' << m.GetEnvelope() << ',' << m.GetSafeMargin();
    for (bool local : {true, false}) {
        auto b = m.GetBoundingBox(local);
        for (double x : {b.min.x(), b.min.y(), b.min.z(), b.max.x(), b.max.y(), b.max.z()})
            std::cout << ',' << x;
    }
    double last[10] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    int same = 0;
    if (m.GetNumShapes()) {
        const auto& si = m.GetShapeInstance(m.GetNumShapes() - 1);
        auto p = si.frame.GetPos();
        auto q = si.frame.GetRot();
        double r = 0, h = 0;
        if (auto c = std::dynamic_pointer_cast<ChCollisionShapeCylinder>(si.shape)) { r = c->GetRadius(); h = c->GetHeight(); }
        if (auto c = std::dynamic_pointer_cast<ChCollisionShapeCapsule>(si.shape)) { r = c->GetRadius(); h = c->GetHeight(); }
        if (auto c = std::dynamic_pointer_cast<ChCollisionShapeSphere>(si.shape)) r = c->GetRadius();
        double v[10] = {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), double(si.shape->GetType()), r, h};
        std::copy(v, v + 10, last);
        for (const auto& s : m.GetShapeInstances())
            same += s.shape->GetMaterial() == replacement;
    }
    for (double x : last)
        std::cout << ',' << x;
    std::cout << ',' << same << '\n';
}
void defaults(std::ostream& out) {
    ChCollisionModel m;
    out << ChCollisionModel::GetDefaultSuggestedEnvelope() << ',' << ChCollisionModel::GetDefaultSuggestedMargin() << ','
        << m.GetEnvelope() << ',' << m.GetSafeMargin() << '\n';
}
int main(int, char** argv) {
    std::ofstream second(argv[1]);
    second << std::setprecision(17);
    defaults(second);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.02);
    ChCollisionModel::SetDefaultSuggestedMargin(0.004);
    defaults(second);
    ChSystemSMC smc;
    defaults(second);
    ChSystemNSC nscsys;
    defaults(second);
    std::cout << std::setprecision(17);
    auto nsc = chrono_types::make_shared<ChContactMaterialNSC>();
    ChCollisionModel m;
    row(0, m);
    m.AddShape(chrono_types::make_shared<ChCollisionShapeSphere>(nsc, 0.3), ChFrame<>(ChVector3d(1, 2, 3), QuatFromAngleX(0.3)));
    row(1, m);
    m.AddShape(chrono_types::make_shared<ChCollisionShapeBox>(nsc, 1., 2., 3.), ChFrame<>(ChVector3d(-1, 0, 0.5), QuatFromAngleZ(0.7)));
    row(2, m);
    m.AddCylinder(nsc, 0.2, ChVector3d(0, 0, 0), ChVector3d(1, 1, 1));
    row(3, m);
    auto other = chrono_types::make_shared<ChCollisionModel>();
    other->AddShape(chrono_types::make_shared<ChCollisionShapeCapsule>(nsc, 0.25, 1.5), ChFrame<>(ChVector3d(0, 1, 0), QuatFromAngleX(0.5)));
    m.AddShapes(other, ChFrame<>(ChVector3d(2, 0, 0), QuatFromAngleY(0.4)));
    row(4, m);
    m.SetFamily(3);
    m.DisallowCollisionsWith(5);
    row(5, m);
    m.AllowCollisionsWith(5);
    m.SetFamilyGroup(16);
    m.SetFamilyMask(0x00FF);
    row(6, m);
    m.SetEnvelope(0.02f);
    m.SetSafeMargin(0.004f);
    row(7, m);
    ChCollisionModel copy(m);
    row(8, copy);
    m.SetAllShapesMaterial(replacement);
    row(9, m);
    m.Clear();
    row(10, m);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/collision-model.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/collision-model"
"$out/collision-model" "$out/collision-model-defaults.csv" > "$out/collision-model.csv"
