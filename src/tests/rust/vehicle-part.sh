#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-part.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv; the first column names the row kind:
# 0 VehicleObjTag::Generate: vehicle tag, part tag, object tag, extracted vehicle and part tags.
# 1 VehicleObjTag extraction of an arbitrary int: tag, vehicle tag, part tag.
# 2 ChPart::TransformInertiaMatrix: moments xyz, products xyz, vehicle and body
#   rotation quaternions wxyz, result row-major 3x3.
# 3 ChPart::AddMass and AddInertiaProperties of one part added to running totals:
#   case, part, mass, COM frame (position xyz, quaternion wxyz), inertia row-major 3x3,
#   transform (position xyz, quaternion wxyz), total mass, mass-weighted COM xyz,
#   total inertia row-major 3x3.
# 4 ChPart defaults: initialized, output, mass, body tag, vehicle tag, inertia
#   row-major 3x3, COM frame and transform (position xyz, quaternion wxyz).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/part.cpp" <<'CPP'
#include <climits>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChRotation.h"
#include "chrono_vehicle/ChPart.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Part : public ChPart {
    Part() : ChPart("part") {}
    std::string GetTemplateName() const override { return "Part"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
    void Set(double mass, const ChFrame<>& com, const ChMatrix33<>& inertia, const ChFrame<>& xform) {
        m_mass = mass;
        m_com = com;
        m_inertia = inertia;
        m_xform = xform;
    }
    void Add(double& mass, ChVector3d& com, ChMatrix33<>& inertia) {
        AddMass(mass);
        AddInertiaProperties(com, inertia);
    }
};

void V(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Q(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
void M(const ChMatrix33<>& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            std::cout << ',' << m(i, j);
}
void F(const ChFrame<>& f) { V(f.GetPos()); Q(f.GetRot()); }

int main() {
    std::cout << std::setprecision(17);
    const int vehicles[] = {0, 1, 7, 0x7FFF, 0x8000, 0xABCD, 0xFFFF};
    const int parts[] = {CHASSIS, CHASSIS_REAR, SUBCHASSIS, SUSPENSION, STEERING, ANTIROLLBAR, WHEEL, TIRE,
                         SPROCKET, IDLER, TRACK_WHEEL, SHOE, TRACK_SUSPENSION, 0, 1, 0x7FFF, 0x8000, 0xFFFF};
    for (int v : vehicles)
        for (int p : parts) {
            int tag = VehicleObjTag::Generate((uint16_t)v, (uint16_t)p);
            std::cout << 0 << ',' << v << ',' << p << ',' << tag << ',' << VehicleObjTag::ExtractVehicleTag(tag) << ','
                      << VehicleObjTag::ExtractPartTag(tag) << '\n';
        }
    const int tags[] = {-1, 0, 1, INT_MIN, INT_MAX, -65536, 65535, 65536, -8960, 123456789, -123456789};
    for (int t : tags)
        std::cout << 1 << ',' << t << ',' << VehicleObjTag::ExtractVehicleTag(t) << ',' << VehicleObjTag::ExtractPartTag(t)
                  << '\n';

    const ChQuaternion<> rots[] = {QUNIT, QuatFromAngleZ(0.7), QuatFromAngleX(CH_PI_2),
                                   QuatFromAngleZ(-2.1) * QuatFromAngleY(0.4) * QuatFromAngleX(-0.3),
                                   QuatFromAngleY(CH_PI), QuatFromAngleX(1.1) * QuatFromAngleZ(2.9)};
    const ChVector3d moments[] = {{1, 2, 3}, {120.5, 430.25, 512}, {0.75, 0.75, 1.5}};
    const ChVector3d products[] = {{0, 0, 0}, {-3.5, 1.25, -0.5}, {0.125, -0.25, 0.0625}};
    for (int k = 0; k < 3; ++k)
        for (const auto& qv : rots)
            for (const auto& qb : rots) {
                ChMatrix33<> J = ChPart::TransformInertiaMatrix(moments[k], products[k], ChMatrix33<>(qv), ChMatrix33<>(qb));
                std::cout << 2;
                V(moments[k]);
                V(products[k]);
                Q(qv);
                Q(qb);
                M(J);
                std::cout << '\n';
            }

    struct Spec {
        double mass;
        ChFrame<> com;
        ChMatrix33<> inertia;
        ChFrame<> xform;
    };
    const Spec cases[2][3] = {
        {{2086.52, ChFrame<>(ChVector3d(0.056, 0, 0.523), QUNIT), ChMatrix33<>(ChVector3d(1078.52, 2955.66, 3570.20), ChVector3d(0, 0, 0)),
          ChFrame<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3))},
         {37.6, ChFrame<>(ChVector3d(1.688965, 0.91, 0), QUNIT), ChMatrix33<>(ChVector3d(3.84, 3.84, 3.84), ChVector3d(0, 0, 0)),
          ChFrame<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3))},
         {0, ChFrame<>(), ChMatrix33<>(0), ChFrame<>(ChVector3d(4, 5, 6), QuatFromAngleX(0.2))}},
        {{12.5, ChFrame<>(ChVector3d(-0.2, 0.3, 0.1), QuatFromAngleY(0.5) * QuatFromAngleX(-0.25)),
          ChMatrix33<>(ChVector3d(2, 3, 4), ChVector3d(-0.1, 0.2, -0.3)),
          ChFrame<>(ChVector3d(-3, 1e3, 2), QuatFromAngleZ(-2.5) * QuatFromAngleY(0.1))},
         {4.25, ChFrame<>(ChVector3d(0.7, -0.4, 0.25), QuatFromAngleZ(1.3)),
          ChMatrix33<>(ChVector3d(0.5, 0.75, 0.6), ChVector3d(0.05, 0, -0.02)),
          ChFrame<>(ChVector3d(-3, 1e3, 2), QuatFromAngleZ(-2.5) * QuatFromAngleY(0.1))},
         {1e-3, ChFrame<>(ChVector3d(0, 0, -1), QuatFromAngleX(CH_PI)),
          ChMatrix33<>(ChVector3d(1e-6, 2e-6, 3e-6), ChVector3d(0, 0, 0)),
          ChFrame<>(ChVector3d(0, 0, 0), QuatFromAngleY(-CH_PI_2))}}};
    for (int c = 0; c < 2; ++c) {
        double mass = 0;
        ChVector3d com(0);
        ChMatrix33<> inertia(0);
        for (int p = 0; p < 3; ++p) {
            Part part;
            const Spec& s = cases[c][p];
            part.Set(s.mass, s.com, s.inertia, s.xform);
            part.Add(mass, com, inertia);
            std::cout << 3 << ',' << c << ',' << p << ',' << s.mass;
            F(s.com);
            M(s.inertia);
            F(s.xform);
            std::cout << ',' << mass;
            V(com);
            M(inertia);
            std::cout << '\n';
        }
    }

    Part part;
    std::cout << 4 << ',' << part.IsInitialized() << ',' << part.OutputEnabled() << ',' << part.GetMass() << ','
              << part.GetBodyTag() << ',' << part.GetVehicleTag();
    M(part.GetInertia());
    F(part.GetCOMFrame());
    F(part.GetTransform());
    std::cout << '\n';
}
CPP
# Link the actual ChPart and VehicleObjTag code without the rest of Chrono::Vehicle.
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/part.cpp" \
    "$root/src/chrono_vehicle/ChPart.cpp" "$root/src/chrono_vehicle/ChSubsysDefs.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/part"
"$out/part" > "$out/cpp.csv"
