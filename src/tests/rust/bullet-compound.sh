#!/usr/bin/env bash
# Chrono NSC with the Bullet collision system: a cylinder that a body carries with a shape frame (a compound shape of
# one child, ChCollisionModelBullet.cpp:278-292) against the same cylinder added centered, over a fixed box, with the
# default envelope 0.03 m and safe margin 0.01 m of ChSystemNSC. cbtCompoundCollisionAlgorithm.cpp:128-140 runs the
# child pair only while the world box of the child overlaps the world box of the other shape, without the contact
# breaking threshold that cbtCollisionWorld.cpp:160 adds to the boxes of the broad phase.
# Writes bullet-compound.csv into OUT. Headerless rows of 9 columns with 17 significant digits:
#   part, mode, tilt, case, lift, count, smallest distance, lowest moving point Z, largest moving point Z
# mode 0: the cylinder shape has the frame (0, 0.1, 0) with the rotation pi/2 about X (the frame of a mounted rigid
#         tire); mode 1: the same world shape, added centered, with the body pose that carries it.
# The cylinder has radius 0.25 and height 0.25. The fixed box 2 x 2 x 0.5 is centered at the origin (top at 0.25).
# The body rotation is `tilt` about Y: 0, 0.1, 0.3, 0.785398163397448 (index 0 to 3).
# lift: height of the lowest point of the cylinder above the top of the box.
# part 0: static poses, each in a new system; case = lift index, lift = 0.05 + 0.0005 case for case 0 to 40.
# part 1: one system per mode and tilt; the body is placed at each step, 1e-6 s per step, with the lifts 0.07 down to
#         0 and up to 0.07 again in steps of 0.005 (case 0 to 28). The manifold persists between steps.
# A row with count 0 has the distance 0 and the points 0.
# Usage: bash bullet-compound.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/bullet-compound.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionSystem.h"

using namespace chrono;

class Collect : public ChContactContainer::ReportContactCallback {
  public:
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>&, double distance, double,
                         const ChVector3d&, const ChVector3d&, ChContactable*, ChContactable*, int) override {
        ++count;
        smallest = std::min(smallest, distance);
        const double z = std::max(pA.z(), pB.z());
        low = std::min(low, z);
        high = std::max(high, z);
        return true;
    }
    int count = 0;
    double smallest = std::numeric_limits<double>::infinity();
    double low = std::numeric_limits<double>::infinity();
    double high = -std::numeric_limits<double>::infinity();
};

const double tilts[] = {0, 0.1, 0.3, 0.785398163397448};
const ChFrame<> mount(ChVector3d(0, 0.1, 0), QuatFromAngleX(CH_PI_2));

struct Scene {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> body;
    int mode;
    Scene(int mode) : mode(mode) {
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration({0, 0, 0});
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        auto floor = chrono_types::make_shared<ChBody>();
        floor->SetFixed(true);
        floor->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 2, 2, 0.5));
        floor->EnableCollision(true);
        sys.AddBody(floor);
        body = chrono_types::make_shared<ChBody>();
        body->SetMass(10);
        body->SetInertiaXX({1, 1, 1});
        auto cylinder = chrono_types::make_shared<ChCollisionShapeCylinder>(material, 0.25, 0.25);
        if (mode == 0)
            body->AddCollisionShape(cylinder, mount);
        else
            body->AddCollisionShape(cylinder);
        body->EnableCollision(true);
        sys.AddBody(body);
    }
    // Place the cylinder with its lowest point `lift` above the box top.
    void Place(double tilt, double lift) {
        const ChFrame<> pose(ChVector3d(0, 0, 0), QuatFromAngleY(tilt));
        const ChFrame<> shape = pose * mount;
        // Cylinder axis is the local Z of the shape frame.
        const ChVector3d axis = shape.GetRot().GetAxisZ();
        const double az = std::abs(axis.z());
        const double support = 0.125 * az + 0.25 * std::sqrt(std::max(0., 1 - az * az));
        const ChVector3d center = shape.GetPos() + ChVector3d(0, 0, 0.25 + lift + support);
        if (mode == 0) {
            body->SetRot(pose.GetRot());
            body->SetPos(center - pose.GetRot().Rotate(mount.GetPos()));
        } else {
            body->SetRot(shape.GetRot());
            body->SetPos(center);
        }
        body->SetPosDt(VNULL);
        body->SetAngVelParent(VNULL);
    }
};

void report(std::ostream& csv, Scene& s, int part, int tilt, int id, double lift) {
    s.sys.DoStepDynamics(1e-6);
    auto collect = chrono_types::make_shared<Collect>();
    s.sys.GetContactContainer()->ReportAllContacts(collect);
    csv << std::setprecision(17) << part << ',' << s.mode << ',' << tilt << ',' << id << ',' << lift << ','
        << collect->count << ',';
    if (collect->count)
        csv << collect->smallest << ',' << collect->low << ',' << collect->high << '\n';
    else
        csv << "0,0,0\n";
}

int main(int argc, char** argv) {
    std::ofstream csv(std::string(argv[1]) + "/bullet-compound.csv");
    for (int mode = 0; mode < 2; ++mode)
        for (int t = 0; t < 4; ++t)
            for (int c = 0; c <= 40; ++c) {
                Scene s(mode);
                const double lift = 0.05 + 0.0005 * c;
                s.Place(tilts[t], lift);
                report(csv, s, 0, t, c, lift);
            }
    for (int mode = 0; mode < 2; ++mode)
        for (int t = 0; t < 4; ++t) {
            Scene s(mode);
            for (int c = 0; c <= 28; ++c) {
                const double lift = 0.005 * std::abs(14 - c);
                s.Place(tilts[t], lift);
                report(csv, s, 1, t, c, lift);
            }
        }
    if (!csv)
        throw std::runtime_error("failed to write the compound rows");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")"
