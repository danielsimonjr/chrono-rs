#!/usr/bin/env bash
# Chrono NSC with its default collision system, ChCollisionSystemBullet: the rigid HMMWV tire, a free cylinder, falls
# 0.01 m onto a fixed box patch and touches it at step 45. Writes wheel-patch.csv into OUT. Headerless rows with
# 17 significant digits. The first column is the part, as a number in place of its letter: S 0, C 1.
#   S, case, step, position XYZ, rotation e0 e1 e2 e3, velocity XYZ, angular velocity XYZ (parent frame), contacts
#       The state of the cylinder before the step and the number of contacts that the step used. Step 0 carries the
#       rotation as set, which is not exactly a unit quaternion: a replay sets it unchanged.
#   C, case, step, index, cylinder point XYZ, patch point XYZ, patch-to-cylinder normal XYZ, distance,
#      force on the cylinder XYZ
#       The contacts of the step in the order of the contact container, with the reaction that the solver found.
# The patch is a box of 4 x 4 x 1 m with its top face at z = 0. The cylinder has radius 0.467 m, height 0.254 m,
# mass 66.4 kg and the inertia of a solid cylinder. Default envelope 0.03 m and safe margin 0.01 m, default contact
# material, default PSOR solver and default timestepper of ChSystemNSC. Gravity (0, 0, -9.81), step 1e-3 s, 100 steps.
# Cases (the cylinder axis lies along -Y after a turn of 90 degrees about X; its lowest point is 0.01 m above the patch):
#   0  the drop: no velocity
#   1  the drop while it rolls forward: 1 m/s along X and the matching spin of 1/0.467 rad/s about Y
#   2  the drop with a tilt of 0.02 rad about X: the lowest point is a rim corner
#   3  case 2 with a spin of 50 rad/s about Z: the rim corner moves by about 6 mm in each step, so the contact points
#      show which quaternion the collision of a step uses (ChSystem::AdvanceDynamics collides before the
#      timestepper advances the state; ChBody::IntStateIncrement stores q_old * rel_q without a normalization)
# Usage: bash wheel-patch.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheel-patch.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionSystem.h"

using namespace chrono;

class Collect : public ChContactContainer::ReportContactCallback {
  public:
    explicit Collect(ChContactable* cylinder) : cylinder(cylinder) {}
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance, double,
                         const ChVector3d& force, const ChVector3d&, ChContactable* a, ChContactable*, int) override {
        // The reaction in the contact plane acts on B; a contact with the cylinder as A carries the opposite force.
        const ChVector3d f = plane * force;
        const ChVector3d n = plane.col(0);
        std::ostringstream row;
        row << std::setprecision(17);
        auto put = [&](const ChVector3d& v) { row << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        if (a == cylinder) {
            put(pA), put(pB), put(-n);
            row << ',' << distance;
            put(-f);
        } else {
            put(pB), put(pA), put(n);
            row << ',' << distance;
            put(f);
        }
        rows.push_back(row.str());
        return true;
    }
    ChContactable* cylinder;
    std::vector<std::string> rows;
};

int main(int, char** argv) {
    std::ofstream csv(std::string(argv[1]) + "/wheel-patch.csv");
    csv << std::setprecision(17);
    const double radius = 0.467, height = 0.254, mass = 66.4;
    for (int c = 0; c < 4; ++c) {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        auto patch = chrono_types::make_shared<ChBody>();
        patch->SetFixed(true);
        patch->SetPos({0, 0, -0.5});
        patch->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 4, 4, 1));
        patch->EnableCollision(true);
        sys.AddBody(patch);
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(mass);
        const double transverse = mass * (3 * radius * radius + height * height) / 12;
        body->SetInertiaXX({transverse, mass * radius * radius / 2, transverse});
        const double tilt = c >= 2 ? 0.02 : 0.;
        body->SetRot(QuatFromAngleAxis(tilt, ChVector3d(1, 0, 0)) * QuatFromAngleAxis(CH_PI / 2, ChVector3d(1, 0, 0)));
        body->SetPos({0, 0, radius + 0.5 * height * std::sin(tilt) + 0.01});
        if (c == 1) {
            // SetRot keeps the derivative of the quaternion: set the speeds after the rotation.
            body->SetPosDt({1, 0, 0});
            body->SetAngVelParent({0, 1 / radius, 0});
        }
        if (c == 3)
            body->SetAngVelParent({0, 0, 50});
        body->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeCylinder>(material, radius, height));
        body->EnableCollision(true);
        sys.AddBody(body);
        for (int step = 0; step < 100; ++step) {
            const auto p = body->GetPos();
            const auto r = body->GetRot();
            const auto v = body->GetPosDt();
            const auto w = body->GetAngVelParent();
            sys.DoStepDynamics(1e-3);
            auto collect = chrono_types::make_shared<Collect>(body.get());
            sys.GetContactContainer()->ReportAllContacts(collect);
            csv << 0 << ',' << c << ',' << step << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << r.e0() << ','
                << r.e1() << ',' << r.e2() << ',' << r.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z() << ','
                << w.x() << ',' << w.y() << ',' << w.z() << ',' << collect->rows.size() << '\n';
            for (size_t i = 0; i < collect->rows.size(); ++i)
                csv << 1 << ',' << c << ',' << step << ',' << i << collect->rows[i] << '\n';
        }
    }
    if (!csv)
        throw std::runtime_error("failed to write the wheel patch rows");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")"
