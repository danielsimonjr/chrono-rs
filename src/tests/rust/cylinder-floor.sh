#!/usr/bin/env bash
# Chrono NSC with the Bullet collision system: one free cylinder against a fixed box floor.
# Writes cylinder-floor.csv into OUT. Headerless rows of 22 columns with 17 significant digits.
# The first column is the part, as a number in place of its letter: A 0, R 1.
#   A, case, lift, pose XYZ, pose quaternion e0 e1 e2 e3, count, index, cylinder point XYZ, floor point XYZ,
#      floor-to-cylinder normal XYZ, distance
#       Static poses. A row with count 0 has no contact. The pose is the position and rotation of the cylinder body, which a
#       replay sets as written: the first contact point depends on the last digit of the quaternion.
#   R, scenario, step, pose XYZ, pose quaternion, count, index, cylinder point XYZ, floor point XYZ,
#      floor-to-cylinder normal XYZ, distance
#       One system. The cylinder is placed again at each step and keeps its contact manifold.
# The floor is a box of 20 x 20 x 1 m with its top face at z = 0. The cylinder has radius 0.467 m and height 0.254 m
# (the HMMWV rigid tire). Both bodies have the default envelope 0.03 m and safe margin 0.01 m. Zero gravity, step 1e-6 s.
# Cases (rotation applied to the cylinder, which has its axis along Z before the rotation). The cylinder is lifted so that the
# lowest point of its support is `lift` above the floor.
#   0  axis along Y: the side lies on the floor
#   1  no rotation: the flat end lies on the floor
#   2  axis along Y, then 0.1 rad about X: the side is tilted, one rim corner is lowest
#   3  axis along Y, then 0.5 rad about Z: the side lies on the floor along a diagonal line
#   4  0.3 rad about Y: the rim of the end face is lowest
#   5  0.02 rad about Y: the end face is almost flat
# Scenarios of R (the step count is 120):
#   0  rolling about Y with the side down, angle 0.02 rad per step, 0.5 mm below the touch height
#   1  tumbling over the rim of the end face, angle 0.005 rad per step about Y from the flat end, 0.5 mm below touch
# Usage: bash cylinder-floor.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/cylinder-floor.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionSystem.h"

using namespace chrono;

constexpr double RADIUS = 0.467;
constexpr double HEIGHT = 0.254;

struct Row {
    ChVector3d cylinder, floor, normal;
    double distance;
};
class Collect : public ChContactContainer::ReportContactCallback {
  public:
    explicit Collect(ChContactable* cylinder) : cylinder(cylinder) {}
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance, double,
                         const ChVector3d&, const ChVector3d&, ChContactable* a, ChContactable* b, int) override {
        ChVector3d n = plane.col(0);
        if (a == cylinder)
            rows.push_back({pA, pB, -n, distance});
        else
            rows.push_back({pB, pA, n, distance});
        return true;
    }
    ChContactable* cylinder;
    std::vector<Row> rows;
};

struct Scene {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> floor = chrono_types::make_shared<ChBody>();
    std::shared_ptr<ChBody> body = chrono_types::make_shared<ChBody>();
    Scene() {
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration({0, 0, 0});
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        floor->SetFixed(true);
        floor->SetPos({0, 0, -0.5});
        floor->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 20, 20, 1));
        floor->EnableCollision(true);
        sys.AddBody(floor);
        body->SetMass(10);
        body->SetInertiaXX({1, 1, 1});
        body->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeCylinder>(material, RADIUS, HEIGHT));
        body->EnableCollision(true);
        sys.AddBody(body);
    }
    // Lowest point of the cylinder above its center for the rotation q.
    static double support(const ChQuaternion<>& q) {
        const double az = q.Rotate(ChVector3d(0, 0, 1)).z();
        return 0.5 * HEIGHT * std::abs(az) + RADIUS * std::sqrt(std::max(0., 1 - az * az));
    }
    void place(const ChQuaternion<>& q, double x, double z) {
        body->SetRot(q);
        body->SetPos({x, 0, z});
        body->SetPosDt({0, 0, 0});
        body->SetAngVelParent({0, 0, 0});
    }
    // Step once and print the contacts, sorted by the cylinder point.
    void report(std::ostream& csv, char part, int id, double extra) {
        const ChVector3d pos = body->GetPos();
        const ChQuaternion<> rot = body->GetRot();
        sys.DoStepDynamics(1e-6);
        auto collect = chrono_types::make_shared<Collect>(body.get());
        sys.GetContactContainer()->ReportAllContacts(collect);
        auto& rows = collect->rows;
        std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
            if (a.cylinder.y() != b.cylinder.y())
                return a.cylinder.y() < b.cylinder.y();
            if (a.cylinder.x() != b.cylinder.x())
                return a.cylinder.x() < b.cylinder.x();
            return a.cylinder.z() < b.cylinder.z();
        });
        std::ostringstream head;
        head << std::setprecision(17) << part << ',' << id << ',' << extra << ',' << pos.x() << ',' << pos.y() << ',' << pos.z() << ',' << rot.e0() << ','
             << rot.e1() << ',' << rot.e2() << ',' << rot.e3() << ',';
        if (rows.empty())
            csv << head.str() << "0,0,0,0,0,0,0,0,0,0,0,0\n";
        for (size_t i = 0; i < rows.size(); ++i) {
            const auto& r = rows[i];
            csv << head.str() << rows.size() << ',' << i;
            for (const auto* v : {&r.cylinder, &r.floor, &r.normal})
                csv << ',' << v->x() << ',' << v->y() << ',' << v->z();
            csv << ',' << r.distance << '\n';
        }
    }
};

static ChQuaternion<> turn(const ChVector3d& axis, double angle) {
    return QuatFromAngleAxis(angle, axis);
}

int main(int, char** argv) {
    std::ofstream csv(std::string(argv[1]) + "/cylinder-floor.csv");
    csv << std::setprecision(17);
    const ChVector3d X(1, 0, 0), Y(0, 1, 0), Z(0, 0, 1);
    const double half = CH_PI / 2;
    const ChQuaternion<> along_y = turn(X, half);
    const ChQuaternion<> cases[] = {along_y,
                                    ChQuaternion<>(1, 0, 0, 0),
                                    turn(X, 0.1) * along_y,
                                    turn(Z, 0.5) * along_y,
                                    turn(Y, 0.3),
                                    turn(Y, 0.02)};
    for (int c = 0; c < 6; ++c)
        for (double lift : {-0.01, -0.001, 0.001, 0.02, 0.05}) {
            Scene s;
            s.place(cases[c], 0, Scene::support(cases[c]) + lift);
            s.report(csv, 'A', c, lift);
        }
    {
        Scene s;
        for (int k = 0; k < 120; ++k) {
            const double angle = 0.02 * k;
            s.place(turn(Y, angle) * along_y, RADIUS * angle, RADIUS - 0.0005);
            s.report(csv, 'R', 0, k);
        }
    }
    {
        Scene s;
        for (int k = 0; k < 120; ++k) {
            const auto q = turn(Y, 0.005 * k);
            s.place(q, 0, Scene::support(q) - 0.0005);
            s.report(csv, 'R', 1, k);
        }
    }
    if (!csv)
        throw std::runtime_error("failed to write the cylinder floor rows");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")"
# The first column becomes a number (A 0, R 1) and every row is padded with zeros to 22 columns.
awk -F, -v OFS=, '{ $1 = index("AR", $1) - 1; for (i = NF + 1; i <= 22; i++) $i = 0; print }' "$out/cylinder-floor.csv" > "$tmp/cylinder-floor.csv"
cp "$tmp/cylinder-floor.csv" "$out/cylinder-floor.csv"
