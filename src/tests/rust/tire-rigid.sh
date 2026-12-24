#!/usr/bin/env bash
# Chrono RigidTire on a fixed box floor. Writes rigid.csv and rigid-prism.obj into OUT.
# Headerless rows of 15 columns, 17 significant digits. The first column is the part, as a number
# in place of its letter: M 0, S 1, A 2, D 3, B 4. Short rows are padded with zeros.
# Parts:
#   M, variant, mass, inertia XX, YY, ZZ
#       Mass and inertia of the spindle after the wheel (HMMWV_Wheel.json values) and the tire are mounted.
#   S, variant, shape X, Y, Z, rotation e0, e1, e2, e3
#       Placement of the first collision shape in the spindle frame.
#   A, variant, lift, count, index, wheel point XYZ, floor point XYZ, floor-to-wheel normal XYZ, distance
#       Contacts of the free spindle at rest, without gravity, with its center `lift` above the touch height of 0.467. A row with
#       count 0 has no contact.
#   D, variant, floor collision, spindle collision, floor family group, mask, spindle family group, mask
#   B, variant, step, position XYZ, velocity XYZ, angular velocity XYZ
#       A free spindle dropped 0.02 m onto the floor, step 1e-3 s, NSC with the default solver and SetMinBounceSpeed(0.15) (ChContactContainerNSC::min_bounce_speed is otherwise uninitialized).
# Variants: 0 cylinder, offset 0; 1 cylinder, offset 0.1; 2 contact mesh (a 12-sided prism), offset 0;
# 3 contact mesh, offset 0.1. The wheel is the left one, so the offset is positive along the spindle Y axis.
# Usage: bash tire-rigid.sh BUILD OUT
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
data="$root/data/vehicle"
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-rigid.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/wheeled_vehicle/tire/RigidTire.h"

using namespace chrono;
using namespace chrono::vehicle;

// HMMWV_Wheel.json: mass 18.8, inertia 0.4634 0.6243 0.4634.
class Rim : public ChWheel {
  public:
    Rim() : ChWheel("rim") {}
    double GetWheelMass() const override { return 18.8; }
    const ChVector3d& GetWheelInertia() const override {
        static ChVector3d i(0.4634, 0.6243, 0.4634);
        return i;
    }
};

struct Row {
    ChVector3d wheel, floor, normal;
    double distance;
};
class Collect : public ChContactContainer::ReportContactCallback {
  public:
    explicit Collect(ChContactable* wheel) : wheel(wheel) {}
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance, double,
                         const ChVector3d&, const ChVector3d&, ChContactable* a, ChContactable* b, int) override {
        ChVector3d n = plane.col(0);
        if (a == wheel)
            rows.push_back({pA, pB, -n, distance});
        else
            rows.push_back({pB, pA, n, distance});
        return true;
    }
    ChContactable* wheel;
    std::vector<Row> rows;
};

// Initialize and the added mass are protected: ChWheel and the vehicle call them.
struct Mounted : RigidTire {
    using RigidTire::RigidTire;
    void Mount(std::shared_ptr<ChWheel> wheel) { Initialize(wheel); }
    double Mass() const { return GetAddedMass(); }
    ChVector3d Inertia() const { return GetAddedInertia(); }
};

struct Scene {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> floor = chrono_types::make_shared<ChBody>();
    std::shared_ptr<ChSpindle> spindle = chrono_types::make_shared<ChSpindle>();
    std::shared_ptr<Rim> rim = chrono_types::make_shared<Rim>();
    std::shared_ptr<Mounted> tire;
    Scene(const std::string& json, double offset, double z, bool fixed) {
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        // ChContactContainerNSC leaves min_bounce_speed uninitialized; set the documented value.
        sys.SetMinBounceSpeed(0.15);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        floor->SetFixed(true);
        floor->SetPos({0, 0, -0.5});
        floor->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 20, 20, 1));
        floor->EnableCollision(true);
        sys.AddBody(floor);
        spindle->SetMass(10);
        spindle->SetInertiaXX({1, 1, 1});
        spindle->SetPos({0, 0, z});
        spindle->SetFixed(fixed);
        sys.AddBody(spindle);
        rim->Initialize(nullptr, spindle, LEFT, offset);
        tire = chrono_types::make_shared<Mounted>(json);
        tire->Mount(rim);
    }
};

static std::ofstream csv;
static void vec(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main(int, char** argv) {
    const std::string data = argv[2];
    const std::string tmp = argv[3];
    SetVehicleDataPath("");  // every file below is named by its full path
    csv.open(std::string(argv[1]) + "/rigid.csv");
    csv << std::setprecision(17);

    // A closed 12-sided prism with the tire radius and width, axis along Y.
    const std::string obj = std::string(argv[1]) + "/rigid-prism.obj";
    {
        std::ofstream o(obj);
        o << std::setprecision(17);
        for (double side : {-0.127, 0.127})
            for (int i = 0; i < 12; ++i) {
                double a = i * CH_2PI / 12;
                o << "v " << 0.4699 * std::cos(a) << ' ' << side << ' ' << 0.4699 * std::sin(a) << '\n';
            }
        o << "v 0 -0.127 0\nv 0 0.127 0\n";
        for (int i = 1; i <= 12; ++i) {
            int j = i % 12 + 1;
            o << "f " << i << ' ' << j << ' ' << j + 12 << "\nf " << j << ' ' << j + 12 << ' ' << i + 12 << '\n';
            o << "f 25 " << j << ' ' << i << "\nf 26 " << i + 12 << ' ' << j + 12 << '\n';
        }
    }
    const std::string cylinder = data + "/hmmwv/tire/HMMWV_RigidTire.json";
    std::string mesh_text;
    {
        std::ifstream in(data + "/hmmwv/tire/HMMWV_RigidMeshTire.json");
        std::stringstream s;
        s << in.rdbuf();
        mesh_text = s.str();
        const std::string name = "hmmwv/hmmwv_tire_fine.obj";
        // Only the Contact Mesh entry is replaced: the visualization names the same file and is not loaded.
        size_t at = mesh_text.find("\"Mesh Filename\":");
        at = mesh_text.find(name, at);
        mesh_text.replace(at, name.size(), obj);
    }
    const std::string mesh = tmp + "/mesh-tire.json";
    std::ofstream(mesh) << mesh_text;

    struct Variant {
        std::string json;
        double offset;
        bool is_mesh;
    };
    const Variant variants[] = {{cylinder, 0, false}, {cylinder, 0.1, false}, {mesh, 0, true}, {mesh, 0.1, true}};
    const double touch = 0.467;
    for (int v = 0; v < 4; ++v) {
        const auto& var = variants[v];
        {
            Scene s(var.json, var.offset, touch, true);
            csv << "M," << v << ',' << s.spindle->GetMass() << ',' << s.spindle->GetInertiaXX().x() << ','
                << s.spindle->GetInertiaXX().y() << ',' << s.spindle->GetInertiaXX().z() << '\n';
            csv << "D," << v << ',' << s.floor->IsCollisionEnabled() << ',' << s.spindle->IsCollisionEnabled() << ','
                << s.floor->GetCollisionModel()->GetFamilyGroup() << ',' << s.floor->GetCollisionModel()->GetFamilyMask() << ','
                << s.spindle->GetCollisionModel()->GetFamilyGroup() << ',' << s.spindle->GetCollisionModel()->GetFamilyMask() << '\n';
            const auto& shapes = s.spindle->GetCollisionModel()->GetShapeInstances();
            csv << "S," << v;
            vec(shapes.at(0).frame.GetPos());
            csv << ',' << shapes.at(0).frame.GetRot().e0() << ',' << shapes.at(0).frame.GetRot().e1() << ','
                << shapes.at(0).frame.GetRot().e2() << ',' << shapes.at(0).frame.GetRot().e3() << '\n';
        }
        for (double lift : {-0.001, 0.001, -0.01, 0.02}) {
            // Free, without gravity and at rest: the contacts are found at the given pose, and a fixed
            // spindle would not collide with the fixed floor.
            Scene s(var.json, var.offset, touch + lift, false);
            s.sys.SetGravitationalAcceleration({0, 0, 0});
            s.sys.DoStepDynamics(1e-6);
            auto report = chrono_types::make_shared<Collect>(s.spindle.get());
            s.sys.GetContactContainer()->ReportAllContacts(report);
            auto& rows = report->rows;
            std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
                if (a.wheel.y() != b.wheel.y())
                    return a.wheel.y() < b.wheel.y();
                if (a.wheel.x() != b.wheel.x())
                    return a.wheel.x() < b.wheel.x();
                return a.wheel.z() < b.wheel.z();
            });
            if (rows.empty())
                csv << "A," << v << ',' << lift << ",0,0,0,0,0,0,0,0,0,0,0,0\n";
            for (size_t i = 0; i < rows.size(); ++i) {
                csv << "A," << v << ',' << lift << ',' << rows.size() << ',' << i;
                vec(rows[i].wheel);
                vec(rows[i].floor);
                vec(rows[i].normal);
                csv << ',' << rows[i].distance << '\n';
            }
        }
        {
            Scene s(var.json, var.offset, touch + 0.02, false);
            for (int step = 0; step <= 3000; ++step) {
                if (step < 20 || step % 5 == 0) {
                    csv << "B," << v << ',' << step;
                    vec(s.spindle->GetPos());
                    vec(s.spindle->GetPosDt());
                    vec(s.spindle->GetAngVelParent());
                    csv << '\n';
                }
                s.sys.DoStepDynamics(1e-3);
            }
        }
    }
    if (!csv)
        throw std::runtime_error("failed to write the rigid tire rows");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$here" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono_vehicle/wheeled_vehicle/ChTire.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
# The first column becomes a number (M 0, S 1, A 2, D 3, B 4) and every row is padded with zeros to 15 columns.
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")" "$data" "$(cd "$tmp" && pwd -W 2>/dev/null || pwd)"
awk -F, -v OFS=, '{ $1 = index("MSADB", $1) - 1; for (i = NF + 1; i <= 15; i++) $i = 0; print }' "$out/rigid.csv" > "$tmp/rigid.csv"
cp "$tmp/rigid.csv" "$out/rigid.csv"
