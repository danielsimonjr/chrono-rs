#!/usr/bin/env bash
# Usage: bash models-tracked-contact.sh BUILD OUT
# Builds the wrapper classes m113::M113 and marder::Marder with SetContactMethod and SetChassisCollisionType, calls
# Initialize and writes OUT/contact.csv, rows of five kinds:
#  - 0, case, contact method of the system (0 NSC, 1 SMC), and for the chassis body: collision enabled (0/1), number of
#    collision shapes (0 without a model), family, family group and mask of its model (-1, 0 and 0 without a model); then of the system: solver
#    Barzilai-Borwein (0/1), its maximum iterations, gravity z [m/s^2] and maximum penetration recovery speed [m/s];
#  - 1, case, side (0 left, 1 right), kind (1 sprocket, 3 idler wheel, 5 road wheel, 6 roller, 7 shoe, 8 the material with
#    which a shoe meets the sprocket), index of the part, index of the collision shape, then the contact material:
#    static friction, restitution, Young's modulus [Pa], Poisson ratio, kn, gn, kt, gt (-1 for the last six in an NSC
#    system). A sprocket has its own material and no shape. The first shoe of each side;
#  - 2, case, shape k of the chassis: type (0 box, 1 convex hull, 2 other), side lengths of a box xyz (number of points, 0,
#    0 for a hull) [m], position xyz [m] and rotation e0..e3 in the reference frame of the chassis, and the eight numbers
#    of its material;
#  - 3, case, shape k, point i of a hull, xyz [m];
#  - 4, case, shape k that SetChassisVisualizationType(COLLISION) adds to the chassis (-1 when it adds none), then for a
#    box its side lengths xyz [m], position xyz [m] and rotation e0..e3 (zeros otherwise).
# The cases (see rust/tests/models_tracked_contact.rs):
#   0 M113 defaults; 1 M113 SMC, PRIMITIVES; 2 M113 double pin with two connectors, SMC, HULLS; 3 M113 double pin with one
#   connector, NSC, HULLS; 4 M113 band bushing, SMC, MESH (which the chassis classes ignore); 5 Marder SMC, HULLS;
#   6 Marder NSC, PRIMITIVES; 7 Marder SMC, NONE.
# The build needs Chrono_vehicle; the model sources, M113.cpp and Marder.cpp included, are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tracked-contact.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>

#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeConvexHull.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBand.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeSegmented.h"
#include "chrono_models/vehicle/m113/M113.h"
#include "chrono_models/vehicle/marder/Marder.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static void material(const std::shared_ptr<ChContactMaterial>& m) {
    csv << ',' << m->GetStaticFriction() << ',' << m->GetRestitution();
    if (auto s = std::dynamic_pointer_cast<ChContactMaterialSMC>(m))
        csv << ',' << s->GetYoungModulus() << ',' << s->GetPoissonRatio() << ',' << s->GetKn() << ',' << s->GetGn() << ','
            << s->GetKt() << ',' << s->GetGt();
    else
        csv << ",-1,-1,-1,-1,-1,-1";
    csv << '\n';
}

static void record(int c, ChTrackedVehicle& t) {
    auto chassis = t.GetChassisBody();
    auto model = chassis->GetCollisionModel();
    csv << 0 << ',' << c << ',' << (t.GetSystem()->GetContactMethod() == ChContactMethod::SMC) << ','
        << chassis->IsCollisionEnabled() << ',' << (model ? model->GetNumShapes() : 0) << ','
        << (model ? model->GetFamily() : -1) << ',' << (model ? model->GetFamilyGroup() : 0) << ','
        << (model ? model->GetFamilyMask() : 0) << ','
        << (t.GetSystem()->GetSolver()->GetType() == ChSolver::Type::BARZILAIBORWEIN) << ','
        << t.GetSystem()->GetSolver()->AsIterative()->GetMaxIterations() << ','
        << t.GetSystem()->GetGravitationalAcceleration().z() << ',' << t.GetSystem()->max_penetration_recovery_speed << '\n';
    for (int k = 0; model && k < int(model->GetNumShapes()); k++) {
        const auto& s = model->GetShapeInstance(k);
        auto box = std::dynamic_pointer_cast<ChCollisionShapeBox>(s.shape);
        auto hull = std::dynamic_pointer_cast<ChCollisionShapeConvexHull>(s.shape);
        const ChVector3d d = box    ? box->GetLengths()
                             : hull ? ChVector3d(double(hull->GetPoints().size()), 0, 0)
                                    : VNULL;
        const ChVector3d p = s.frame.GetPos();
        const ChQuaternion<> q = s.frame.GetRot();
        csv << 2 << ',' << c << ',' << k << ',' << (box ? 0 : hull ? 1 : 2) << ',' << d.x() << ',' << d.y() << ',' << d.z() << ','
            << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        material(s.shape->GetMaterial());
        for (size_t i = 0; hull && i < hull->GetPoints().size(); i++) {
            const ChVector3d& x = hull->GetPoints()[i];
            csv << 3 << ',' << c << ',' << k << ',' << i << ',' << x.x() << ',' << x.y() << ',' << x.z() << '\n';
        }
    }
    for (auto side : {LEFT, RIGHT}) {
        auto a = t.GetTrackAssembly(side);
        auto start = [&](int kind, size_t index, int shape) {
            csv << 1 << ',' << c << ',' << int(side) << ',' << kind << ',' << index << ',' << shape;
        };
        auto shapes = [&](int kind, size_t index, ChBody& b) {
            for (int k = 0; k < int(b.GetCollisionModel()->GetNumShapes()); k++) {
                start(kind, index, k);
                material(b.GetCollisionModel()->GetShapeInstance(k).shape->GetMaterial());
            }
        };
        start(1, 0, 0);
        material(a->GetSprocket()->GetContactMaterial());
        shapes(3, 0, *a->GetIdler()->GetWheelBody());
        for (size_t i = 0; i < a->GetTrackSuspensions().size(); i++)
            shapes(5, i, *a->GetTrackSuspension(i)->GetWheelBody());
        for (size_t i = 0; i < a->GetNumRollers(); i++)
            shapes(6, i, *a->GetRoller(i)->GetBody());
        auto shoe = a->GetTrackShoe(0);
        shapes(7, 0, *shoe->GetShoeBody());
        start(8, 0, 0);
        if (auto s = std::dynamic_pointer_cast<ChTrackShoeSegmented>(shoe))
            material(s->GetSprocketContactMaterial());
        else
            material(std::dynamic_pointer_cast<ChTrackShoeBand>(shoe)->m_tooth_material);
    }
}

// The wrapper m after Initialize.
template <class W>
static void collision_visuals(int c, W& m) {
    m.SetChassisVisualizationType(VisualizationType::COLLISION);
    auto model = m.GetVehicle().GetChassisBody()->GetVisualModel();
    const int n = model ? int(model->GetNumShapes()) : 0;
    if (n == 0)
        csv << 4 << ',' << c << ",-1,0,0,0,0,0,0,0,0,0,0\n";
    for (int k = 0; k < n; k++) {
        auto box = std::dynamic_pointer_cast<ChVisualShapeBox>(model->GetShape(k));
        if (!box)
            throw std::runtime_error("unexpected chassis shape");
        const ChVector3d d = box->GetLengths(), p = model->GetShapeFrame(k).GetPos();
        const ChQuaternion<> q = model->GetShapeFrame(k).GetRot();
        csv << 4 << ',' << c << ',' << k << ',' << d.x() << ',' << d.y() << ',' << d.z() << ',' << p.x() << ',' << p.y() << ','
            << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << '\n';
    }
}

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    csv.open(std::string(argv[1]) + "/contact.csv");
    csv << std::setprecision(17);
    using C = CollisionType;
    const auto NSC = ChContactMethod::NSC, SMC = ChContactMethod::SMC;
    auto run = [](int c, auto& m, ChContactMethod method, C collision) {
        m.SetContactMethod(method);
        m.SetChassisCollisionType(collision);
        m.Initialize();
        record(c, m.GetVehicle());
        collision_visuals(c, m);
    };
    {
        m113::M113 m;
        m.Initialize();
        record(0, m.GetVehicle());
        collision_visuals(0, m);
    }
    {
        m113::M113 m;
        run(1, m, SMC, C::PRIMITIVES);
    }
    {
        m113::M113 m;
        m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
        m.SetDoublePinTrackShoeType(DoublePinTrackShoeType::TWO_CONNECTORS);
        m.SetTrackBushings(true);
        run(2, m, SMC, C::HULLS);
    }
    {
        m113::M113 m;
        m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
        run(3, m, NSC, C::HULLS);
    }
    {
        m113::M113 m;
        m.SetTrackShoeType(TrackShoeType::BAND_BUSHING);
        run(4, m, SMC, C::MESH);
    }
    {
        marder::Marder m;
        run(5, m, SMC, C::HULLS);
    }
    {
        marder::Marder m;
        run(6, m, NSC, C::PRIMITIVES);
    }
    {
        marder::Marder m;
        run(7, m, SMC, C::NONE);
    }
    if (!csv)
        throw std::runtime_error("failed to write the output");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=("$models"/m113/*.cpp "$models"/m113/*/*.cpp "$models"/marder/*.cpp "$models"/marder/*/*.cpp)
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
mkdir -p "$tmp/files"
"$tmp/reference" "$tmp/files" "$root/data" > "$tmp/log.txt" 2>&1 || { cat "$tmp/log.txt"; exit 1; }
mv "$tmp/files/contact.csv" "$out/"
