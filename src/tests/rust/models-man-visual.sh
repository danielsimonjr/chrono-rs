#!/usr/bin/env bash
# Usage: bash models-man-visual.sh BUILD OUT
# The visualization shapes of the wrappers man::MAN_5t, MAN_7t and MAN_10t from the compiled classes. Writes into OUT:
#  - man-visual.tsv: the "Visualization" keys of MAN_5t_Wheel (mesh file) and of the three chassis classes (mesh file
#    and primitives). This is rust/src/vehicle_models/man-visual.tsv (columns: models-doc.h).
#  - man-visual.csv, headerless, 17 significant digits, for the wrappers with TMeasy tires at SetInitPosition((1, 2,
#    0.65), 0.3 rad about Z) after Initialize and one Set...VisualizationType call. Rows start with kind and model
#    (0 MAN_5t, 1 MAN_7t, 2 MAN_10t):
#      0: body index (free bodies in sys->GetBodies() order), COM position xyz;
#      1: part (0 chassis, 1 suspension, 2 steering, 3 wheel, 4 tire), type (0 NONE, 1 PRIMITIVES, 2 MESH, 3
#         COLLISION), number of shapes on the free bodies and on the links, and the number after a second call with NONE;
#      2: part, type, body index, shape (0 cylinder, 1 box, 2 triangle mesh), its frame in body axes from the center of
#         mass, for the chassis in the chassis reference frame: position xyz and
#         quaternion e0..e3, then radius, height and 0 of a cylinder, the lengths of a box or the mesh file (0
#         MAN_5t_chassis.obj, 1 MAN_7t_chassis.obj, 2 MAN_10t_chassis.obj, 3 MAN_rim.obj, 4 MAN_tire.obj), 0 and 0;
#      3: part, type, shape of a link (0 segment, 1 spring), radius, resolution and turns of a spring (0 for a segment),
#         the two end points of the link in world axes.
#  - man-rigid.csv, the same wrappers with TireModelType::RIGID after Initialize, one row per wheel: model, axle, side (0
#    left, 1 right), GetVehicle().GetMass(), mass and inertia matrix (xx, yy, zz, xy, xz, yz) of the spindle body, number
#    of its collision shapes, radius and height of the cylinder, its frame in body axes (position xyz, quaternion
#    e0..e3), its friction, and the collision family of the body.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-man-visual.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "models-doc.h"

#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono_models/vehicle/man/MAN_10t.h"
#include "chrono_models/vehicle/man/MAN_10t_Chassis.h"
#include "chrono_models/vehicle/man/MAN_5t.h"
#include "chrono_models/vehicle/man/MAN_5t_Chassis.h"
#include "chrono_models/vehicle/man/MAN_5t_Wheel.h"
#include "chrono_models/vehicle/man/MAN_7t.h"
#include "chrono_models/vehicle/man/MAN_7t_Chassis.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::man;

static std::ofstream csv;

static void put(const ChVector3d& v) {
    csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

static int mesh_index(const std::string& name) {
    const std::vector<std::string> list = {"MAN_5t_chassis", "MAN_7t_chassis", "MAN_10t_chassis", "MAN_rim", "MAN_tire"};
    auto found = std::find(list.begin(), list.end(), std::filesystem::path(name).stem().string());
    if (found == list.end())
        throw std::runtime_error("unknown mesh " + name);
    return int(found - list.begin());
}

static size_t shapes(const ChPhysicsItem& item) {
    return item.GetVisualModel() ? item.GetVisualModel()->GetShapeInstances().size() : 0;
}

template <class Model>
static void run(int model) {
    const VisualizationType types[] = {VisualizationType::NONE, VisualizationType::PRIMITIVES, VisualizationType::MESH,
                                       VisualizationType::COLLISION};
    for (int part = 0; part < 5; part++)
        for (int type = 0; type < 4; type++) {
            Model m;
            m.SetInitPosition(ChCoordsys<>(ChVector3d(1, 2, 0.65), QuatFromAngleZ(0.3)));
            m.Initialize();
            auto set = [&](VisualizationType vis) {
                switch (part) {
                    case 0:
                        return m.SetChassisVisualizationType(vis);
                    case 1:
                        return m.SetSuspensionVisualizationType(vis);
                    case 2:
                        return m.SetSteeringVisualizationType(vis);
                    case 3:
                        return m.SetWheelVisualizationType(vis);
                    default:
                        return m.SetTireVisualizationType(vis);
                }
            };
            std::vector<std::shared_ptr<ChBody>> bodies;
            for (auto& b : m.GetSystem()->GetBodies())
                if (!b->IsFixed())
                    bodies.push_back(b);
            auto& links = m.GetSystem()->GetLinks();
            auto count = [&] {
                std::array<size_t, 2> n{};
                for (auto& b : bodies)
                    n[0] += shapes(*b);
                for (auto& l : links)
                    n[1] += shapes(*l);
                return n;
            };
            if (count()[0] + count()[1] != 0)
                throw std::runtime_error("shapes before the call");
            set(types[type]);
            const auto n = count();
            if (part == 0 && type == 0)
                for (size_t i = 0; i < bodies.size(); i++) {
                    csv << 0 << ',' << model << ',' << i;
                    put(bodies[i]->GetPos());
                    csv << '\n';
                }
            for (size_t i = 0; i < bodies.size(); i++) {
                if (!shapes(*bodies[i]))
                    continue;
                for (const auto& s : bodies[i]->GetVisualModel()->GetShapeInstances()) {
                    auto cylinder = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
                    auto box = std::dynamic_pointer_cast<ChVisualShapeBox>(s.shape);
                    auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.shape);
                    if (!cylinder && !box && !mesh)
                        throw std::runtime_error("unknown shape");
                    csv << 2 << ',' << model << ',' << part << ',' << type << ',' << i << ',' << (cylinder ? 0 : box ? 1 : 2);
                    put(s.frame.GetPos());
                    for (int k = 0; k < 4; k++)
                        csv << ',' << s.frame.GetRot()[k];
                    if (cylinder)
                        csv << ',' << cylinder->GetRadius() << ',' << cylinder->GetHeight() << ",0";
                    else if (box)
                        put(box->GetLengths());
                    else
                        csv << ',' << mesh_index(mesh->GetName()) << ",0,0";
                    csv << '\n';
                }
            }
            for (auto& l : links) {
                if (!shapes(*l))
                    continue;
                for (const auto& s : l->GetVisualModel()->GetShapeInstances()) {
                    auto spring = std::dynamic_pointer_cast<ChVisualShapeSpring>(s.shape);
                    if (!spring && !std::dynamic_pointer_cast<ChVisualShapeSegment>(s.shape))
                        throw std::runtime_error("unknown link shape");
                    csv << 3 << ',' << model << ',' << part << ',' << type << ',' << (spring ? 1 : 0) << ','
                        << (spring ? spring->GetRadius() : 0) << ',' << (spring ? spring->GetResolution() : 0) << ','
                        << (spring ? spring->GetTurns() : 0);
                    if (auto tsda = std::dynamic_pointer_cast<ChLinkTSDA>(l)) {
                        put(tsda->GetPoint1Abs());
                        put(tsda->GetPoint2Abs());
                    } else if (auto distance = std::dynamic_pointer_cast<ChLinkDistance>(l)) {
                        put(distance->GetEndPoint1Abs());
                        put(distance->GetEndPoint2Abs());
                    } else {
                        throw std::runtime_error("unknown link with a shape");
                    }
                    csv << '\n';
                }
            }
            set(VisualizationType::NONE);
            const auto left = count();
            csv << 1 << ',' << model << ',' << part << ',' << type << ',' << n[0] << ',' << n[1] << ',' << left[0] + left[1] << '\n';
        }
}

template <class Model>
static void rigid(int model, std::ostream& out) {
    Model m;
    m.SetInitPosition(ChCoordsys<>(ChVector3d(1, 2, 0.65), QuatFromAngleZ(0.3)));
    m.SetTireType(TireModelType::RIGID);
    m.Initialize();
    for (int axle = 0; axle < (int)m.GetVehicle().GetNumberAxles(); axle++)
        for (int side = 0; side < 2; side++) {
            auto body = m.GetVehicle().GetWheel(axle, side == 0 ? LEFT : RIGHT)->GetSpindle();
            auto collision = body->GetCollisionModel();
            const auto& [shape, frame] = collision->GetShapeInstance(0);
            auto cylinder = std::dynamic_pointer_cast<ChCollisionShapeCylinder>(shape);
            if (!cylinder)
                throw std::runtime_error("a rigid tire without a cylinder");
            const ChVector3d p = frame.GetPos(), ii = body->GetInertiaXX(), ij = body->GetInertiaXY();
            const ChQuaterniond q = frame.GetRot();
            out << model << ',' << axle << ',' << side << ',' << m.GetVehicle().GetMass() << ',' << body->GetMass();
            for (double v : {ii.x(), ii.y(), ii.z(), ij.x(), ij.y(), ij.z()})
                out << ',' << v;
            out << ',' << collision->GetNumShapes() << ',' << cylinder->GetRadius() << ',' << cylinder->GetHeight();
            for (double v : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3()})
                out << ',' << v;
            out << ',' << cylinder->GetMaterial()->GetSlidingFriction() << ',' << collision->GetFamily() << '\n';
        }
}

static std::string relative(const std::string& file) {
    const std::string root = GetVehicleDataFile("");
    if (file.compare(0, root.size(), root) == 0)
        return file.substr(root.size());
    if (!std::filesystem::exists(root + file))
        throw std::runtime_error("mesh outside of the vehicle data: " + file);
    return file;
}

template <class T>
static void chassis(const char* name, std::ostream& table) {
    T c(name);
    const auto& g = c.m_geometry;
    if (g.vis_boxes.size() != 1 || !g.vis_spheres.empty() || !g.vis_cylinders.empty())
        throw std::runtime_error("unexpected chassis primitives");
    modeldoc::Doc doc{"man", name, {}};
    doc.s("Visualization|Mesh", relative(g.vis_model_file));
    const auto& b = g.vis_boxes[0];
    doc.s("Visualization|Primitives[]|Type", "BOX");
    doc.v3("Visualization|Primitives[]|Location", b.pos);
    doc.v("Visualization|Primitives[]|Orientation", {b.rot.e0(), b.rot.e1(), b.rot.e2(), b.rot.e3()});
    doc.v3("Visualization|Primitives[]|Dimensions", b.dims);
    doc.tsv(table);
}

int main(int, char** argv) {
    const std::string dir = argv[1], data = std::string(argv[2]) + "/data/";
    SetChronoDataPath(data);
    SetVehicleDataPath(data + "vehicle/");
    std::ofstream table(dir + "/man-visual.tsv");
    chassis<MAN_5t_Chassis>("MAN_5t_Chassis", table);
    chassis<MAN_7t_Chassis>("MAN_7t_Chassis", table);
    chassis<MAN_10t_Chassis>("MAN_10t_Chassis", table);
    modeldoc::Doc wheel{"man", "MAN_5t_Wheel", {}};
    wheel.s("Visualization|Mesh Filename", relative(MAN_5t_Wheel("w").m_vis_mesh_file));
    wheel.tsv(table);
    csv.open(dir + "/man-visual.csv");
    csv << std::setprecision(17);
    run<MAN_5t>(0);
    run<MAN_7t>(1);
    run<MAN_10t>(2);
    std::ofstream wheels(dir + "/man-rigid.csv");
    wheels << std::setprecision(17);
    rigid<MAN_5t>(0, wheels);
    rigid<MAN_7t>(1, wheels);
    rigid<MAN_10t>(2, wheels);
    if (!csv || !table || !wheels)
        throw std::runtime_error("failed to write the outputs");
}
CPP
mapfile -t sources < <(find "$root/src/chrono_models/vehicle/man" -name '*.cpp' | sort)
"${CXX:-$compiler}" -std=c++17 -O0 -DNDEBUG -fno-access-control -I"$here" -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/visual"
"$tmp/visual" "$out" "$root" > "$tmp/log"
