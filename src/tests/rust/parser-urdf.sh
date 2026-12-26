#!/usr/bin/env bash
# Usage: bash src/tests/rust/parser-urdf.sh BUILD OUT (shared Chrono_core, liburdfdom-dev)
# OUT/parser-urdf.csv from the real ChParserURDF on rust/tests/parser-urdf.urdf (case 0), data/urdf/box.urdf (1),
# data/robot/r2d2/r2d2.urdf (2) and data/robot/robosimian/rs.urdf (3). Every row is CASE,KIND,... with KIND
#   xml: length and FNV-1a 64-bit hash of GetXMLstring;  names: GetName, GetModelName;
#   tree, bodies, joints: one line each of PrintModelBodyTree, PrintModelBodies and PrintModelJoints; the joints are
#     printed again after SetJointActuationType of the first revolute, continuous or prismatic joint (joints1);
#   GetModelTree in name order. material: name, rgba, texture. link: name, parent link or -, children, inertial 0/1, mass,
#     inertial origin (position, rotation wxyz), ixx iyy izz ixy ixz iyz. visual and collision: link, type (0 sphere, 1 box,
#     2 cylinder, 3 mesh), origin, three dimensions (radius 0 0, sides, radius length 0, scale), mesh file and, for a
#     visual, the name and the color of its material (- without one).
#     joint: name, type (0 revolute, 1 continuous, 2 prismatic, 3 planar, 4 floating, 5 fixed), parent, child, origin, axis,
#     then for limits, safety, calibration, dynamics and mimic a flag and the values (0 when absent): lower upper effort
#     velocity; lower upper position velocity; has rising, rising, has falling, falling; damping friction; joint multiplier
#     offset.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-urdf.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/chrono_parsers"
sed 's/^@CHRONO_[A-Z]*@$//' "$root/src/chrono_parsers/ChConfigParsers.h.in" > "$tmp/chrono_parsers/ChConfigParsers.h"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_parsers/urdf/ChParserURDF.h"
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace chrono;
using chrono::parsers::ChParserURDF;
std::string which;
std::ostream& Row(const char* kind) { return std::cout << which << ',' << kind; }
void Put(double x) { std::cout << ',' << x; }
void Put(const urdf::Pose& p) {
    for (double x : {p.position.x, p.position.y, p.position.z, p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z}) Put(x);
}
// The text that a call prints on a stream in its default state.
template <typename F>
void Lines(const char* kind, F f) {
    std::ostringstream text;
    std::ostream saved(nullptr);
    saved.copyfmt(std::cout);
    std::cout.copyfmt(std::ostream(nullptr));
    auto* buffer = std::cout.rdbuf(text.rdbuf());
    f();
    std::cout.rdbuf(buffer);
    std::cout.copyfmt(saved);
    std::istringstream in(text.str());
    std::string line;
    while (std::getline(in, line)) Row(kind) << ',' << line << '\n';
}
void Shape(const char* kind, const std::string& link, const urdf::Pose& origin, const urdf::GeometrySharedPtr& g) {
    double d[3] = {0, 0, 0};
    std::string file = "-";
    if (auto s = std::dynamic_pointer_cast<urdf::Sphere>(g)) {
        d[0] = s->radius;
    } else if (auto b = std::dynamic_pointer_cast<urdf::Box>(g)) {
        d[0] = b->dim.x, d[1] = b->dim.y, d[2] = b->dim.z;
    } else if (auto c = std::dynamic_pointer_cast<urdf::Cylinder>(g)) {
        d[0] = c->radius, d[1] = c->length;
    } else if (auto m = std::dynamic_pointer_cast<urdf::Mesh>(g)) {
        d[0] = m->scale.x, d[1] = m->scale.y, d[2] = m->scale.z;
        file = m->filename;
    }
    Row(kind) << ',' << link << ',' << int(g->type);
    Put(origin);
    for (double x : d) Put(x);
    std::cout << ',' << file;
}
int main(int argc, char** argv) {
    which = argv[1];
    std::cout << std::setprecision(17);
    ChParserURDF parser(argv[2]);
    if (parser.GetFilename() != argv[2]) return 2;
    std::uint64_t hash = 0xcbf29ce484222325u;
    for (unsigned char c : parser.GetXMLstring()) hash = (hash ^ c) * 0x100000001b3u;
    Row("xml") << ',' << parser.GetXMLstring().size() << ',' << hash << '\n';
    Row("names") << ',' << parser.GetName() << ',' << parser.GetModelName() << '\n';
    Lines("tree", [&] { parser.PrintModelBodyTree(); });
    Lines("bodies", [&] { parser.PrintModelBodies(); });
    Lines("joints", [&] { parser.PrintModelJoints(); });
    const auto& model = parser.GetModelTree();
    for (const auto& [name, m] : model->materials_) {
        Row("material") << ',' << name;
        for (float x : {m->color.r, m->color.g, m->color.b, m->color.a}) Put(x);
        std::cout << ',' << (m->texture_filename.empty() ? "-" : m->texture_filename) << '\n';
    }
    for (const auto& [name, l] : model->links_) {
        auto parent = l->getParent();
        Row("link") << ',' << name << ',' << (parent ? parent->name : "-") << ',' << l->child_links.size() << ',' << bool(l->inertial);
        urdf::Inertial none;
        none.clear();
        const auto& i = l->inertial ? *l->inertial : none;
        Put(i.mass);
        Put(i.origin);
        for (double x : {i.ixx, i.iyy, i.izz, i.ixy, i.ixz, i.iyz}) Put(x);
        std::cout << '\n';
        for (const auto& v : l->visual_array) {
            Shape("visual", name, v->origin, v->geometry);
            std::cout << ',' << (v->material ? v->material->name : "-");
            if (v->material)
                for (float x : {v->material->color.r, v->material->color.g, v->material->color.b, v->material->color.a}) Put(x);
            std::cout << '\n';
        }
        for (const auto& c : l->collision_array) {
            Shape("collision", name, c->origin, c->geometry);
            std::cout << '\n';
        }
    }
    std::string actuated;
    for (const auto& [name, j] : model->joints_) {
        const int type = j->type == urdf::Joint::REVOLUTE     ? 0
                         : j->type == urdf::Joint::CONTINUOUS ? 1
                         : j->type == urdf::Joint::PRISMATIC  ? 2
                         : j->type == urdf::Joint::PLANAR     ? 3
                         : j->type == urdf::Joint::FLOATING   ? 4
                                                              : 5;
        if (type < 3 && actuated.empty()) actuated = name;
        Row("joint") << ',' << name << ',' << type << ',' << j->parent_link_name << ',' << j->child_link_name;
        Put(j->parent_to_joint_origin_transform);
        for (double x : {j->axis.x, j->axis.y, j->axis.z}) Put(x);
        std::cout << ',' << bool(j->limits);
        urdf::JointLimits limits;
        if (j->limits) limits = *j->limits;
        for (double x : {limits.lower, limits.upper, limits.effort, limits.velocity}) Put(x);
        std::cout << ',' << bool(j->safety);
        urdf::JointSafety safety;
        if (j->safety) safety = *j->safety;
        for (double x : {safety.soft_lower_limit, safety.soft_upper_limit, safety.k_position, safety.k_velocity}) Put(x);
        std::cout << ',' << bool(j->calibration);
        for (const auto& edge : {j->calibration ? j->calibration->rising : nullptr, j->calibration ? j->calibration->falling : nullptr}) {
            std::cout << ',' << bool(edge);
            Put(edge ? *edge : 0);
        }
        std::cout << ',' << bool(j->dynamics);
        Put(j->dynamics ? j->dynamics->damping : 0);
        Put(j->dynamics ? j->dynamics->friction : 0);
        std::cout << ',' << bool(j->mimic) << ',' << (j->mimic ? j->mimic->joint_name : "-");
        Put(j->mimic ? j->mimic->multiplier : 0);
        Put(j->mimic ? j->mimic->offset : 0);
        std::cout << '\n';
    }
    if (!actuated.empty()) {
        parser.SetJointActuationType(actuated, ChParserURDF::ActuationType::SPEED);
        Lines("joints1", [&] { parser.PrintModelJoints(); });
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$tmp" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    -I/usr/include/urdfdom -I/usr/include/urdfdom_headers "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/urdf/ChParserURDF.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -lurdfdom_model -lconsole_bridge -ltinyxml2 -o "$tmp/reference"
{
    "$tmp/reference" 0 "$root/rust/tests/parser-urdf.urdf"
    "$tmp/reference" 1 "$root/data/urdf/box.urdf"
    "$tmp/reference" 2 "$root/data/robot/r2d2/r2d2.urdf"
    "$tmp/reference" 3 "$root/data/robot/robosimian/rs.urdf"
} > "$out/parser-urdf.csv"
