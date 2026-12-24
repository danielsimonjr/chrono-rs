#!/usr/bin/env bash
# Usage: OPENCRG_DIR=... bash src/tests/rust/terrain-crg.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-crg.csv from the OpenCRG C library (OPENCRG_DIR is its
# source root, the folder holding c-api/) and CRGTerrain.cpp. Each row starts
# with a road index and a kind. Roads 0-40 are the files of
# data/vehicle/terrain/crg_roads in name order; roads 41-56 are text variants
# of some of them (VARIANTS below), written to OUT. OpenCRG level (a data set
# and contact point of its own per road, created by crgLoaderReadFile,
# crgCheck and crgContactPointCreate):
#   0: 1 and crgDataSetGetURange, GetVRange, GetIncrements, then
#      GetUtilityDataClosedTrack (flag, u min, u max); or 0 when the file is
#      not read or crgCheck refuses it;
#   1: u, v, then crgEvaluv2xy (return, x, y), crgEvaluv2z (return, z) and
#      crgEvaluv2pk (return, phi, curvature);
#   2: x, y, crgEvalxy2uv (return, u, v), in call order (the contact point
#      keeps a search history).
# CRGTerrain level (a terrain of its own per road, after the OpenCRG rows):
#  10: SimplifyMesh, UseMeshVisualization, SetRoadsidePostDistance as set, then
#      GetLength, GetWidth, IsPathClosed, GetStartHeading, GetStartPosition
#      (position, rotation wxyz), the u and v increments;
#  13: mesh vertex and face counts, then for sampled vertices: index, xyz, uv;
#  12: curve (0 centre line, 1 GetRoadBoundaryLeft, 2 GetRoadBoundaryRight),
#      point count, then for sampled points: index, xyz;
#  14: roadside post index, left post centre xyz, right post centre xyz;
#  15: ground body fixed flag, collision flag, position xyz;
#  11: location xyz, GetHeight, GetPoint xyz, GetNormal xyz (NaN where it
#      throws), GetCoefficientFriction; called in that order, in row order.
# Files over 5 MB (Nuerburgring, RoadCourse, RoadCourse_D) and the variants
# whose crgCheck fails have kind 0 rows only. Numbers have 17 digits.
set -euo pipefail
if (( $# != 2 )); then
    echo "usage: OPENCRG_DIR=... $0 BUILD OUT" >&2
    exit 2
fi
if [[ -z "${OPENCRG_DIR:-}" || ! -f "$OPENCRG_DIR/c-api/baselib/inc/crgBaseLib.h" ]]; then
    echo "$0: set OPENCRG_DIR to the OpenCRG source root (the folder holding c-api/baselib)" >&2
    exit 2
fi
crg=$(realpath "$OPENCRG_DIR")/c-api/baselib
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
ccompiler=$(setting CMAKE_C_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
cat > "$out/terrain-crg.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
// The contact point, increments and closed flag have no getters.
#define private public
#include "chrono_vehicle/terrain/CRGTerrain.h"
#undef private
#include "chrono_vehicle/terrain/CRGTerrain.cpp"

using namespace chrono;
using namespace chrono::vehicle;

std::ofstream out;

const char* FILES[] = {
    "Barber", "Horstwalde", "Nuerburgring", "RoadCourse", "RoadCourse_D", "circle_100m_left",
    "circle_100m_right", "circle_50m_left", "circle_50m_right", "detrended_rms_course_1in",
    "detrended_rms_course_1p5in", "detrended_rms_course_2in", "detrended_rms_course_3in",
    "detrended_rms_course_4in", "halfround_10in", "halfround_12in", "halfround_14in", "halfround_16in",
    "halfround_18in", "halfround_20in", "halfround_22in", "halfround_24in", "halfround_26in",
    "halfround_28in", "halfround_2in", "halfround_30in", "halfround_4in", "halfround_6in", "halfround_8in",
    "handmade_arc", "handmade_banked", "handmade_circle", "handmade_curved", "handmade_curved_banked_sloped",
    "handmade_curved_minimalist", "handmade_sloped", "handmade_sloped_opts", "handmade_straight",
    "handmade_straight_double", "handmade_straight_minimalist", "handmade_vtest"};
const int NFILES = 41;

// Variants: base file and (from, to) replacements of the first occurrence,
// the same in rust/tests/terrain_crg.rs and terrain_crg.mjs.
struct Variant {
    const char* base;
    std::vector<std::pair<std::string, std::string>> edits;
};
const char* STRAIGHT_ROAD = "$ROAD_CRG                                          ! crg road parameters";
std::vector<Variant> VARIANTS = {
    {"handmade_sloped_opts", {{"BORDER_MODE_U = 2", "BORDER_MODE_U = 1"}, {"BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25"},
                              {"BORDER_MODE_V = 2", "BORDER_MODE_V = 1"}, {"BORDER_OFFSET_V = 0.0", "BORDER_OFFSET_V = -0.125"}}},
    {"handmade_sloped_opts", {{"BORDER_MODE_U = 2", "BORDER_MODE_U = 3"}, {"BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25"},
                              {"BORDER_MODE_V = 2", "BORDER_MODE_V = 3"}, {"BORDER_OFFSET_V = 0.0", "BORDER_OFFSET_V = -0.125"}}},
    {"handmade_sloped_opts", {{"BORDER_MODE_U = 2", "BORDER_MODE_U = 4"}, {"BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25"},
                              {"BORDER_MODE_V = 2", "BORDER_MODE_V = 4"}, {"BORDER_OFFSET_V = 0.0", "BORDER_OFFSET_V = -0.125"}}},
    {"handmade_sloped_opts", {{"BORDER_MODE_U = 2", "BORDER_MODE_U = 0"}, {"BORDER_MODE_V = 2", "BORDER_MODE_V = 0"}}},
    {"handmade_sloped_opts", {{"BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25"},
                              {"REFLINE_CONTINUATION = 0", "REFLINE_CONTINUATION = 0\n  BORDER_SMOOTH_UBEG = 2.5\n  BORDER_SMOOTH_UEND = 4.0"}}},
    {"handmade_straight", {{STRAIGHT_ROAD, "$ROAD_CRG_OPTS\nBORDER_MODE_U = 4\nBORDER_MODE_V = 3\nBORDER_OFFSET_V = 0.5\n$\n$ROAD_CRG"}}},
    {"handmade_straight", {{STRAIGHT_ROAD, "$ROAD_CRG_OPTS\nBORDER_MODE_U = 3\nBORDER_MODE_V = 4\n$\n$ROAD_CRG"}}},
    {"handmade_straight", {{STRAIGHT_ROAD, "$ROAD_CRG_OPTS\nBORDER_MODE_U = 0\nBORDER_MODE_V = 1\nBORDER_OFFSET_V = 0.5\n$\n$ROAD_CRG"}}},
    {"circle_50m_left", {{"refline_continuation =   1.0000000000000000e+00", "refline_continuation =   1.0000000000000000e+00\nborder_mode_u = 1"}}},
    {"handmade_circle", {{"$ROAD_CRG                                          ! crg road parameters",
                          "$ROAD_CRG_OPTS\nREFLINE_CONTINUATION = 1\n$\n$ROAD_CRG"}}},
    {"handmade_straight", {{"REFERENCE_LINE_END_PHI   = 0.0", "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_START_S   = 0.02\n"
                                                             "REFERENCE_LINE_START_B   = 0.05\nREFERENCE_LINE_START_Z   = 1.5"}}},
    {"handmade_sloped", {{"REFERENCE_LINE_END_PHI   = 0.0", "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_END_Z     = 0.4"}}},
    {"handmade_curved", {{"REFERENCE_LINE_END_PHI   = 0.0", "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_END_X     = 21.5\n"
                                                           "REFERENCE_LINE_END_Y     = 2.0"}}},
    {"handmade_straight", {{STRAIGHT_ROAD, "$ROAD_CRG_MODS\nGRID_NAN_OFFSET = 0.1\n$\n$ROAD_CRG"}}},
    {"handmade_circle", {{"$ROAD_CRG                                          ! crg road parameters",
                          "$ROAD_CRG_OPTS\nWARN_CURV_GLOBAL = 1\n$\n$ROAD_CRG"},
                         {"LONG_SECTION_V_LEFT      = 1.50", "LONG_SECTION_V_LEFT      = 40.0"}}},
    {"handmade_circle", {{"$ROAD_CRG                                          ! crg road parameters",
                          "$ROAD_CRG_OPTS\nWARN_CURV_LOCAL = 1\n$\n$ROAD_CRG"}}},
};

std::string Read(const std::string& file) {
    std::ifstream in(file, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), {});
}

void Row(int r, int kind) {
    out << r << ',' << kind;
}
template <typename... T>
void Put(T... v) {
    ((out << ',' << v), ...);
}
void Put3(const ChVector3d& p) {
    out << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

bool Detailed(const std::string& name) {
    for (auto s : {"halfround_10in", "detrended_rms_course_1in", "circle_50m_left", "circle_100m_right", "Barber", "Horstwalde"})
        if (name == s)
            return true;
    return name.rfind("handmade_", 0) == 0;
}

// OpenCRG level; false when the file is refused.
bool Library(int r, const std::string& file, bool detailed) {
    int id = crgLoaderReadFile(file.c_str());
    if (id <= 0 || !crgCheck(id)) {
        Row(r, 0);
        Put(0);
        out << '\n';
        crgMemRelease();
        return false;
    }
    int cp = crgContactPointCreate(id);
    double ub, ue, vb, ve, ui, vi, cmin, cmax;
    int closed;
    crgDataSetGetURange(id, &ub, &ue);
    crgDataSetGetVRange(id, &vb, &ve);
    crgDataSetGetIncrements(id, &ui, &vi);
    crgDataSetGetUtilityDataClosedTrack(id, &closed, &cmin, &cmax);
    Row(r, 0);
    Put(1, ub, ue, vb, ve, ui, vi, closed, cmin, cmax);
    out << '\n';
    if (detailed) {
        std::vector<double> us = {ub - 7.3, ub - 0.37 * ui, ub, ub + ui, ub + 0.5 * ui, ue - 0.5 * ui, ue - ui, ue, ue + 0.6 * ui, ue + 4.1};
        for (int k = 1; k < 8; k++) {
            double u = ub + (ue - ub) * k / 8.0;
            us.push_back(u + 0.37 * ui);
            us.push_back(ub + ui * std::floor((u - ub) / ui));
        }
        if (closed) {
            us.push_back(cmax + 0.3);
            us.push_back(cmin - 0.2);
            us.push_back(ue + 0.5 * (ue - ub));
        }
        std::vector<double> vs = {vb - 0.8, vb, vb + 0.3 * (ve - vb), -0.05, 0.0, 0.05, 0.37 * ve, ve, ve + 1.1, vb + vi};
        std::vector<ChVector3d> xy;
        for (double u : us)
            for (double v : vs) {
                double x = 0, y = 0, z = 0, phi = 0, curv = 0;
                int a = crgEvaluv2xy(cp, u, v, &x, &y);
                int b = crgEvaluv2z(cp, u, v, &z);
                int c = crgEvaluv2pk(cp, u, v, &phi, &curv);
                Row(r, 1);
                Put(u, v, a, x, y, b, z, c, phi, curv);
                out << '\n';
                xy.push_back(ChVector3d(x + 0.013, y - 0.021, 0));
            }
        // Off-road points beside and beyond the road, then the samples again
        // in reverse (a different search history).
        double w = ve - vb;
        for (size_t k = 0; k < xy.size(); k += 7)
            xy.push_back(xy[k] + ChVector3d(2.5 * w, -1.5 * w, 0));
        xy.push_back(ChVector3d(1000, -500, 0));
        xy.push_back(ChVector3d(-300, 40, 0));
        for (size_t k = xy.size(); k-- > 0;)
            if (k % 3 == 0)
                xy.push_back(xy[k]);
        for (auto p : xy) {
            double u = 0, v = 0;
            int a = crgEvalxy2uv(cp, p.x(), p.y(), &u, &v);
            Row(r, 2);
            Put(p.x(), p.y(), a, u, v);
            out << '\n';
        }
    }
    crgMemRelease();
    return true;
}

struct Config {
    bool simplify = false, vis = true;
    double posts = 0;
};
Config Configure(const std::string& name) {
    Config c;
    if (name == "handmade_curved" || name == "circle_50m_left")
        c.vis = false;
    if (name == "handmade_sloped")
        c.simplify = true, c.vis = false;
    if (name == "Barber" || name == "halfround_10in")
        c.simplify = true;
    if (name == "handmade_circle" || name == "circle_50m_left" || name == "Horstwalde")
        c.posts = 12.5;
    if (name == "Barber")
        c.posts = 100;
    if (name == "handmade_arc")
        c.posts = 150;  // clamped to 100 m
    return c;
}

void Terrain(int r, const std::string& file, const std::string& name) {
    Config c = Configure(name);
    ChSystemNSC sys;
    auto terrain = std::make_unique<CRGTerrain>(&sys);
    terrain->SimplifyMesh(c.simplify);
    terrain->UseMeshVisualization(c.vis);
    terrain->SetRoadsidePostDistance(c.posts);
    terrain->Initialize(file);
    auto start = terrain->GetStartPosition();
    Row(r, 10);
    Put(c.simplify, c.vis, c.posts, terrain->GetLength(), terrain->GetWidth(), terrain->IsPathClosed(), terrain->GetStartHeading());
    Put3(start.pos);
    Put(start.rot.e0(), start.rot.e1(), start.rot.e2(), start.rot.e3(), terrain->m_uinc, terrain->m_vinc);
    out << '\n';
    auto mesh = terrain->GetMesh();
    auto& vertices = mesh->GetCoordsVertices();
    auto& uv = mesh->GetCoordsUV();
    size_t n = vertices.size();
    Row(r, 13);
    Put(n, mesh->GetIndicesVertices().size());
    out << '\n';
    std::vector<size_t> picks = {0, 1, 2, 7, n / 3, n / 2 + 1, n - 2, n - 1};
    if (n > 600)
        for (size_t k = 1; k < 40; k++)
            picks.push_back(k * (n / 40) + k % 5);
    for (size_t k : picks)
        if (k < n) {
            Row(r, 13);
            Put(k);
            Put3(vertices[k]);
            Put(uv[k].x(), uv[k].y());
            out << '\n';
        }
    std::shared_ptr<ChBezierCurve> curves[] = {terrain->GetRoadCenterLine(), terrain->GetRoadBoundaryLeft(), terrain->GetRoadBoundaryRight()};
    for (int which = 0; which < 3; which++) {
        size_t np = curves[which]->GetNumPoints();
        for (size_t k : {size_t(0), size_t(1), np / 2, np - 2, np - 1})
            if (k < np) {
                Row(r, 12);
                Put(which, np, k);
                Put3(curves[which]->GetPoint(k));
                out << '\n';
            }
    }
    std::vector<ChVector3d> posts;
    for (auto& s : terrain->GetGround()->GetVisualModel()->GetShapeInstances())
        if (std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape))
            posts.push_back(s.frame.GetPos());
    for (size_t k = 0; k + 1 < posts.size(); k += 2) {
        Row(r, 14);
        Put(k / 2);
        Put3(posts[k]);
        Put3(posts[k + 1]);
        out << '\n';
    }
    auto ground = terrain->GetGround();
    Row(r, 15);
    Put(ground->IsFixed(), ground->IsCollisionEnabled());
    Put3(ground->GetPos());
    out << '\n';
    // Queries: on the road, beside it, beyond its ends and far away.
    std::vector<ChVector3d> locs;
    double ub = terrain->m_ubeg, ue = terrain->m_uend, vb = terrain->m_vbeg, ve = terrain->m_vend;
    for (int i = 0; i <= 6; i++)
        for (double fv : {0.13, 0.5, 0.91}) {
            double u = ub + (ue - ub) * (i + 0.21) / 6.5, v = vb + fv * (ve - vb), x, y;
            crgEvaluv2xy(terrain->m_cpId, u, v, &x, &y);
            locs.push_back(ChVector3d(x, y, 1.7));
        }
    for (double u : {ub - 4.0, ue + 3.0, 0.5 * (ub + ue)})
        for (double v : {vb - 2.0, ve + 2.5}) {
            double x, y;
            crgEvaluv2xy(terrain->m_cpId, u, v, &x, &y);
            locs.push_back(ChVector3d(x, y, -0.4));
        }
    locs.push_back(ChVector3d(1000, -500, 3));
    locs.push_back(locs[4]);
    for (auto& loc : locs) {
        double h = terrain->GetHeight(loc);
        ChVector3d p = terrain->GetPoint(loc);
        ChVector3d nrm(NAN, NAN, NAN);
        try {
            nrm = terrain->GetNormal(loc);
        } catch (const std::exception&) {
        }
        Row(r, 11);
        Put3(loc);
        Put(h);
        Put3(p);
        Put3(nrm);
        Put(double(terrain->GetCoefficientFriction(loc)));
        out << '\n';
    }
    // The destructor calls crgMemRelease: only one terrain at a time.
}

std::string Replace(std::string text, const std::vector<std::pair<std::string, std::string>>& edits) {
    for (auto& e : edits) {
        size_t at = text.find(e.first);
        if (at == std::string::npos)
            throw std::runtime_error("variant edit not found: " + e.first);
        text.replace(at, e.first.size(), e.second);
    }
    return text;
}

int main(int argc, char** argv) {
    std::string dir = argv[1];
    std::string outdir = argv[2];
    SetChronoDataPath(argv[3]);
    crgMsgSetLevel(dCrgMsgLevelNone);
    out.open(outdir + "/terrain-crg.csv");
    out << std::setprecision(17);
    for (int r = 0; r < NFILES + (int)VARIANTS.size(); r++) {
        std::string name, file;
        if (r < NFILES) {
            name = FILES[r];
            file = dir + "/" + name + ".crg";
        } else {
            auto& v = VARIANTS[r - NFILES];
            name = std::string("variant_") + std::to_string(r);
            file = outdir + "/" + name + ".crg";
            std::ofstream(file, std::ios::binary) << Replace(Read(dir + "/" + v.base + ".crg"), v.edits);
        }
        bool detailed = r >= NFILES || Detailed(name);
        if (Library(r, file, detailed) && detailed)
            Terrain(r, file, name);
    }
}
CPP
cflags=(-O2 -g0 -ffp-contract=off -w -I"$crg/inc")
mkdir -p "$out/opencrg"
objects=()
for src in "$crg"/src/*.c; do
    obj="$out/opencrg/$(basename "${src%.c}").o"
    "${CC:-${ccompiler:-cc}}" "${cflags[@]}" -c "$src" -o "$obj"
    objects+=("$obj")
done
# The Eigen object layout must match the library build, so pass its architecture flag.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -ffp-contract=off -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build"
    -I"$root/src/chrono/collision/bullet" -I"$crg/inc" -isystem "$eigen" -isystem "$yaml")
"${CXX:-$compiler}" "${flags[@]}" "$out/terrain-crg.cpp" "${objects[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/terrain-crg"
(cd "$out" && timeout 600 "$out/terrain-crg" "$root/data/vehicle/terrain/crg_roads" "$out" "$root/data/")
