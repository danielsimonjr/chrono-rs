#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-component.sh BUILD OUT (shared Chrono_core)
# ChFfrfReductionResult::WriteFile, ReadFile, Recover and WriteVTK, ChFfrfBeamRecovery::Recover and
# ChFfrfRecoveredBeam::Section and SectionRotation (ChFfrfReduction.h, ChFfrfComponentFile.cpp) on a result filled
# by hand: two xyzrot boundary nodes joined by an Euler beam with a section shape, four xyz nodes of a tetrahedron,
# two fixed-interface modes and one gravity shape (15 reduced coordinates, 24 FE rows).
# OUT/fea-ffrf-component.json: the compiled WriteFile document.
# OUT/fea-ffrf-component.vtk: the compiled WriteVTK file at the frame and q of the CSV.
# Headerless OUT/fea-ffrf-component.csv, one field per row, 17 significant digits: code,values. Codes:
#   0 q (15), 1 frame (pos, quat), 2 recovered nodes (pos, quat per node), 3 recovered beam (end_a force, torque,
#   end_b force, torque, rotation_a, rotation_b), 4 sections (eta, force, torque, rotation per eta), 5 recovered
#   solid stress, 6 standalone beam recovery (u (12), then the 20 values of code 3), 7 surface read without the
#   surface entry (node indices).
# OUT/fea-ffrf-component.txt: "label<TAB>what()" of each refused call, or "label<TAB>ok" for an accepted variant.
# The variants replace the first occurrence of a text in the document (the table is repeated in the Rust and
# WebAssembly tests), and the file is read under the relative name component.json.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-component.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/component.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "chrono/fea/ChBeamSectionShape.h"
#include "chrono/fea/ChFfrfReduction.h"

using namespace chrono;
using namespace chrono::fea;

static void Row(int code, const std::vector<double>& v) {
    std::printf("%d", code);
    for (double x : v)
        std::printf(",%.17g", x);
    std::printf("\n");
}
static void Add(std::vector<double>& v, const ChVector3d& a) { v.insert(v.end(), {a.x(), a.y(), a.z()}); }
static void Add(std::vector<double>& v, const ChQuaternion<>& q) { v.insert(v.end(), {q.e0(), q.e1(), q.e2(), q.e3()}); }
static void Add(std::vector<double>& v, const ChFfrfRecoveredBeam& b) {
    Add(v, b.end_a.force), Add(v, b.end_a.torque), Add(v, b.end_b.force), Add(v, b.end_b.torque);
    Add(v, b.rotation_a), Add(v, b.rotation_b);
}
static ChMatrixDynamic<> Fill(int rows, int cols, double a, double b, double scale) {
    ChMatrixDynamic<> m(rows, cols);
    for (int i = 0; i < rows; ++i)
        for (int j = 0; j < cols; ++j)
            m(i, j) = scale * std::cos(a * i + b * j + 0.25);
    return m;
}
static std::string Read(const std::string& file) {
    std::ifstream in(file);
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}
static void Write(const std::string& file, const std::string& text) {
    std::ofstream o(file);
    o << text;
}

int main() {
    std::ofstream txt(OUT_TXT);
    auto reject = [&](const std::string& label, const std::function<void()>& f) {
        try {
            f();
            txt << label << "\tok\n";
        } catch (const std::exception& e) {
            txt << label << '\t' << e.what() << '\n';
        }
    };
    ChFfrfReductionResult r;
    r.reference_center = ChVector3d(0.1, -0.2, 0.3);
    r.reference_positions.resize(6, 3);
    for (int i = 0; i < 6; ++i)
        r.reference_positions.row(i) << 0.5 * i, std::sin(1.0 * i), 0.3 * std::cos(1.0 * i);
    r.node_dof_offsets = {0, 6, 12, 15, 18, 21, 24};
    ChQuaternion<> q0 = QuatFromAngleAxis(0.4, ChVector3d(0, 0, 1)), q1 = QuatFromAngleAxis(-1.1, ChVector3d(1, 2, 2).GetNormalized());
    r.reference_rotations = {q0, q1, QUNIT, QUNIT, QUNIT, QUNIT};
    r.surface = {{2, 3, 4}, {2, 4, 5}};
    r.boundary_indices = {0, 1};
    r.num_requested_modes = 2;
    r.num_dynamic_modes = 2;
    r.num_gravity_shapes = 1;
    r.fixed_interface_eigenvalues.resize(2);
    r.fixed_interface_eigenvalues << 12.5, 980.25;
    r.Psi = Fill(24, 15, 0.37, 0.91, 1e-2);
    r.model.boundary_reference = r.reference_positions.topRows(2);
    r.model.boundary_rotations = {q0, q1};
    r.model.Mbar = Fill(15, 15, 0.21, 0.21, 1.5);
    r.model.Kbar = Fill(15, 15, 0.13, 0.13, 2e4);
    r.model.Rbar = Fill(15, 15, 0.11, 0.11, 0.3);
    r.model.Gamma = Fill(15, 6, 0.3, 0.7, 1.0);
    r.model.M0 = Fill(21, 21, 0.17, 0.17, 3.0);
    r.model.C = Fill(45, 21, 0.05, 0.29, 0.7);
    r.model.H = Fill(45, 45, 0.07, 0.07, 0.9);
    ChFfrfBeamRecovery beam;
    beam.element_index = 7;
    beam.node_a = 0;
    beam.node_b = 1;
    beam.reference_rotation = QuatFromAngleAxis(0.8, ChVector3d(0.3, -1, 0.4).GetNormalized());
    beam.stiffness.resize(12, 12);
    for (int i = 0; i < 12; ++i)
        for (int j = 0; j < 12; ++j)
            beam.stiffness(i, j) = 1e3 * (std::cos(0.3 * (i + 1) * (j + 1)) + (i == j ? 20 : 0));
    std::vector<std::vector<ChVector3d>> lines = {{{0, -0.05, -0.1}, {0, 0.05, -0.1}, {0, 0.05, 0.1}, {0, -0.05, 0.1}, {0, -0.05, -0.1}}, {{0, 0, 0}}};
    beam.section_shape = chrono_types::make_shared<ChBeamSectionShapePolyline>(lines);
    r.beam_recovery = {beam};
    ChFfrfSolidRecovery solid;
    solid.element_index = 3;
    solid.nodes = {2, 3, 4, 5};
    solid.stress = Fill(6, 12, 0.41, 0.23, 5e3);
    r.solid_recovery = {solid};
    r.WriteFile(OUT_JSON);
    const std::string text = Read(OUT_JSON);
    Write("component.json", text);

    ChVectorDynamic<> q(15);
    std::vector<double> qv;
    for (int j = 0; j < 15; ++j)
        q[j] = 0.05 * std::sin(0.9 * j + 0.4), qv.push_back(q[j]);
    Row(0, qv);
    ChFrame<> frame(ChVector3d(0.3, -1.2, 2), QuatFromAngleAxis(0.7, ChVector3d(1, 2, -0.5).GetNormalized()));
    std::vector<double> fv;
    Add(fv, frame.GetPos()), Add(fv, frame.GetRot());
    Row(1, fv);
    const auto read = ChFfrfReductionResult::ReadFile("component.json");
    const auto state = read.Recover(frame, q);
    std::vector<double> nodes, beams, sections, solids;
    for (const auto& n : state.nodes)
        Add(nodes, n.GetPos()), Add(nodes, n.GetRot());
    Row(2, nodes);
    Add(beams, state.beams[0]);
    Row(3, beams);
    for (double eta : {-1.0, -0.35, 0.0, 0.6, 1.0}) {
        sections.push_back(eta);
        const auto w = state.beams[0].Section(eta);
        Add(sections, w.force), Add(sections, w.torque), Add(sections, state.beams[0].SectionRotation(eta));
    }
    Row(4, sections);
    for (double s : state.solids[0])
        solids.push_back(s);
    Row(5, solids);
    ChVectorN<double, 12> u;
    std::vector<double> uv;
    for (int k = 0; k < 12; ++k)
        u[k] = (k % 6 < 3 ? 0.02 : 0.9) * std::sin(1.3 * k + 0.2), uv.push_back(u[k]);
    Add(uv, read.beam_recovery[0].Recover(frame, u));
    Row(6, uv);
    read.WriteVTK(OUT_VTK, frame, q);

    // Refused calls.
    reject("recover_incomplete", [&] { read.Recover(frame, q.head(14)); });
    reject("chart_cut", [&] {
        ChVectorN<double, 12> v = u;
        v.segment<3>(9) = ChVector3d(2, -2, 1.5).eigen();
        read.beam_recovery[0].Recover(frame, v);
    });
    reject("section_above", [&] { state.beams[0].Section(1.5); });
    reject("section_below", [&] { state.beams[0].SectionRotation(-1.0000001); });
    reject("write_nonfinite", [&] {
        auto bad = read;
        bad.model.Kbar(0, 0) = NAN;
        bad.WriteFile("bad.json");
    });
    struct Variant {
        const char* label;
        std::string find, replace;
    };
    const std::vector<Variant> variants = {
        {"not_json", "{", "x{"},
        {"trailing", "\n}\n", "\n} x\n"},
        {"format", "\"chrono-ffrf-component\"", "\"chrono-ffrf-other\""},
        {"version", "\"version\": 1", "\"version\": 2"},
        {"duplicate_key", "\"format\": \"chrono-ffrf-component\",", "\"format\": \"chrono-ffrf-component\", \"format\": \"x\","},
        {"missing_center", "\"reference_center\"", "\"reference_centre\""},
        {"center_size", "\"reference_center\": [", "\"reference_center\": [1.0, "},
        {"offsets_first", "\"node_dof_offsets\": [0,", "\"node_dof_offsets\": [1,"},
        {"offsets_stride", "\"node_dof_offsets\": [0, 6, 12,", "\"node_dof_offsets\": [0, 6, 10,"},
        {"rotation_unit", "1.0, 0.0, 0.0, 0.0", "1.5, 0.0, 0.0, 0.0"},
        {"boundary_repeat", "\"boundary_indices\": [0, 1]", "\"boundary_indices\": [0, 0]"},
        {"count_negative", "\"num_requested_modes\": 2", "\"num_requested_modes\": -2"},
        {"count_float", "\"num_dynamic_modes\": 2", "\"num_dynamic_modes\": 2.0"},
        {"psi_rows", "\"rows\": 24", "\"rows\": 23"},
        {"counts", "\"num_gravity_shapes\": 1", "\"num_gravity_shapes\": 0"},
        {"too_big", "980.25", "1e999"},
        {"nonnumeric", "980.25", "\"a\""},
        {"beam_node", "\"node_b\": 1", "\"node_b\": 2"},
        {"beam_range", "\"node_b\": 1", "\"node_b\": 6"},
        {"section_odd", "\"section_shape\": [[", "\"section_shape\": [[0.5, "},
        {"section_empty", "\"section_shape\": [[", "\"section_shape\": [], \"x\": [["},
        {"no_section", "\"section_shape\"", "\"section_shapes\""},
        {"tet_rotating", "\"nodes\": [2,", "\"nodes\": [0,"},
        {"tet_three", "\"nodes\": [2, 3, 4, 5]", "\"nodes\": [2, 3, 4]"},
        {"tet_range", "\"nodes\": [2,", "\"nodes\": [9,"},
        {"surface_mod3", "\"surface\": [2,", "\"surface\": [5, 2,"},
        {"surface_range", "\"surface\": [2,", "\"surface\": [6,"},
        {"beams_object", "\"beam_recovery\": [", "\"beam_recovery\": {}, \"y\": ["},
    };
    for (const auto& v : variants)
        reject(v.label, [&] {
            std::string t = text;
            const auto at = t.find(v.find);
            if (at == std::string::npos)
                throw std::runtime_error("variant text not found");
            t.replace(at, v.find.size(), v.replace);
            Write("component.json", t);
            ChFfrfReductionResult::ReadFile("component.json");
        });
    // Without the surface entry, the surface is that of the tetrahedra.
    {
        std::string t = text;
        const std::string entry = "\n    \"surface\": [2, 3, 4, 2, 4, 5],";
        const auto at = t.find(entry);
        if (at == std::string::npos)
            throw std::runtime_error("surface entry not found");
        t.erase(at, entry.size());
        Write("component.json", t);
        std::vector<double> s;
        for (const auto& tri : ChFfrfReductionResult::ReadFile("component.json").surface)
            for (unsigned int n : tri)
                s.push_back(n);
        Row(7, s);
    }
}
CPP
"$compiler" -std=c++17 -O2 -DOUT_TXT="\"$out/fea-ffrf-component.txt\"" -DOUT_JSON="\"$tmp/original.json\"" \
    -DOUT_VTK="\"$out/fea-ffrf-component.vtk\"" -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} \
    "$tmp/component.cpp" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/component"
(cd "$tmp" && ./component > "$out/fea-ffrf-component.csv")
cp "$tmp/original.json" "$out/fea-ffrf-component.json"
