#!/usr/bin/env bash
# Usage: bash parser-fluid-yaml.sh BUILD OUT (shared Chrono_core)
# Loads every SPH and TDPF fluid file of data/yaml/fsi, and the synthetic files listed
# in rust/tests/parser-fluid-yaml.list, with the real ChParserSphYAML and
# ChParserTdpfYAML, and writes the members that the readers fill as rows of
#   file,path,value
# to OUT/parser-fluid-yaml.csv. Numbers have 17 significant digits. A file that the
# C++ parser rejects has one row "error". Chrono::FSI needs CUDA (SPH) and SEA-Stack
# (TDPF), so the parser sources are compiled against the stand-in headers of
# fsi-standin.sh. The members are private, so the reference includes the parser headers with
# private and protected made public.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-fluid-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
fsi="$root/src/chrono_fsi"
tests="$root/rust/tests"
here=$(realpath "$(dirname "$0")")
cd "$tmp"
source "$here/fsi-standin.sh"
fsi_standin "$fsi"

cat > reference.cpp <<'CPP'
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>
#define private public
#define protected public
#include "chrono_parsers/yaml/ChParserSphYAML.h"
#include "chrono_parsers/yaml/ChParserTdpfYAML.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionRepeat.h"
#undef private
#undef protected
#include "chrono/core/ChDataPath.h"
#include "visual_rows.h"

using namespace chrono;
using namespace chrono::parsers;
namespace sph = chrono::fsi::sph;
namespace tdpf = chrono::fsi::tdpf;

static void common(Rows& o, const std::string& p, const ChParserYAML& d) {
    const auto& v = d.m_vis_settings;
    o.f(p + ".visual.render", v.render);
    o.n(p + ".visual.render_fps", v.render_fps);
    o.t(p + ".visual.camera_vertical", v.camera_vertical == CameraVerticalDir::Y ? "Y" : "Z");
    o.v3(p + ".visual.camera_location", v.camera_location);
    o.v3(p + ".visual.camera_target", v.camera_target);
    o.f(p + ".visual.enable_shadows", v.enable_shadows);
    o.f(p + ".visual.write_images", v.write_images);
    o.t(p + ".visual.image_type", v.image_type);
    const auto& u = d.m_output_settings;
    o.t(p + ".output.format", u.format == ChOutput::Format::ASCII ? "ASCII" : u.format == ChOutput::Format::HDF5 ? "HDF5" : "NONE");
    o.t(p + ".output.mode", u.mode == ChOutput::Mode::SERIES ? "SERIES" : "FRAMES");
    o.n(p + ".output.fps", u.fps);
}

static void dump_sph(Rows& o, const ChParserSphYAML& d) {
    std::string p = "sph";
    o.t(p + ".name", d.m_name);
    o.f(p + ".use_degrees", d.m_use_degrees);
    o.f(p + ".files.relative", d.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t(p + ".files.root", d.m_file_handler.m_relative_path);
    o.t(p + ".physics_problem", d.m_material.physics_problem == sph::PhysicsProblem::CRM ? "CRM" : "CFD");
    bool cyl = d.m_geometry_type == ChParserSphYAML::GeometryType::CYLINDRICAL;
    o.t(p + ".geometry_type", cyl ? "CYLINDRICAL" : "CARTESIAN");
    dump(o, p + ".fluid", d.m_material.fluid_props);
    dump(o, p + ".soil", d.m_material.soil_props);
    o.f(p + ".depth_based_pressure", d.m_depth_based_pressure);
    o.n(p + ".zero_height", d.m_zero_height);
    o.f(p + ".initial_velocity", d.m_initial_velocity);
    o.v3(p + ".velocity", d.m_velocity);
    o.f(p + ".has_wavetank", d.m_has_wavetank);
    if (d.m_has_wavetank) {
        const auto& w = d.m_wavetank;
        auto q = p + ".wavetank";
        o.t(q + ".type", w.type == sph::ChFsiProblemWavetank::WavemakerType::FLAP ? "FLAP" : "PISTON");
        o.v3(q + ".dimensions", w.container.dimensions);
        o.v3(q + ".origin", w.container.origin);
        o.n(q + ".depth", w.depth);
        o.f(q + ".end_wall", w.end_wall);
        o.f(q + ".has_profile", w.profile != nullptr);
        if (w.profile)
            o.pairs(q + ".profile", w.profile->GetTable());
        function(o, q + ".actuation", w.actuation);
        o.n(q + ".actuation_delay", w.actuation_delay);
    }
    auto box = [&](const std::string& q, const ChParserSphYAML::BoxDomain& b) {
        o.v3(q + ".dimensions", b.dimensions);
        o.v3(q + ".origin", b.origin);
        o.n(q + ".wall_code", b.wall_code);
    };
    auto annulus = [&](const std::string& q, const ChParserSphYAML::AnnulusDomain& b) {
        o.n(q + ".inner_radius", b.inner_radius);
        o.n(q + ".outer_radius", b.outer_radius);
        o.n(q + ".height", b.height);
        o.v3(q + ".origin", b.origin);
        o.n(q + ".wall_code", b.wall_code);
    };
    const auto& g = d.m_geometry;
    o.f(p + ".has_fluid_domain", g.fluid_domain_cartesian || g.fluid_domain_cylindrical);
    if (g.fluid_domain_cartesian)
        box(p + ".fluid_domain", *g.fluid_domain_cartesian);
    if (g.fluid_domain_cylindrical)
        annulus(p + ".fluid_domain", *g.fluid_domain_cylindrical);
    o.f(p + ".has_container", g.container_cartesian || g.container_cylindrical);
    if (g.container_cartesian)
        box(p + ".container", *g.container_cartesian);
    if (g.container_cylindrical)
        annulus(p + ".container", *g.container_cylindrical);
    o.f(p + ".has_computational_domain", g.computational_domain != nullptr);
    if (g.computational_domain) {
        auto q = p + ".computational_domain";
        o.v3(q + ".min", g.computational_domain->aabb.min);
        o.v3(q + ".max", g.computational_domain->aabb.max);
        o.t(q + ".bc.x", name(g.computational_domain->bc_type.x));
        o.t(q + ".bc.y", name(g.computational_domain->bc_type.y));
        o.t(q + ".bc.z", name(g.computational_domain->bc_type.z));
    }
    o.n(p + ".sim.end_time", d.m_sim.end_time);
    o.v3(p + ".sim.gravity", d.m_sim.gravity);
    o.n(p + ".sim.time_step", d.m_sim.time_step);
    o.f(p + ".sim.has_frame_acceleration", d.m_frame_acc != nullptr);
    if (d.m_frame_acc) {
        o.v3(p + ".sim.frame_acceleration.direction", d.m_frame_acc_dir);
        function(o, p + ".sim.frame_acceleration.function", d.m_frame_acc);
    }
    dump(o, p + ".sph", d.m_sim.sph);
    common(o, p, d);
}

static void dump_tdpf(Rows& o, const ChParserTdpfYAML& d) {
    std::string p = "tdpf";
    o.t(p + ".name", d.m_name);
    o.f(p + ".use_degrees", d.m_use_degrees);
    o.f(p + ".files.relative", d.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t(p + ".files.root", d.m_file_handler.m_relative_path);
    o.t(p + ".h5_file", d.m_h5_file);
    o.n(p + ".h5_reference_points.n", (double)d.m_h5_ref_points.size());
    for (size_t i = 0; i < d.m_h5_ref_points.size(); i++)
        o.v3(p + ".h5_reference_points." + std::to_string(i), d.m_h5_ref_points[i]);
    o.v3(p + ".gravity", d.m_gravity);
    dump(o, p + ".sea_state", d.m_sea_state);
    o.n(p + ".ramp_duration", d.m_ramp_duration);
    o.t(p + ".radiation.method", d.m_radiation_method == tdpf::ChTdpfRadiationMethod::STATE_SPACE ? "STATE_SPACE" : "RIRF_CONVOLUTION");
    o.n(p + ".radiation.truncation_time", d.m_radiation_truncation_time);
    dump(o, p + ".radiation", d.m_kernel_processing);
    dump(o, p + ".radiation", d.m_state_space_options);
    auto e = d.m_excitation_method;
    o.t(p + ".excitation.method", e == tdpf::ChTdpfExcitationMethod::IRF_CONVOLUTION ? "IRF_CONVOLUTION" : e == tdpf::ChTdpfExcitationMethod::FREQUENCY_DOMAIN ? "FREQUENCY_DOMAIN" : "AUTO");
    o.t(p + ".excitation.interpolation", d.m_excitation_interp == tdpf::ChTdpfExcitationInterpolation::POLAR ? "POLAR" : "CARTESIAN");
    o.n(p + ".excitation.truncation_time", d.m_excitation_truncation_time);
    o.t(p + ".diagnostics_output_dir", d.m_diagnostics_output_dir);
    common(o, p, d);
}

#ifdef CHRONO_VSG
// GetSphVisualizationSettings, GetSplashsurfParameters and UseSplashurf.
static void settings(Rows& o, const ChParserSphYAML& d) {
    dump(o, "sph.sph_visual", d.GetSphVisualizationSettings());
    if (d.UseSplashurf() != d.GetSphVisualizationSettings().use_splashsurf || &d.GetSplashsurfParameters() != &d.GetSphVisualizationSettings().splashsurf_params)
        throw std::logic_error("getters of other settings");
}

static void settings(Rows& o, const ChParserTdpfYAML& d) {
    const auto& s = d.GetTdpfVisualizationSettings();
    using Mode = tdpf::ChTdpfVisualizationVSG::ColorMode;
    std::string p = "tdpf.tdpf_visual";
    o.n(p + ".update_fps", s.update_fps);
    o.t(p + ".color_type", s.mode == Mode::HEIGHT ? "HEIGHT" : s.mode == Mode::VELOCITY_MAG ? "VELOCITY" : "NONE");
    o.t(p + ".color_map", map_name(s.colormap));
    o.n(p + ".range.x", s.range.x());
    o.n(p + ".range.y", s.range.y());
}
#endif

int main(int argc, char** argv) {
    // argv: output, then triples: kind label file. Kinds: sph, tdpf.
    SetChronoDataPath("");
    std::ofstream out(argv[1]);
    for (int a = 2; a + 2 < argc + 0; a += 3) {
        std::string kind = argv[a], label = argv[a + 1], file = argv[a + 2];
        Rows rows;
        try {
            if (kind == "sph") {
                ChParserSphYAML d(file);
#ifdef CHRONO_VSG
                settings(rows, d);
#else
                dump_sph(rows, d);
#endif
            } else {
                ChParserTdpfYAML d(file);
#ifdef CHRONO_VSG
                settings(rows, d);
#else
                dump_tdpf(rows, d);
#endif
            }
        } catch (const std::exception& e) {
            rows.r.clear();
            rows.t("error", "1");
        }
        out << std::setprecision(17);
        for (auto& kv : rows.r)
            out << label << ',' << kv.first << ',' << kv.second << '\n';
    }
    return 0;
}
CPP

flags=(-std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$tmp/standin" -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen")
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -w -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n' > yaml_settings.h
flags+=(-include "$PWD/yaml_settings.h")
"$compiler" "${flags[@]}" -c "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserCfdYAML.cpp" \
    "$root/src/chrono_parsers/yaml/ChParserSphYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserTdpfYAML.cpp" sph_standin.cpp reference.cpp
link() { "$compiler" "$@" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$name"; }
name=reference
link *.o
# The parsers again with CHRONO_VSG, for the settings of the visualization plugins.
mkdir visual
printf '#define CHRONO_VSG\n' > visual/settings.h
yaml_objects=$(for f in "$yaml"/src/*.cpp; do echo "../$(basename "${f%.cpp}").o"; done)
(cd visual && "$compiler" "${flags[@]}" -include "$tmp/visual/settings.h" -c "$root/src/chrono_parsers/yaml/ChParserSphYAML.cpp" \
    "$root/src/chrono_parsers/yaml/ChParserTdpfYAML.cpp" ../sph_visual_standin.cpp ../tdpf_visual_standin.cpp ../reference.cpp &&
    name=../reference_visual && link *.o $yaml_objects ../ChParserYAML.o ../ChParserCfdYAML.o ../sph_standin.o)

args=()
add() { args+=("$1" "$2" "$3"); }
for f in baffle_flow/sph cylinder_drop/sph dam_break/sph flexible_cable/sph_cfd flexible_cable/sph_crm flexible_cable_shaking_tank/sph sphere_drop/sph wave_tank/sph; do
    add sph "data/yaml/fsi/$f.yaml" "$root/data/yaml/fsi/$f.yaml"
done
for f in sphere_decay/tdpf sphere_regular_waves/tdpf; do
    add tdpf "data/yaml/fsi/$f.yaml" "$root/data/yaml/fsi/$f.yaml"
done
# Synthetic files: every key, every enumeration value and every assertion.
while read -r kind _mode name; do
    [ -n "$kind" ] && add "$kind" "rust/tests/$name" "$tests/$name"
done < "$tests/parser-fluid-yaml.list"
(cd "$root" && "$tmp/reference" "$tmp/members.csv" "${args[@]}" && "$tmp/reference_visual" "$tmp/visual.csv" "${args[@]}")
# The rows of a file: its members, then its plugin settings. A file that one of the two builds rejects is an error.
awk -F, '
    { if (!($1 in seen)) { seen[$1] = 1; order[++n] = $1 } if ($2 == "error") bad[$1] = 1; else rows[$1] = rows[$1] $0 "\n" }
    END { for (i = 1; i <= n; i++) if (order[i] in bad) print order[i] ",error,1"; else printf "%s", rows[order[i]] }
' "$tmp/members.csv" "$tmp/visual.csv" > "$out/parser-fluid-yaml.csv"
test -s "$out/parser-fluid-yaml.csv"
