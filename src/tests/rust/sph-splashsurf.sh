#!/usr/bin/env bash
# bash sph-splashsurf.sh BUILD OUT   (shared Chrono_core build)
# Reference text of ChFsiSplashsurfSPH: the particle file of writeParticleFileJSON (SphUtilsPrint.cu, the overload on
# the marker positions and the reference array) and the command line of WriteReconstructedSurface, both cut out of the
# REAL sources with sed and compiled unchanged. Host vectors stand in for the thrust vectors; the build defines
# CHRONO_HAS_SPLASHSURF with the executable "splashsurf" and captures the text given to system() instead of running it.
# The cases put helper and ghost markers before the fluid range, as the reference array allows.
# Rows (texts are written as their byte codes):
#   1 c, helper markers, ghost markers, fluid particles, then 2 c, x, y, z per fluid particle
#   3 c, bytes of the particle file
#   4 c, radius, smoothing length, cube size, threshold, quiet, then 5 c, bytes of the extra arguments
#   6 c, bytes of the command
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/shim/chrono_fsi/sph"
printf '#pragma once\n#include "chrono/ChConfig.h"\n#define CHRONO_SPH_USE_DOUBLE\n' > "$tmp/shim/chrono_fsi/sph/ChFsiConfigSPH.h"
{
cat <<'CPP'
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
using std::abs;
using std::isfinite;
#include "chrono/utils/ChUtils.h"
#include "chrono_fsi/sph/ChFsiDataTypesSPH.h"
#include "chrono_fsi/sph/math/SphCustomMath.cuh"
namespace thrust {
template <typename T> using host_vector = std::vector<T>;
template <typename T> using device_vector = std::vector<T>;
}
static std::string captured;
static int capture(const char* s) { captured = s; return 0; }
#define CHRONO_HAS_SPLASHSURF
#define SPLASHSURF_EXECUTABLE "splashsurf"
namespace chrono { namespace fsi { namespace sph {
struct ChFsiFluidSystemSPH {};
class ChFsiSplashsurfSPH {
  public:
    explicit ChFsiSplashsurfSPH(const ChFsiFluidSystemSPH& sysSPH);
    void SetParticleRadius(double radius) { m_radius = radius; }
    void SetSmoothingLength(double length) { m_smoothing_length = length; }
    void SetCubeSize(double size) { m_cube_size = size; }
    void SetSurfaceThreshold(double threshold) { m_surface_threshold = threshold; }
    void AddArguments(const std::string& args) { m_arguments = args; }
    void WriteReconstructedSurface(const std::string& in_filename, const std::string& out_filename, bool quiet = false);
    const ChFsiFluidSystemSPH& m_sysSPH;
    double m_radius, m_cube_size, m_smoothing_length, m_surface_threshold;
    std::string m_arguments;
};
CPP
sed -n '/^void writeParticleFileJSON(const std::string& outfilename, thrust::device_vector<Real4>& posRadD/,/^}/p' "$root/src/chrono_fsi/sph/utils/SphUtilsPrint.cu"
sed -n '/^ChFsiSplashsurfSPH::ChFsiSplashsurfSPH(/,/^}  \/\/ end namespace sph/p' "$root/src/chrono_fsi/sph/ChFsiSplashsurfSPH.cpp" \
    | sed '/^void ChFsiSplashsurfSPH::WriteParticleFileJSON(/,/^}/d' | sed 's/system(syscmd.c_str())/capture(syscmd.c_str())/'
cat <<'CPP'
}}
using namespace chrono::fsi::sph;
static std::ofstream csv;
static void bytes(int tag, int c, const std::string& s) {
    csv << tag << ',' << c;
    for (unsigned char ch : s) csv << ',' << int(ch);
    csv << '\n';
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    std::vector<std::vector<double>> sets = {
        {0.1, -2.5, 1e-7, 1234567, 0.0, -0.0},
        {123.456789, 0.000123456, -1e20, 5e-324, std::numeric_limits<double>::max(), -2.2250738585072014e-308, 1.0, 2.0, 3.0},
        {0.05, 0.1, 0.15},
        {-0.3333333333333333, 2.0 / 3.0, 999999.5, 9999995, 0.1 + 0.2, 1e100},
    };
    int c = 0;
    for (size_t k = 0; k < sets.size(); k++, c++) {
        int helpers = k % 2, ghosts = int(k / 2) % 2;
        auto& s = sets[k];
        int n = int(s.size() / 3);
        csv << 1 << ',' << c << ',' << helpers << ',' << ghosts << ',' << n << '\n';
        thrust::device_vector<Real4> pos;
        thrust::host_vector<int4> ref;
        int start = 0;
        for (int h = 0; h < helpers; h++) pos.push_back(mR4(9, 9, 9, 0));
        if (helpers) { ref.push_back(::make_int4(start, start + helpers, -3, 0)); start += helpers; }
        for (int g = 0; g < ghosts; g++) pos.push_back(mR4(8, 8, 8, 0));
        if (ghosts) { ref.push_back(::make_int4(start, start + ghosts, -2, 0)); start += ghosts; }
        for (int i = 0; i < n; i++) {
            pos.push_back(mR4(s[3 * i], s[3 * i + 1], s[3 * i + 2], 0.01));
            csv << 2 << ',' << c << ',' << s[3 * i] << ',' << s[3 * i + 1] << ',' << s[3 * i + 2] << '\n';
        }
        ref.push_back(::make_int4(start, start + n, -1, 0));
        pos.push_back(mR4(7, 7, 7, 0));
        ref.push_back(::make_int4(start + n, start + n + 1, 0, 0));
        std::string file = std::string(argv[1]) + ".json";
        writeParticleFileJSON(file, pos, ref);
        std::ifstream in(file);
        std::stringstream text;
        text << in.rdbuf();
        bytes(3, c, text.str());
        std::remove(file.c_str());
    }
    struct Cmd { double r, l, cube, t; bool quiet; std::string args; };
    std::vector<Cmd> cmds = {
        {0.005, 1.5, 0.5, 0.6, false, ""},
        {0.0125, 2.0, 0.75, 0.55, true, "--mesh-cleanup=on"},
        {1.0 / 3.0, 1e-7, 1234.5678, 0.0, false, "-n 4 --output-dm-points out.vtk"},
    };
    for (auto& m : cmds) {
        ChFsiFluidSystemSPH sys;
        ChFsiSplashsurfSPH s(sys);
        s.SetParticleRadius(m.r);
        s.SetSmoothingLength(m.l);
        s.SetCubeSize(m.cube);
        s.SetSurfaceThreshold(m.t);
        s.AddArguments(m.args);
        csv << 4 << ',' << c << ',' << m.r << ',' << m.l << ',' << m.cube << ',' << m.t << ',' << int(m.quiet) << '\n';
        bytes(5, c, m.args);
        s.WriteReconstructedSurface("fluid.json", "surface.obj", m.quiet);
        bytes(6, c, captured);
        ++c;
    }
    return 0;
}
CPP
} > "$tmp/splash.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$tmp/shim" -I"$root/src" -I"$build" "$tmp/splash.cpp" -o "$tmp/splash" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/splash" "$out/sph-splashsurf.csv"
