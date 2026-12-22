#!/usr/bin/env bash
# Usage: bash src/tests/rust/tdpf-bemio.sh BUILD OUT
# BUILD is any Chrono build directory (for the compiler and Eigen). Requires the
# SEA-Stack submodule at c02556b563fa7f52209afca38f350637edd57848 and libhdf5 with
# its C++ API. Compiles the real seastack::hydro_io::H5FileInfo::ReadH5Data and
# reads the 5 m and 0.12 m BEMIO spheres and the OSWEC flap (10 wave headings) with
# one body.
# Headerless OUT/cpp.csv, one record per line: file (0 sphere_5.0, 1 sphere_0.12, 2 oswec),
# field, count, values. Fields: 0 rho, g, water depth, wave directions [rad];
# 1 displaced volume, RIRF time step; 2 cg; 3 cb; 4 linear restoring (rows, cols,
# values); 5 infinite-frequency added mass x rho (rows, cols, values); 6 RIRF time;
# 7 RIRF tensor dims, then every 7th value of the row-major tensor; 8 frequencies;
# 9 excitation magnitude x rho g (dims, every value; every 7th for file 2); 10
# excitation phase (the same); 11 excitation IRF time; 12 excitation IRF x rho g (rows, cols,
# every 7th value of the row-major matrix). Files 3 to 16: see the end.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sea=${CH_SEASTACK_DIR:-"$root/src/chrono_thirdparty/SEA-Stack"}
if [[ ! -f "$sea/libs/hydro_io/src/h5_reader.cpp" ]]; then
    echo "Initialize src/chrono_thirdparty/SEA-Stack or set CH_SEASTACK_DIR to its source." >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tdpf-bemio.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/bemio.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>
#include <seastack/hydro_io/h5_reader.h>

static void record(int file, int field, const std::vector<double>& v) {
    std::printf("%d,%d,%zu", file, field, v.size());
    for (double x : v)
        std::printf(",%.17g", x);
    std::printf("\n");
}

static std::vector<double> vec(const Eigen::VectorXd& v) {
    return std::vector<double>(v.data(), v.data() + v.size());
}

static std::vector<double> mat(const Eigen::MatrixXd& m, int stride) {
    std::vector<double> out = {double(m.rows()), double(m.cols())};
    long k = 0;
    for (Eigen::Index i = 0; i < m.rows(); i++)
        for (Eigen::Index j = 0; j < m.cols(); j++, k++)
            if (k % stride == 0)
                out.push_back(m(i, j));
    return out;
}

static std::vector<double> tensor(const Eigen::Tensor<double, 3>& t, int stride) {
    std::vector<double> out = {double(t.dimension(0)), double(t.dimension(1)), double(t.dimension(2))};
    long n = 0;
    for (Eigen::Index i = 0; i < t.dimension(0); i++)
        for (Eigen::Index j = 0; j < t.dimension(1); j++)
            for (Eigen::Index k = 0; k < t.dimension(2); k++, n++)
                if (n % stride == 0)
                    out.push_back(t(i, j, k));
    return out;
}

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--depth") {
        // Files 3, 4, ... with no body: rho, g, 1 for an infinite water depth (else
        // 0), then the finite water depth (else 0).
        for (int f = 2; f < argc; f++) {
            try {
                auto data = seastack::hydro_io::H5FileInfo(argv[f], 0).ReadH5Data();
                const auto& sim = data.GetSimulationInfo();
                const double wd = sim.water_depth;
                record(f + 1, 0, {sim.rho, sim.g, std::isinf(wd) ? 1.0 : 0.0, std::isinf(wd) ? 0.0 : wd});
            } catch (const std::exception&) {
                record(f + 1, 13, {});
            }
        }
        return 0;
    }
    for (int f = 1; f < argc; f++) {
        auto data = seastack::hydro_io::H5FileInfo(argv[f], 1).ReadH5Data();
        int file = f - 1;
        const auto& sim = data.GetSimulationInfo();
        std::vector<double> s = {sim.rho, sim.g, sim.water_depth};
        for (Eigen::Index i = 0; i < sim.wave_directions.size(); i++)
            s.push_back(sim.wave_directions[i]);
        record(file, 0, s);
        const auto& b = data.GetBodyInfos()[0];
        record(file, 1, {b.disp_vol, b.rirf_timestep});
        record(file, 2, vec(b.cg));
        record(file, 3, vec(b.cb));
        record(file, 4, mat(b.lin_matrix, 1));
        record(file, 5, mat(b.inf_added_mass, 1));
        record(file, 6, vec(b.rirf_time_vector));
        record(file, 7, tensor(b.rirf_matrix, 7));
        const auto& r = data.GetRegularWaveInfos()[0];
        record(file, 8, vec(r.freq_list));
        record(file, 9, tensor(r.excitation_mag_matrix, file < 2 ? 1 : 7));
        record(file, 10, tensor(r.excitation_phase_matrix, file < 2 ? 1 : 7));
        const auto& q = data.GetIrregularWaveInfos()[0];
        record(file, 11, vec(q.excitation_irf_time));
        record(file, 12, mat(q.excitation_irf_matrix, 7));
    }
}
CPP
# Log messages are not part of the result: the two functions the reader calls are stubs.
cat > "$tmp/log.cpp" <<'CPP'
#include <seastack/infra/logging.h>
namespace seastack::infra {
void cli::LogWarning(const std::string&) {}
void debug::LogDebug(const std::string&) {}
}  // namespace seastack::infra
CPP
libs="$sea/libs"
"$compiler" -std=c++17 -O2 -isystem "$eigen" $(pkg-config --cflags hdf5) \
    -I"$libs/hydro_io/include" -I"$libs/hydro/include" -I"$libs/core/include" -I"$libs/infrastructure/include" \
    "$tmp/bemio.cpp" "$libs/hydro_io/src/h5_reader.cpp" "$libs/hydro/src/hydro_data.cpp" \
    "$tmp/log.cpp" \
    $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o "$tmp/bemio"
"$tmp/bemio" "$root/data/fsi-tdpf/sphere_5.0/sphere.h5" "$root/data/fsi-tdpf/sphere_0.12/sphere.h5" \
    "$root/data/fsi-tdpf/oswec/oswec.h5" > "$out/cpp.csv"
# Water depth given as a string: h5py writes OUT/tdpf-bemio-depth.<k>.h5, k = 3, 4, ...
# (copy them to rust/tests), and the real ReadH5Data reads each with no body. Fixed-
# length strings follow std::stod; a variable-length string is read as the bytes of
# a char pointer, so the depth keeps its initial 0. Field 13 marks an exception.
"${PYTHON:-python3}" - "$out" <<'PY'
import sys
import h5py
import numpy as np
cases = [b"250", b"0x10", b"\n250", b"\x00 250", b"250x", b" Infinite\t", b"1e400",
         b"1e-310", b"-0x1.8p1", b"1e", b"  .5e+1 \n", b"inf", b"+7.25\x00\x00", "250"]
for k, text in enumerate(cases, start=3):
    with h5py.File(f"{sys.argv[1]}/tdpf-bemio-depth.{k}.h5", "w", libver="earliest") as f:
        f["simulation_parameters/rho"] = 1025.0
        f["simulation_parameters/g"] = 9.81
        if isinstance(text, bytes):
            f["simulation_parameters/water_depth"] = np.bytes_(text)
        else:
            f.create_dataset("simulation_parameters/water_depth", data=text,
                             dtype=h5py.string_dtype("ascii"))
PY
"$tmp/bemio" --depth "$out"/tdpf-bemio-depth.{3..16}.h5 >> "$out/cpp.csv"
