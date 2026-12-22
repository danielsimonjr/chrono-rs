#!/usr/bin/env bash
# Usage: bash src/tests/rust/hdf5-utils.sh BUILD OUT [PYTHON]
# BUILD is a shared Chrono_core build configured with -DCH_ENABLE_HDF5=ON. PYTHON
# (default python3) must import h5py and numpy; it writes the three h5py files of
# rust/tests/hdf5-h5py-*.h5 into OUT (libver earliest, v108 and v110). Then the real
# ChUtilsHDF5 functions read those files and the BEMIO sphere.
# Headerless OUT/cpp.csv: file (0 sphere_5.0, 1 earliest, 2 v108, 3 v110), case,
# status (1 read, 0 exception), rows, columns, then the values in row-major order.
# Only inputs with defined C++ behaviour are read: the rank-0 and rank-1 reads of
# ReadVector and ReadMatrix overflow their buffers and are covered analytically.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
python=${3:-python3}
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hdf5-utils.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

"$python" - "$out" <<'PY'
import sys
import h5py
import numpy as np

for lib in ["earliest", "v108", "v110"]:
    bounds = (lib, "v108" if lib == "earliest" else lib)
    with h5py.File(f"{sys.argv[1]}/hdf5-h5py-{lib}.h5", "w", libver=bounds) as f:
        a = np.arange(60, dtype="<f8").reshape(3, 4, 5) * 0.5 - 7
        n = f.create_group("num")
        n["f64le"] = a
        n["f64be"] = a.astype(">f8")
        n["f32be"] = a.astype(">f4")
        n["i16be"] = np.arange(-6, 6, dtype=">i2")
        n["u64le"] = np.array([0, 1, 2**63 + 5], dtype="<u8")
        n["i8"] = np.array([-128, 127, 0], dtype="i1")
        n["scalar"] = 3.25
        c = f.create_group("chunk")
        c.create_dataset("gz_shuf", data=a, chunks=(2, 3, 2), compression="gzip", shuffle=True)
        c.create_dataset("plain", data=a, chunks=(2, 2, 5))
        c.create_dataset("single", data=a, chunks=(3, 4, 5), compression="gzip")
        c.create_dataset("gz_only", data=np.arange(1000, dtype="<i4"), chunks=(64,), compression="gzip", compression_opts=9)
        m = f.create_group("mat")
        m["m23be"] = (np.arange(6, dtype=">f4").reshape(2, 3) - 2.5) / 4
        m["m32i"] = np.array([[-3, 7], [2**31 - 1, -2**31], [0, 5]], dtype="<i4")
        m["one"] = np.array([[9.8125]], dtype="<f8")
        m["one_f32"] = np.array([[0.1]], dtype="<f4")
        m["pair"] = np.array([[1.5, 2.5]], dtype="<f8")
        t = f.create_group("text")
        t["fixstr"] = np.array([b"ab", b"cdef", b""], dtype="S5")
        t.create_dataset("vstr", data=["hello", "", "wörld"], dtype=h5py.string_dtype())
        dt = np.dtype([("id", "<i4"), ("x", "<f8"), ("name", "S3"), ("y", ">f4")])
        t["comp"] = np.array([(1, 1.5, b"a", 2.5), (-2, -0.25, b"bc", 1e10)], dtype=dt)
        n.attrs["units"] = "m/s"
        n.attrs["fixed"] = np.bytes_(b"fix")
        n.attrs["vec"] = np.array([1, 2, 3], dtype=">i4")
        n["f64le"].attrs["note"] = "x"
        for i in range(8):
            f.create_group(f"many/g{i:02d}")
        for i in range(20):
            f.create_dataset(f"dense/d{i:02d}", data=[float(i)])
PY

cat > "$tmp/utils.cpp" <<'CPP'
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "chrono/input_output/ChUtilsHDF5.h"

using namespace chrono;

static void row(int file, int id, const std::function<ChMatrixDynamic<>()>& read) {
    H5::Exception::dontPrint();
    try {
        ChMatrixDynamic<> m = read();
        std::printf("%d,%d,1,%ld,%ld", file, id, (long)m.rows(), (long)m.cols());
        for (Eigen::Index i = 0; i < m.rows(); i++)
            for (Eigen::Index j = 0; j < m.cols(); j++)
                std::printf(",%.17g", m(i, j));
        std::printf("\n");
    } catch (...) {
        std::printf("%d,%d,0,0,0\n", file, id);
    }
}

int main(int argc, char** argv) {
    for (int k = 1; k < argc; k++) {
        H5::H5File f(argv[k], H5F_ACC_RDONLY);
        int file = k - 1;
        auto d = [&](const char* name) {
            return [&f, name] {
                ChMatrixDynamic<> m(1, 1);
                m(0, 0) = ReadDouble(f, name);
                return m;
            };
        };
        auto v = [&](const char* name) {
            return [&f, name] {
                ChVectorDynamic<> x = ReadVector(f, name);
                ChMatrixDynamic<> m = x;
                return m;
            };
        };
        auto m = [&](const char* name) { return [&f, name] { return ReadMatrix(f, name); }; };
        if (file == 0) {
            row(file, 0, d("simulation_parameters/rho"));
            row(file, 1, d("simulation_parameters/g"));
            row(file, 2, d("body1/properties/disp_vol"));
            row(file, 3, v("body1/properties/cg"));
            row(file, 4, m("body1/hydro_coeffs/linear_restoring_stiffness"));
            row(file, 5, m("body1/hydro_coeffs/added_mass/inf_freq"));
            row(file, 6, m("simulation_parameters/w"));
            row(file, 7, v("simulation_parameters/missing"));
        } else {
            row(file, 0, d("mat/one"));
            row(file, 1, d("mat/one_f32"));
            row(file, 2, d("num/scalar"));
            row(file, 3, d("num/f64be"));
            row(file, 4, d("chunk/gz_only"));
            row(file, 5, m("mat/m23be"));
            row(file, 6, m("mat/m32i"));
            row(file, 7, v("mat/m32i"));
            row(file, 8, m("mat/pair"));
            row(file, 9, v("mat/missing"));
        }
    }
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" $(pkg-config --cflags hdf5) \
    "$tmp/utils.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o "$tmp/utils"
"$tmp/utils" "$root/data/fsi-tdpf/sphere_5.0/sphere.h5" \
    "$out"/hdf5-h5py-{earliest,v108,v110}.h5 > "$out/cpp.csv"
