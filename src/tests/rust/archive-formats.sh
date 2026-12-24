#!/usr/bin/env bash
# Usage: bash archive-formats.sh xml|binary BUILD OUT [chrono_rs.wasm | DIRECTORY]
# One ChArchiveOutXML or ChArchiveOutBinary stream per named value, for the same 12 values
# as archive-math.sh. The CSV equals archive-math.csv. Columns are example ID, kind,
# pose XYZ WXYZ and its first and second derivatives, parent velocity and
# acceleration (angular), then local angular velocity and acceleration.
set -euo pipefail
format=${1:?xml or binary}
shift
case $format in xml) ext=xml ;; binary) ext=bin ;; *) echo "format must be xml or binary" >&2; exit 1 ;; esac
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-formats.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<CPP
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include "chrono/core/ChFrameMoving.h"
#include "chrono/core/ChVector2.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveXML.h"

using namespace chrono;
std::string dir;
bool generate;
const std::string format = "$format";
const std::string extension = "$ext";

template <class T>
T RoundTrip(int i, const char* name, T value) {
    const auto path = dir + "/archive-" + format + "-" + std::to_string(i) + "." + extension;
    if (generate) {
        std::ofstream out(path, std::ios::binary);
        out.exceptions(std::ios::failbit | std::ios::badbit);
        if (format == "xml") {
            ChArchiveOutXML archive(out);
            archive << CHNVP(value, name);
        } else {
            ChArchiveOutBinary archive(out);
            archive << CHNVP(value, name);
        }
    }
    T restored;
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("missing archive");
    if (format == "xml") {
        ChArchiveInXML archive(in);
        archive >> CHNVP(restored, name);
    } else {
        ChArchiveInBinary archive(in);
        archive >> CHNVP(restored, name);
    }
    return restored;
}

void Print(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
void Print(ChQuaterniond q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

void Trace(int i, int kind, const ChFrameMoving<>& f) {
    std::cout << i << ',' << kind;
    Print(f.GetPos());
    Print(f.GetRot());
    Print(f.GetPosDt());
    Print(f.GetRotDt());
    Print(f.GetPosDt2());
    Print(f.GetRotDt2());
    Print(f.GetAngVelParent());
    Print(f.GetAngAccParent());
    Print(f.GetAngVelLocal());
    Print(f.GetAngAccLocal());
    std::cout << '\n';
}

int main(int argc, char** argv) {
    if (argc != 2 && argc != 3) return 1;
    dir = argv[1];
    generate = argc == 3;
    std::cout << std::setprecision(17);
    // Two raw values in demo_CH_archive.cpp, plus a zero derivative.
    Trace(0, 0, ChFrameMoving<>(RoundTrip(0, "m_vect", ChVector3d(.5, .6, .7))));
    for (int i : {1, 2}) {
        auto q = i == 1 ? ChQuaterniond(.1, .2, .3, .4) : ChQuaterniond(0, 0, 0, 0);
        // A bare quaternion is not a rotation. Print it directly.
        std::cout << i << ",1,0,0,0";
        Print(RoundTrip(i, i == 1 ? "m_quat" : "derivative", q));
        for (int j = 0; j < 26; ++j) std::cout << ",0";
        std::cout << '\n';
    }
    const ChVector3d p(-1.25, 2., .75);
    const ChQuaterniond q(-.5, .5, -.5, -.5);
    Trace(3, 2, ChFrameMoving<>(RoundTrip(3, "tool_frame", ChFrame<>(p, q))));
    for (int i : {4, 5, 6, 7, 8}) {
        ChFrameMoving<> f(p, i == 5 ? -q : q);
        if (i == 6) f = ChFrameMoving<>();
        if (i == 7) f.SetRot(ChQuaterniond(0, 0, -1, 0));
        if (i == 8) f.SetRot(ChQuaterniond(1, -3, 2, -4).GetNormalized());
        if (i != 6) {
            f.SetPosDt({.5, 1., -.375});
            f.SetPosDt2({-1., -.875, 4.});
            if (i == 7) {
                f.SetAngVelLocal({0, 0, 12.});
                f.SetAngAccLocal(VNULL);
            } else {
                f.SetAngVelParent({-.25, 4., -3.});
                f.SetAngAccParent({1.25, -.125, .5});
            }
        }
        Trace(i, 3, RoundTrip(i, "motion", f));
    }
    const auto planar = RoundTrip(9, "planar", ChVector2d(-1.25, 0.03125));
    std::cout << "9,4," << planar.x() << ',' << planar.y();
    for (int j = 0; j < 31; ++j) std::cout << ",0";
    std::cout << '\n';
    for (int i : {10, 11}) {
        auto raw = i == 10 ? CSYSNULL : ChCoordsys<>(p, ChQuaterniond(1., 2., 3., -4.));
        if (i == 11) raw.Force2D();
        const auto loaded = RoundTrip(i, "coords", raw);
        std::cout << i << ",5";
        Print(loaded.pos);
        Print(loaded.rot);
        for (int j = 0; j < 26; ++j) std::cout << ",0";
        std::cout << '\n';
    }
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" generate > "$out/cpp.csv"
awk -F, 'NF != 35 || tolower($0) ~ /nan|inf/ { exit 1 } END { if (NR != 12) exit 1 }' "$out/cpp.csv"
if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/archive_$format.mjs" "$3" "$out" "$rewritten"
    fi
    "$tmp/reference" "$rewritten" > "$out/reloaded.csv"
    cmp "$out/cpp.csv" "$out/reloaded.csv"
fi
