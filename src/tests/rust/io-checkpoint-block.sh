#!/usr/bin/env bash
# Usage: bash io-checkpoint-block.sh BUILD OUT
# ChCheckpointWriter, ChCheckpointReader and the line format of ChCheckpointASCII::WriteBlock
# and ParseBlock, from the real classes. Lines of cpp.txt:
#   block NAME TEXT       the WriteBlock line of a writer
#   read NAME V1 V2 ...   values read back from the ParseBlock reader, 17 digits; bytes as hex
#   error NAME MESSAGE    the message of the exception of a failed read or parse
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/io-checkpoint-block.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/core/ChMatrix.h"
#include "chrono/physics/ChSystem.h"
// WriteBlock and ParseBlock are private members: open them to this program.
#define private public
#include "chrono/input_output/ChCheckpointASCII.h"
#undef private

using namespace chrono;

std::ofstream file;

std::string Text(const ChCheckpointWriter& w) {
    ChCheckpointASCII db(ChCheckpoint::Type::SYSTEM);
    db.WriteBlock(w);
    std::string s = db.m_csv.Stream().str();
    s.pop_back();  // the line break
    return s;
}

void Block(const std::string& name, const ChCheckpointWriter& w) {
    file << "block " << name << ' ' << Text(w) << '\n';
}

void Error(const std::string& name, const std::function<void()>& f) {
    try {
        f();
        file << "error " << name << " none\n";
    } catch (const std::exception& e) {
        file << "error " << name << ' ' << e.what() << '\n';
    }
}

std::string Hex(const std::vector<std::uint8_t>& b) {
    std::ostringstream s;
    s << 'x' << std::hex << std::setfill('0');
    for (auto c : b)
        s << std::setw(2) << int(c);
    return s.str();
}

int main(int argc, char** argv) {
    if (argc != 2)
        return 1;
    file.open(std::string(argv[1]) + "/cpp.txt");
    file << std::setprecision(17);

    ChCheckpointWriter empty;
    Block("empty", empty);

    ChCheckpointWriter inner;
    inner.Write(2.5);
    inner.WriteBytes({0xde, 0xad});

    ChCheckpointWriter w;
    w.Write(0.1);
    w.Write(-0.0);
    w.Write(1e300);
    w.Write(-1.0 / 3.0);
    w.Write(-2.5e-308);
    w.Write(42);
    w.Write(-7);
    w.Write(size_t(9007199254740993ull));
    w.Write(ChVector3d(1, -2.25, 1e-9));
    w.Write(ChQuaterniond(0.5, 0.5, -0.5, 0.5));
    w.Write(std::vector<double>{});
    w.Write(std::vector<double>{3, 0.125, -1e-300});
    ChMatrixDynamic<> m(2, 3);
    m << 1, 2, 3, 4, 5, 6;
    w.Write(m);
    w.WriteBytes({});
    w.WriteBytes({0x00, 0x0f, 0xf0, 0xff, 0x7a});
    w.Write(inner);
    w.Write(empty);
    w.WriteIndexedBlocks(4, [](size_t i, ChCheckpointWriter& b) {
        if (i == 1 || i == 3) {
            b.Write(10.0 * i);
            b.Write(ChVector3d(i, 0, -1));
        }
    });
    file << "count main " << w.GetEntries().size() << ' ' << w.IsEmpty() << ' ' << empty.IsEmpty() << '\n';
    Block("main", w);

    // Read everything back in the same order.
    auto r = ChCheckpointASCII::ParseBlock(Text(w));
    file << "read main";
    for (int i = 0; i < 5; i++) {
        double v;
        r.Read(v);
        file << ' ' << v;
    }
    int a, b;
    r.Read(a);
    r.Read(b);
    size_t big;
    r.Read(big);
    file << ' ' << a << ' ' << b << ' ' << big;
    ChVector3d v3;
    r.Read(v3);
    file << ' ' << v3.x() << ' ' << v3.y() << ' ' << v3.z();
    ChQuaterniond q;
    r.Read(q);
    file << ' ' << q.e0() << ' ' << q.e1() << ' ' << q.e2() << ' ' << q.e3();
    std::vector<double> e, f;
    r.Read(e);
    r.Read(f);
    file << ' ' << e.size() << ' ' << f.size();
    for (double x : f)
        file << ' ' << x;
    ChMatrixDynamic<> mm;
    r.Read(mm);
    file << ' ' << mm.rows() << ' ' << mm.cols();
    for (int j = 0; j < 3; j++)
        for (int i = 0; i < 2; i++)
            file << ' ' << mm(i, j);
    std::vector<std::uint8_t> bytes0, bytes1;
    r.ReadBytes(bytes0);
    r.ReadBytes(bytes1);
    file << ' ' << Hex(bytes0) << ' ' << Hex(bytes1);
    ChCheckpointReader nested, none;
    r.Read(nested);
    r.Read(none);
    double x;
    nested.Read(x);
    std::vector<std::uint8_t> nb;
    nested.ReadBytes(nb);
    file << ' ' << x << ' ' << Hex(nb) << ' ' << nested.IsAtEnd() << ' ' << none.IsAtEnd();
    r.ReadIndexedBlocks(4, [&](size_t i, ChCheckpointReader& blk) {
        double s;
        ChVector3d p;
        blk.Read(s);
        blk.Read(p);
        file << ' ' << i << ' ' << s << ' ' << p.x() << ' ' << p.y() << ' ' << p.z();
    });
    file << ' ' << r.IsAtEnd() << '\n';
    r.CheckAtEnd();

    // Failures.
    Error("number-from-bytes", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("1 xab");
        double v;
        t.Read(v);
    });
    Error("bytes-from-number", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("1 2.5");
        std::vector<std::uint8_t> bb;
        t.ReadBytes(bb);
    });
    Error("past-end", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("2 1 2");
        ChVector3d p;
        t.Read(p);
    });
    Error("nested-past-end", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("3 5 1 2");
        ChCheckpointReader n;
        t.Read(n);
    });
    Error("index-range", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("4 1 7 1 0.5");
        t.ReadIndexedBlocks(4, [](size_t, ChCheckpointReader& blk) {
            double s;
            blk.Read(s);
        });
    });
    Error("unread-in-indexed", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("5 1 2 2 0.5 0.25");
        t.ReadIndexedBlocks(4, [](size_t, ChCheckpointReader& blk) {
            double s;
            blk.Read(s);
        });
    });
    Error("unread", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("2 1 2");
        double s;
        t.Read(s);
        t.CheckAtEnd();
    });
    Error("matrix-dimensions", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("4 1 2 0.5 0.25");
        ChMatrixNM<double, 2, 2> fixed;
        t.Read(fixed);
    });
    // A vector has one column at compile time and any number of rows.
    Error("vector-dimensions", [&]() {
        auto t = ChCheckpointASCII::ParseBlock("4 1 2 0.5 0.25");
        ChVectorDynamic<> v;
        t.Read(v);
    });
    Error("number-overflow", [&]() { ChCheckpointASCII::ParseBlock("1 1e400"); });
    Error("number-underflow", [&]() { ChCheckpointASCII::ParseBlock("1 -0.1e-400"); });
    Error("truncated", [&]() { ChCheckpointASCII::ParseBlock("3 1 2"); });
    // WriteBlock writes a subnormal number that ParseBlock cannot read back: std::stod throws.
    ChCheckpointWriter tiny;
    tiny.Write(std::numeric_limits<double>::denorm_min());
    tiny.Write(-1e-310);
    Block("subnormal", tiny);
    Error("subnormal", [&]() { ChCheckpointASCII::ParseBlock(Text(tiny)); });
    return 0;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" > /dev/null 2>&1
