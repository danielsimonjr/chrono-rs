#!/usr/bin/env bash
# Usage: bash src/tests/rust/ros-cdr.sh BUILD OUT
# core::CdrWriter and core::CdrReader (chrono_ros/core/ChROSCdr.h), compiled from their
# sources with the C++ compiler of the Chrono build (they need the standard library only):
# a stream with every scalar type, a string, raw bytes, a blob and explicit alignment,
# with and without the encapsulation header; the values read back; Position, Remaining,
# Skip and BytesWritten; and the errors of every truncated stream, a wrong encapsulation,
# a string without its NUL and an empty string.
#
# Headerless ros-cdr.csv, first column the kind:
#   write: case, BytesWritten and the stream in hexadecimal
#   read: case, field index, type and the value read (17 significant digits, strings and
#         blobs in hexadecimal), then position and remaining after it
#   error: case, the length of the stream read and the exception text, or "ok"
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ros-cdr.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <cstdio>
#include <string>
#include <vector>
#include "chrono_ros/core/ChROSCdr.h"
using namespace chrono::ros::core;

static std::string hex(const uint8_t* p, size_t n) {
    std::string s;
    char b[3];
    for (size_t i = 0; i < n; ++i) {
        std::snprintf(b, sizeof b, "%02x", p[i]);
        s += b;
    }
    return s;
}

static void write_all(std::vector<uint8_t>& out, bool enc) {
    CdrWriter w(out, enc);
    w.WriteBool(true);
    w.WriteInt16(-2);
    w.WriteUInt8(200);
    w.WriteUInt64(18446744073709551615ull);
    w.WriteInt8(-7);
    w.WriteUInt16(65535);
    w.WriteInt32(-123456789);
    w.WriteUInt32(4000000000u);
    w.WriteInt64(-9223372036854775807ll - 1);
    w.WriteFloat32(0.1f);
    w.WriteFloat64(-1.0 / 3);
    w.WriteString("hi");
    const uint8_t raw[3] = {9, 8, 7};
    w.WriteBytes(raw, 3);
    w.WriteBlob(raw, 2);
    w.Align(8);
    w.WriteString("");
    w.WriteBool(false);
    std::printf("write,%s,%zu,%s\n", enc ? "all" : "bare", w.BytesWritten(), hex(out.data(), out.size()).c_str());
}

static void read_all(const std::vector<uint8_t>& in, bool enc, const char* name, bool print = true) {
    CdrReader r(in.data(), in.size(), enc);
    int k = 0;
    auto row = [&](const char* type, const std::string& v) {
        if (print)
            std::printf("read,%s,%d,%s,%s,%zu,%zu\n", name, k++, type, v.c_str(), r.Position(), r.Remaining());
    };
    char b[64];
    row("bool", std::to_string(r.ReadBool()));
    row("i16", std::to_string(r.ReadInt16()));
    row("u8", std::to_string(r.ReadUInt8()));
    row("u64", std::to_string(r.ReadUInt64()));
    row("i8", std::to_string(r.ReadInt8()));
    row("u16", std::to_string(r.ReadUInt16()));
    row("i32", std::to_string(r.ReadInt32()));
    row("u32", std::to_string(r.ReadUInt32()));
    row("i64", std::to_string(r.ReadInt64()));
    std::snprintf(b, sizeof b, "%.9g", r.ReadFloat32());
    row("f32", b);
    std::snprintf(b, sizeof b, "%.17g", r.ReadFloat64());
    row("f64", b);
    std::string s = r.ReadString();
    row("string", hex(reinterpret_cast<const uint8_t*>(s.data()), s.size()));
    uint8_t raw[3];
    r.ReadBytes(raw, 3);
    row("bytes", hex(raw, 3));
    std::vector<uint8_t> blob = r.ReadBlob();
    row("blob", hex(blob.data(), blob.size()));
    r.Align(8);
    row("align", "8");
    s = r.ReadString();
    row("string", hex(reinterpret_cast<const uint8_t*>(s.data()), s.size()));
    row("bool", std::to_string(r.ReadBool()));
}

int main() {
    std::vector<uint8_t> all, bare;
    write_all(all, true);
    write_all(bare, false);
    read_all(all, true, "all");
    read_all(bare, false, "bare");
    // A skip, then a truncated read of every length; the rows of the partial reads are
    // not printed.
    {
        CdrReader r(all.data(), all.size());
        r.Skip(3);
        std::printf("read,skip,0,skip,3,%zu,%zu\n", r.Position(), r.Remaining());
        try {
            r.Skip(all.size());
        } catch (const CdrError& e) {
            std::printf("error,skip,%zu,%s\n", all.size(), e.what());
        }
    }
    for (size_t n = 0; n < all.size(); ++n) {
        try {
            read_all(std::vector<uint8_t>(all.begin(), all.begin() + n), true, "-", false);
            std::printf("error,truncated,%zu,ok\n", n);
        } catch (const CdrError& e) {
            std::printf("error,truncated,%zu,%s\n", n, e.what());
        }
    }
    std::vector<uint8_t> wrong = all;
    wrong[1] = 0;
    try {
        CdrReader r(wrong.data(), wrong.size());
        std::printf("error,encapsulation,%zu,ok\n", wrong.size());
    } catch (const CdrError& e) {
        std::printf("error,encapsulation,%zu,%s\n", wrong.size(), e.what());
    }
    std::vector<uint8_t> nonul = {0, 1, 0, 0, 2, 0, 0, 0, 'a', 'b'};
    try {
        CdrReader r(nonul.data(), nonul.size());
        r.ReadString();
        std::printf("error,nonul,10,ok\n");
    } catch (const CdrError& e) {
        std::printf("error,nonul,10,%s\n", e.what());
    }
    return 0;
}
CPP

"$compiler" -std=c++17 -O1 -g0 -I"$root/src" "$tmp/probe.cpp" "$root/src/chrono_ros/core/ChROSCdr.cpp" -o "$tmp/probe"
"$tmp/probe" > "$out/ros-cdr.csv"
