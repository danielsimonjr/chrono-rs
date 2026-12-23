#!/usr/bin/env bash
# Usage: bash src/tests/rust/ros-message.sh BUILD OUT
# chrono_ros messages without ROS: core::Schema, core::MessageBuilder, core::MessageReader,
# ChROSMessage and ChROSMessageView, compiled from their sources with the C++ compiler of the
# Chrono build (they need the standard library only). ChROSMessage and ChROSMessageView have
# private constructors, which ChROSPublisher and ChROSBridge call; the probe opens them.
#
# ros-message.csv, no header, first column the kind. Text columns hold commas as tabs and
# line breaks as "|".
#   schema: case, the types as "Name;field kind array_kind array_size nested;..." joined with
#           "/", the root, then the blob in hexadecimal or the exception text
#   text: case, Schema::ToString
#   blob: case, a schema blob in hexadecimal, then "ok", "changed" when
#         EncodeBlob gives other bytes (a padding byte that was not 0), or the exception text
#   lookup: call, argument, result
#   build: case, the schema case, the calls joined with ";", the serialized message in
#          hexadecimal, or the exception text of the serialization
#   fail: case, the index of a call that throws, the exception text; the next calls go on
#   read: case, the schema case, the message in hexadecimal, the calls joined with ";"
#   got: case, the index of a getter call, its value or the exception text
# Calls are words separated by spaces. "nested", "append" and "message" go into a nested
# message and "up" leaves it. Doubles have 17 significant digits; blobs are hexadecimal.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ros-message.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>
#define private public
#include "chrono_ros/ChROSMessage.h"
#undef private
using namespace chrono::ros;
using namespace chrono::ros::core;
using Bytes = std::vector<uint8_t>;

static std::string hex(const uint8_t* p, size_t n) {
    std::string s;
    char b[3];
    for (size_t i = 0; i < n; ++i) {
        std::snprintf(b, sizeof b, "%02x", p[i]);
        s += b;
    }
    return s;
}
static std::string hex(const Bytes& b) {
    return hex(b.data(), b.size());
}
static Bytes unhex(const std::string& s) {
    Bytes b;
    for (size_t i = 0; i + 1 < s.size(); i += 2)
        b.push_back(static_cast<uint8_t>(std::stoul(s.substr(i, 2), nullptr, 16)));
    return b;
}
static std::string text(std::string s) {
    for (char& c : s)
        c = c == ',' ? '\t' : c == '\n' ? '|' : c;
    return s;
}
static std::string number(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}
static std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    std::string item;
    std::istringstream in(s);
    while (std::getline(in, item, sep))
        out.push_back(item);
    if (s.empty() || s.back() == sep)
        out.push_back("");
    return out;
}
static std::string join(const std::vector<std::string>& v) {
    std::string s;
    for (size_t i = 0; i < v.size(); ++i)
        s += (i ? "/" : "") + v[i];
    return s;
}

static std::map<std::string, std::shared_ptr<const Schema>> schemas;

static std::shared_ptr<Schema> make(const std::string& types, int root) {
    auto s = std::make_shared<Schema>();
    if (!types.empty())
        for (const auto& t : split(types, '/')) {
            auto parts = split(t, ';');
            const int32_t index = s->AddType(parts[0]);
            for (size_t i = 1; i < parts.size(); ++i) {
                auto w = split(parts[i], ' ');
                FieldRecord f;
                f.name = w[0];
                f.kind = static_cast<FieldKind>(std::stoi(w[1]));
                f.array_kind = static_cast<ArrayKind>(std::stoi(w[2]));
                f.array_size = static_cast<uint32_t>(std::stoul(w[3]));
                f.nested_type = std::stoi(w[4]);
                s->AddField(index, f);
            }
        }
    s->Finalize(root);
    return s;
}

static void blob(const std::string& name, const Bytes& b) {
    std::string got = "ok";
    try {
        const Bytes again = Schema::DecodeBlob(b.data(), b.size())->EncodeBlob();
        if (again != b)
            got = "changed";
    } catch (const std::exception& e) {
        got = text(e.what());
    }
    std::printf("blob,%s,%s,%s\n", name.c_str(), hex(b).c_str(), got.c_str());
}

static Bytes schema(const std::string& name, const std::string& types, int root) {
    Bytes b;
    std::string got;
    try {
        auto s = make(types, root);
        b = s->EncodeBlob();
        got = hex(b);
        schemas[name] = s;
    } catch (const std::exception& e) {
        got = text(e.what());
    }
    std::printf("schema,%s,%s,%d,%s\n", name.c_str(), types.c_str(), root, got.c_str());
    if (!b.empty())
        std::printf("text,%s,%s\n", name.c_str(), text(schemas[name]->ToString()).c_str());
    return b;
}

static void set(std::vector<ChROSMessage>& at, const std::vector<std::string>& w) {
    ChROSMessage& m = at.back();
    const std::string& c = w[0];
    const std::string p = w.size() > 1 ? w[1] : "";
    const std::string v = w.size() > 2 ? w[2] : "";
    if (c == "bool")
        m.SetBool(p, v == "1");
    else if (c == "int")
        m.SetInt(p, std::stoll(v));
    else if (c == "uint")
        m.SetUInt(p, std::stoull(v));
    else if (c == "double")
        m.SetDouble(p, std::strtod(v.c_str(), nullptr));
    else if (c == "string")
        m.SetString(p, v);
    else if (c == "strings")
        m.SetStringArray(p, v == "-" ? std::vector<std::string>{} : split(v, '/'));
    else if (c == "blob") {
        // SetBlob keeps the pointer until the serialization.
        static std::vector<std::unique_ptr<Bytes>> alive;
        alive.push_back(std::make_unique<Bytes>(unhex(w.size() > 3 ? w[3] : "")));
        m.SetBlob(p, alive.back()->data(), std::stoull(v));
    } else if (c == "blobcopy") {
        const Bytes b = unhex(w.size() > 3 ? w[3] : "");
        m.SetBlobCopy(p, b.data(), std::stoull(v));
    } else if (c == "bytes") {
        const Bytes b = unhex(v);
        m.SetBlobBytes(p, b.data(), b.size());
    } else if (c == "time")
        m.SetTime(p, std::strtod(v.c_str(), nullptr));
    else if (c == "clear")
        m.Clear();
    else if (c == "nested")
        at.push_back(m.Nested(p));
    else if (c == "append")
        at.push_back(m.AppendMessage(p));
    else if (c == "up")
        at.pop_back();
    else
        throw std::logic_error("unknown call " + c);
}

static Bytes message(const std::string& name, const std::string& type, const std::string& calls) {
    std::vector<ChROSMessage> at{ChROSMessage(std::make_shared<MessageBuilder>(schemas.at(type)))};
    std::vector<std::string> failures;
    const auto list = split(calls, ';');
    for (size_t i = 0; i < list.size(); ++i) {
        try {
            if (!list[i].empty())
                set(at, split(list[i], ' '));
        } catch (const std::runtime_error& e) {
            failures.push_back(std::to_string(i) + "," + text(e.what()));
        }
    }
    Bytes b;
    std::string got;
    try {
        at.front().m_root->SerializeTo(b);
        got = hex(b);
    } catch (const std::exception& e) {
        b.clear();
        got = text(e.what());
    }
    std::printf("build,%s,%s,%s,%s\n", name.c_str(), type.c_str(), calls.c_str(), got.c_str());
    for (const auto& f : failures)
        std::printf("fail,%s,%s\n", name.c_str(), f.c_str());
    if (at.front().DescribeType() != schemas.at(type)->ToString())
        throw std::logic_error("DescribeType");
    return b;
}

static std::string get(std::vector<ChROSMessageView>& at, const std::vector<std::string>& w) {
    const ChROSMessageView& m = at.back();
    const std::string& c = w[0];
    const std::string p = w.size() > 1 ? w[1] : "";
    if (c == "bool")
        return m.GetBool(p) ? "1" : "0";
    if (c == "int")
        return std::to_string(m.GetInt(p));
    if (c == "uint")
        return std::to_string(m.GetUInt(p));
    if (c == "double")
        return number(m.GetDouble(p));
    if (c == "string")
        return m.GetString(p);
    if (c == "strings")
        return join(m.GetStringArray(p));
    if (c == "blob") {
        const BlobView v = m.GetBlob(p);
        const Bytes copy = m.CopyBlob(p);
        if (copy.size() != v.SizeBytes())
            throw std::logic_error("CopyBlob");
        return std::to_string(v.count) + " " + std::to_string(v.element_size) + " " + hex(copy);
    }
    if (c == "count")
        return std::to_string(m.GetCount(p));
    if (c == "time")
        return number(m.GetTimeSec(p));
    if (c == "message") {
        at.push_back(m.GetMessage(p, w.size() > 2 ? std::stoull(w[2]) : 0));
        return "in";
    }
    if (c == "up") {
        at.pop_back();
        return "out";
    }
    throw std::logic_error("unknown call " + c);
}

static void read(const std::string& name, const std::string& type, const Bytes& b, const std::string& calls) {
    std::printf("read,%s,%s,%s,%s\n", name.c_str(), type.c_str(), hex(b).c_str(), calls.c_str());
    std::vector<ChROSMessageView> at{ChROSMessageView(schemas.at(type), std::make_shared<const Bytes>(b))};
    if (at.front().DescribeType() != schemas.at(type)->ToString())
        throw std::logic_error("DescribeType");
    const auto list = split(calls, ';');
    for (size_t i = 0; i < list.size(); ++i) {
        std::string got;
        try {
            got = get(at, split(list[i], ' '));
        } catch (const std::runtime_error& e) {
            got = e.what();
        }
        std::printf("got,%s,%zu,%s\n", name.c_str(), i, text(got).c_str());
    }
}

template <class F>
static void lookup(const char* call, const std::string& argument, F f) {
    std::string got;
    try {
        got = f();
    } catch (const std::exception& e) {
        got = e.what();
    }
    std::printf("lookup,%s,%s,%s\n", call, argument.c_str(), text(got).c_str());
}

int main() {
    // Every kind as a scalar, a fixed array of 2, a sequence bounded by 3 and a sequence.
    std::string all = "All";
    const char* kinds[] = {"bool", "octet", "char", "int8", "uint8", "int16", "uint16",
                           "int32", "uint32", "int64", "uint64", "float32", "float64", "string"};
    for (int k = 1; k <= 14; ++k) {
        const std::string n = kinds[k - 1], c = std::to_string(k);
        all += ";" + n + " " + c + " 0 0 -1;" + n + "_a " + c + " 1 2 -1;" + n + "_b " + c + " 2 3 -1;" + n + "_s " + c + " 3 0 -1";
    }
    all += ";sub 16 0 0 1;sub_a 16 1 2 1;sub_b 16 2 2 1;sub_s 16 3 0 1;stamp 16 0 0 2;last 5 0 0 -1";
    const std::string sub = "Sub;flag 1 0 0 -1;x 13 0 0 -1;deep 16 0 0 3;name 14 0 0 -1";
    const std::string time = "Time;sec 8 0 0 -1;nanosec 9 0 0 -1";
    const std::string deep = "Deep;v 7 0 0 -1;w 13 1 3 -1;many 16 3 0 2";
    const Bytes all_blob = schema("all", all + "/" + sub + "/" + time + "/" + deep, 0);
    const Bytes small = schema("time", time, 0);
    schema("root-last", time + "/Header;stamp 16 0 0 0;frame_id 14 0 0 -1", 1);
    schema("empty-type", "Empty", 0);
    schema("wide", "Wide;before 5 0 0 -1;text 15 0 0 -1;after 5 0 0 -1;texts 15 3 0 -1", 0);
    schema("bound-0", "Zero;none 5 2 0 -1;text 14 2 0 -1;msgs 16 2 0 1/" + time, 0);
    // Errors of the construction, in the order of the checks.
    schema("no-type", "", 0);
    schema("no-name", ";x 5 0 0 -1", 0);
    schema("duplicate", "A;x 5 0 0 -1/A;x 5 0 0 -1", 0);
    schema("root-high", time, 1);
    schema("root-low", time, -1);
    schema("no-field-name", "A; 5 0 0 -1", 0);
    schema("nested-high", "A;x 16 0 0 1", 0);
    schema("nested-low", "A;x 16 0 0 -1", 0);
    schema("nested-plain", "A;x 5 0 0 0", 0);
    schema("array-0", "A;x 5 1 0 -1", 0);
    schema("single-size", "A;x 5 0 4 -1", 0);
    schema("sequence-size", "A;x 5 3 4 -1", 0);
    schema("two-errors", "A;ok 5 0 0 -1;x 5 0 4 -1/B;y 16 1 0 9", 0);
    // Blobs: the whole one, every truncation, one byte more, and each byte of a small one changed.
    blob("whole", all_blob);
    for (size_t n = 0; n < small.size(); ++n)
        blob("cut", Bytes(small.begin(), small.begin() + n));
    Bytes more = small;
    more.push_back(0);
    blob("more", more);
    for (size_t i = 0; i < small.size(); ++i)
        for (uint8_t v : {uint8_t(0), uint8_t(17), uint8_t(4)}) {
            Bytes b = small;
            // A count far above the data makes C++ read until the data ends: same error.
            b[i] = v;
            // Text bytes stay ASCII without NUL: the NUL inside a string is a documented difference.
            if (v == 0 && i >= 16 && b[i] != small[i] && small[i] >= 'A')
                continue;
            blob("changed", b);
        }

    const Schema& s = *schemas.at("all");
    lookup("FindType", "Deep", [&] { return std::to_string(s.FindType("Deep")); });
    lookup("FindType", "None", [&] { return std::to_string(s.FindType("None")); });
    lookup("TypeCount", "", [&] { return std::to_string(s.TypeCount()); });
    lookup("RootIndex", "", [&] { return std::to_string(schemas.at("root-last")->RootIndex()); });
    lookup("Root", "", [&] { return schemas.at("root-last")->Root().name; });
    lookup("At", "2", [&] { return s.At(2).name; });
    lookup("At", "4", [&] { return s.At(4).name; });
    lookup("EncodeBlob", "unfinalized", [&] { return hex(Schema().EncodeBlob()); });
    lookup("MessageBuilder", "unfinalized", [&] {
        MessageBuilder m(std::make_shared<Schema>());
        return std::string("ok");
    });
    lookup("MessageReader", "unfinalized", [&] {
        MessageReader m(std::make_shared<Schema>(), nullptr, 0);
        return std::string("ok");
    });
    for (int k = 1; k <= 17; ++k)
        lookup("FieldKindName", std::to_string(k), [&] { return std::string(FieldKindName(static_cast<FieldKind>(k))); });
    for (int k = 1; k <= 16; ++k) {
        lookup("IsPrimitive", std::to_string(k), [&] { return std::to_string(IsPrimitive(static_cast<FieldKind>(k))); });
        lookup("PrimitiveSize", std::to_string(k), [&] { return std::to_string(PrimitiveSize(static_cast<FieldKind>(k))); });
    }

    // Messages.
    const Bytes empty = message("empty", "all", "");
    std::string full =
        "bool bool 1;int octet 255;uint char 200;int int8 -128;int uint8 7;int int16 -32768;uint uint16 65535;"
        "int int32 -2147483648;uint uint32 4294967295;int int64 -9223372036854775808;uint uint64 18446744073709551615;"
        "double float32 0.1;double float64 -0.33333333333333331;string string hello;";
    const int sizes[] = {1, 1, 1, 1, 1, 2, 2, 4, 4, 8, 8, 4, 8};
    for (int k = 0; k < 13; ++k) {
        std::string one;
        for (int i = 0; i < 3 * sizes[k]; ++i) {
            char b[3];
            std::snprintf(b, sizeof b, "%02x", k == 0 ? i % 2 : 16 * k % 64 + i + 1);
            one += b;
        }
        const std::string n = kinds[k];
        full += "blob " + n + "_a 2 " + one.substr(0, 4 * sizes[k]) + ";blobcopy " + n + "_b 3 " + one + ";bytes " + n + "_s " +
                one.substr(0, 2 * sizes[k]) + ";";
    }
    full += "strings string_a left/right;strings string_b a//ccc;strings string_s one;"
            "bool sub.flag 1;double sub.x 2.5;int sub.deep.v 65535;string sub.name nested;"
            "append sub_a;string name first;up;"
            "append sub_b;bool flag 1;append deep.many;int sec -5;uint nanosec 5;up;append deep.many;up;up;"
            "append sub_s;up;append sub_s;blob deep.w 3 000000000000f03f000000000000004000000000000008c0;up;append sub_s;double x -1;up;"
            "time stamp 12.345678901;int last 9";
    const Bytes whole = message("full", "all", full);
    // Numbers: integers into float fields, every limit and one past it.
    message("numbers", "all",
            "int float32 16777217;uint float64 9007199254740993;double float32 1e300;double float64 nan;int bool 1;"
            "int int8 -129;int int8 127;int int8 128;int int16 32768;int int16 32767;int int32 2147483648;int int32 2147483647;"
            "uint int64 9223372036854775807;uint int64 9223372036854775808;int uint8 256;int uint8 -1;int octet 256;uint char 256;"
            "uint uint16 65536;int uint32 4294967296;int uint64 -1;uint float64 9223372036854775808;uint string 1;"
            "uint string 9223372036854775808;uint uint64_a 9223372036854775808;int sub 1;double int32 1.5;double float64_a 1;"
            "double sub 1;bool int8 1;bool bool_s 1;bool sub 1");
    message("paths", "all",
            "int nothing 1;int  1;int sub. 1;int .sub 1;int sub..x 1;int sub.none 1;int stamp.sec.x 1;int sub_s.x 1;int sub_a.x 1;"
            "int sub_b.x 1;int int32_s.x 1;int sub.deep.many.sec 1;string sub.name kept;string int8 a;string string_s a;string sub a");
    message("arrays", "all",
            "blob uint8_a 1 01;blob uint8_a 3 010203;blob uint8_b 4 01020304;blob uint8_s 0;blob string_s 1 01;blob uint8 1 01;"
            "blob sub_s 1 01;blobcopy int16_a 2 01020304;bytes int16_a 0102;bytes int16_s 010203;bytes float64_s 01020304;bytes uint8 01;"
            "bytes string_s 01;strings string_a one;strings string_a one/two/three;strings string_b a/b/c/d;strings string_b a/b/c;"
            "strings string_s -;strings string one;strings int8_s one;strings sub_s one");
    message("nested", "all",
            "nested sub_s;nested int8;nested sub;double x 4;nested deep;int v 3;up;up;append sub;append int8_s;append string_s;append sub_a;up;"
            "append sub_a;string name second;up;append sub_a;append sub_b;up;append sub_b;up;append sub_b");
    message("time", "all", "time stamp -1;time stamp nan;time stamp inf;time stamp 4294967296;time int8 1;time sub 1;time sub_s 1");
    message("time-carry", "all", "time stamp 3.9999999999");
    message("time-range", "all", "time stamp 2147483647.5;int stamp.nanosec 4000000000");
    message("clear", "all", "int int8 3;nested sub;double x 4;clear;up;string sub.name after;nested sub;bool flag 1;up");
    message("clear-all", "all", "int int8 3;string sub.name before;clear");
    message("wide", "wide", "int before 1;string text a;int text 1;bytes texts 01;strings texts a;double text 1;bool text 1;blob texts 1 01;int after 2");
    message("bound-0", "bound-0", "blob none 0;blob none 1 01;strings text -;strings text a;append msgs");
    message("empty-type", "empty-type", "int x 1");
    message("header", "root-last", "time stamp 1.5;string frame_id base_link");

    // Reads.
    std::string gets;
    for (int k = 0; k < 14; ++k) {
        const std::string n = kinds[k];
        for (const char* c : {"bool ", "int ", "uint ", "double ", "string "})
            gets += c + n + ";";
        for (const char* c : {"blob ", "strings ", "count "})
            for (const char* t : {"_a", "_b", "_s"})
                gets += c + n + t + ";";
        gets += "count " + n + ";blob " + n + ";int " + n + "_s;double " + n + "_a;bool " + n + "_b;string " + n + "_s;";
    }
    gets += "count sub_a;count sub_b;count sub_s;count sub;time stamp;time sub;time sub_s;bool sub;double sub.x;int sub.deep.v;"
            "string sub.name;string sub_s.name;int int32_s.x;int int32.x;int none;int sub.none;int sub..x;"
            "message sub;double x;double sub.x;message deep;int v;blob w;count many;up;up;"
            "message sub_a 1;string name;up;message sub_a 0;string name;up;message sub_a 2;"
            "message sub_b 0;message deep.many 0;int sec;uint sec;uint nanosec;up;time deep.many;message deep.many 1;int sec;up;message deep.many 2;up;"
            "message sub_s 2;double x;up;message sub_s 1;blob deep.w;count deep.many;up;message sub_s 3;message sub 1;message int8;message int8_s;int last";
    read("full", "all", whole, gets);
    read("empty", "all", empty,
         "count uint8_s;blob uint8_s;blob float64_a;strings string_s;strings string_a;string string;message sub_s 0;message sub_a 1;count deep.many;"
         "count sub.deep.many;time stamp;int last");
    // The time message cut at every length, and a bad encapsulation.
    const Bytes header = message("header-2", "root-last", "time stamp 1.5;string frame_id ab");
    for (size_t n = 0; n <= header.size(); ++n)
        read("cut-" + std::to_string(n), "root-last", Bytes(header.begin(), header.begin() + n),
             "int stamp.sec;uint stamp.nanosec;string frame_id;time stamp;message stamp;int sec;double nanosec");
    Bytes bad = header;
    bad[1] = 0;
    read("big-endian", "root-last", bad, "int stamp.sec;message stamp;int none");
    Bytes open = header;
    open.back() = 'x';
    read("no-nul", "root-last", open, "string frame_id");
    const Bytes wide{0, 1, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 8};
    read("wide", "wide", wide, "int before;int after;string text;strings texts;blob text;count text;int text");
    // A count above the bound is read as it is; a count above the data is an error.
    const Bytes over{0, 1, 0, 0, 2, 0, 0, 0, 5, 6, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 97, 0, 0, 0, 1, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0};
    read("over-bound", "bound-0", over, "blob none;strings text;count msgs;message msgs 0;int sec;up;message msgs 1");
    const Bytes far{0, 1, 0, 0, 255, 0, 0, 0, 5, 6, 0, 0};
    read("over-data", "bound-0", far, "count none;blob none;strings text;count msgs");
    read("empty-type", "empty-type", Bytes{0, 1, 0, 0}, "int x");
    return 0;
}
CPP

"$compiler" -std=c++17 -O1 -I"$root/src" -I"$build" "$tmp/probe.cpp" "$root"/src/chrono_ros/ChROSMessage.cpp \
    "$root"/src/chrono_ros/core/{ChROSCdr,ChROSSchema,ChROSMessageCodec}.cpp -o "$tmp/probe"
"$tmp/probe" > "$out/ros-message.csv"
