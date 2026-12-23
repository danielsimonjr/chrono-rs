#!/usr/bin/env bash
# Usage: bash src/tests/rust/archive-in.sh BUILD OUT
# ChArchiveIn and ChArchiveInJSON (ChArchive.h, ChArchiveJSON.h) against a shared
# Chrono_core build: a class that reads every kind of ChArchive.h value (the ten
# scalar types, an enum mapper, std::vector, a C array, std::list, std::pair,
# std::complex, std::map (unsorted and repeated keys), std::unordered_map and
# std::unordered_set (repeated keys), nested vectors,
# shared and raw pointers to shared, null, polymorphic, external, tracked and
# unregistered objects, VersionRead) is written by ChArchiveOutJSON, the document is
# changed (members removed, values of other types, IDs and class names changed) and
# read back into a default-constructed object, with the settings of ChArchiveIn
# (TryTolerateMissingTokens, SetUseVersions, SetClusterClassVersions,
# SetOnExternalConflictRebind, RebindExternalPointer). The object read is printed by
# ChArchiveOutASCII.
#
# Headerless archive-in.csv, first column the kind:
#   doc: case and the compact JSON document read, its commas written as tabs
#   set: case, tolerate, use versions, cluster versions, rebind on conflict, and the
#        external pointers as ID=label separated by ';'
#   result: case, line index and the ChArchiveOutASCII line of the object read
#   state: case, CanTolerateMissingTokens, the value TryTolerateMissingTokens
#          returned, GetTolerateMissingTokens, GetCounterExternalConflictRebind and
#          the class versions read as class=version separated by ';' (version "?" when
#          missing tokens are tolerated)
#   reject: case and the exception text
#   binary: CanTolerateMissingTokens of ChArchiveInBinary
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-in.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <algorithm>
#include <complex>
#include <cstdio>
#include <functional>
#include <list>
#include <map>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include "chrono/serialization/ChArchiveASCII.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/core/ChClassFactory.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/stringbuffer.h"
#include "chrono_thirdparty/rapidjson/writer.h"
using namespace chrono;

enum class Mode { SLOW, FAST, OFF = 5 };
struct Leaf {
    double x = 1.5;
    int n = -3;
    std::string s = "leaf";
    Leaf() {}
    Leaf(double x_, int n_, std::string s_) : x(x_), n(n_), s(s_) {}
    virtual ~Leaf() {}
    virtual void ArchiveOut(ChArchiveOut& ar) {
        ar.VersionWrite<Leaf>();
        ar << CHNVP(x);
        ar << CHNVP(n);
        ar << CHNVP(s);
    }
    virtual void ArchiveIn(ChArchiveIn& ar) {
        ar.VersionRead<Leaf>();
        ar >> CHNVP(x);
        ar >> CHNVP(n);
        ar >> CHNVP(s);
    }
};
struct LeafB : Leaf {
    int k = 77;
    LeafB() {}
    LeafB(double x_, int n_, std::string s_, int k_) : Leaf(x_, n_, s_), k(k_) {}
    void ArchiveOut(ChArchiveOut& ar) override {
        ar.VersionWrite<LeafB>();
        Leaf::ArchiveOut(ar);
        ar << CHNVP(k);
    }
    void ArchiveIn(ChArchiveIn& ar) override {
        ar.VersionRead<LeafB>();
        Leaf::ArchiveIn(ar);
        ar >> CHNVP(k);
    }
};
namespace chrono {
CH_CLASS_VERSION(Leaf, 2)
CH_FACTORY_REGISTER(Leaf)
CH_CLASS_VERSION(LeafB, 3)
CH_FACTORY_REGISTER(LeafB)
}
struct Plain {
    float f = 0.25f;
    void ArchiveOut(ChArchiveOut& ar) {
        ar.VersionWrite<Plain>();
        ar << CHNVP(f);
    }
    void ArchiveIn(ChArchiveIn& ar) {
        ar.VersionRead<Plain>();
        ar >> CHNVP(f);
    }
};

struct Root {
    bool b = false;
    int i = 0;
    double d = 0;
    float f = 0;
    char c = 'z';
    unsigned int u = 1;
    std::string s = "default";
    unsigned long ul = 2;
    unsigned long long ull = 3;
    Mode mode = Mode::SLOW;
    std::vector<double> vec{42};
    double arr[3] = {-1, -1, -1};
    std::list<int> lst{9};
    std::pair<int, double> pr{0, 0};
    std::complex<double> cx{0, 0};
    std::map<int, std::string> mp{{9, "z"}};
    std::unordered_map<int, double> um{{9, 9}};
    std::unordered_set<int> us{9};
    std::vector<std::vector<double>> grid{{9}};
    std::vector<std::shared_ptr<Leaf>> leafs;
    std::shared_ptr<Leaf> sp = std::make_shared<Leaf>(9, 9, "spdefault");
    Leaf* raw = nullptr;
    std::shared_ptr<Leaf> nul;
    std::shared_ptr<Plain> plainp;
    Leaf tracked;
    Leaf* trackref = nullptr;
    std::shared_ptr<Leaf> poly;
    std::shared_ptr<Leaf> ext;
    Plain nested;
    CH_ENUM_MAPPER_BEGIN(Mode_mapper, Mode);
    CH_ENUM_VAL(SLOW);
    CH_ENUM_VAL(FAST, "fast!");
    CH_ENUM_VAL(OFF);
    CH_ENUM_MAPPER_END(Mode_mapper);
    template <class A, class Op>
    void walk(A& ar, Op op) {
        Mode_mapper_class m1;
        op(ar, CHNVP(b));
        op(ar, CHNVP(i));
        op(ar, CHNVP(d));
        op(ar, CHNVP(f));
        op(ar, CHNVP(c));
        op(ar, CHNVP(u));
        op(ar, CHNVP(s));
        op(ar, CHNVP(ul));
        op(ar, CHNVP(ull));
        op(ar, CHNVP(m1(mode), "mode"));
        op(ar, CHNVP(vec));
        op(ar, CHNVP(arr));
        op(ar, CHNVP(lst));
        op(ar, CHNVP(pr));
        op(ar, CHNVP(cx));
        op(ar, CHNVP(mp));
        op(ar, CHNVP(um));
        op(ar, CHNVP(us));
        op(ar, CHNVP(grid));
        op(ar, CHNVP(leafs));
        op(ar, CHNVP(sp));
        op(ar, CHNVP(raw));
        op(ar, CHNVP(nul));
        op(ar, CHNVP(plainp));
        op(ar, CHNVP(tracked, "tracked", NVP_TRACK_OBJECT));
        op(ar, CHNVP(trackref));
        op(ar, CHNVP(poly));
        op(ar, CHNVP(ext));
        op(ar, CHNVP(nested));
    }
    void ArchiveOut(ChArchiveOut& ar) {
        ar.VersionWrite<Root>();
        walk(ar, [](ChArchiveOut& a, auto&& nv) { a << nv; });
    }
    void ArchiveIn(ChArchiveIn& ar) {
        ar.VersionRead<Root>();
        walk(ar, [](ChArchiveIn& a, auto&& nv) { a >> nv; });
    }
};

static std::shared_ptr<Leaf> ext_write = std::make_shared<Leaf>(7.5, 7, "extW");

static Root make() {
    Root r;
    r.b = true;
    r.i = -7;
    r.d = 0.1;
    r.f = 1.0f / 3;
    r.c = 'A';
    r.u = 4000000000u;
    r.s = "hi there";
    r.ul = 5000000000ul;
    r.ull = 12345678901234567890ull;
    r.mode = Mode::FAST;
    r.vec = {1, -2.5};
    r.arr[0] = 0.5;
    r.arr[1] = 1e-7;
    r.arr[2] = 123456789;
    r.lst = {4, 5};
    r.pr = {3, -0.75};
    r.cx = {1, -2};
    r.mp = {{1, "a"}, {2, "b"}};
    r.um = {{7, 0.5}};
    r.us = {11};
    r.grid = {{1}, {2, 3}, {}};
    auto a = std::make_shared<Leaf>(0.125, 1, "leafA");
    auto b = std::make_shared<Leaf>(-4, 2, "leafB");
    r.leafs = {a, b, a};
    r.sp = a;
    static Leaf free_leaf(3.75, 3, "free");
    r.raw = &free_leaf;
    r.plainp = std::make_shared<Plain>();
    r.plainp->f = -8;
    r.tracked = Leaf(2.5, 4, "tracked");
    r.trackref = &r.tracked;
    r.poly = std::make_shared<LeafB>(6, 6, "polyB", 5);
    r.ext = ext_write;
    r.nested.f = 0.5f;
    return r;
}

using Doc = rapidjson::Document;
using Val = rapidjson::Value;

// The value at a dotted path ("root.leafs.1.n"); the last component is returned with its parent.
static Val* parent_of(Doc& d, const std::string& path, std::string& last) {
    Val* v = &d;
    std::stringstream ss(path);
    std::string part;
    std::vector<std::string> parts;
    while (std::getline(ss, part, '.'))
        parts.push_back(part);
    last = parts.back();
    for (size_t k = 0; k + 1 < parts.size(); ++k)
        v = v->IsArray() ? &(*v)[std::stoul(parts[k])] : &(*v)[parts[k].c_str()];
    return v;
}
static void del(Doc& d, const std::string& path) {
    std::string last;
    Val* p = parent_of(d, path, last);
    p->RemoveMember(last.c_str());
}
static void put(Doc& d, const std::string& path, const std::string& json) {
    Doc tmp;
    tmp.Parse(json.c_str());
    std::string last;
    Val* p = parent_of(d, path, last);
    Val v(tmp, d.GetAllocator());
    if (p->IsArray()) {
        (*p)[std::stoul(last)] = v;
    } else if (p->HasMember(last.c_str())) {
        (*p)[last.c_str()] = v;
    } else {
        p->AddMember(Val(last.c_str(), d.GetAllocator()), v, d.GetAllocator());
    }
}
static std::string text(const Doc& d) {
    rapidjson::StringBuffer sb;
    rapidjson::Writer<rapidjson::StringBuffer> w(sb);
    d.Accept(w);
    return sb.GetString();
}

struct In : ChArchiveInJSON {
    using ChArchiveInJSON::ChArchiveInJSON;
    // With missing tokens tolerated, a version whose token is missing is an uninitialized int
    // (ChArchive.cpp:68): the versions are then printed as "?".
    std::string versions(bool tolerate) {
        std::map<std::string, int> sorted;
        for (auto& [t, v] : class_versions)
            sorted[ChClassFactory::IsClassRegistered(t) ? ChClassFactory::GetClassTagName(t) : std::string(t.name())] = v;
        std::string o;
        for (auto& [k, v] : sorted)
            o += (o.empty() ? "" : ";") + k + "=" + (tolerate ? std::string("?") : std::to_string(v));
        return o;
    }
};

struct Case {
    std::string name;
    std::function<void(Doc&)> change;
    bool tolerate = false;
    bool versions = true;
    bool cluster = true;
    bool rebind = true;
    int externals = 0;  // 1: 55 = extR; 2: also the ID of leafA = conf
    std::string raw;    // a document read as it is
};

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    std::string base_text;
    {
        Root r = make();
        std::stringstream ss;
        {
            // The document closes when the archive is destroyed.
            ChArchiveOutJSON ar(ss);
            ar.UnbindExternalPointer(ext_write, 55);
            ar << CHNVP(r, "root");
        }
        base_text = ss.str();
    }
    Doc base;
    base.Parse(base_text.c_str());
    if (base.HasParseError()) {
        std::fprintf(stderr, "bad base document\n");
        return 1;
    }
    std::string leaf_a = std::to_string(base["root"]["leafs"][0]["_object_ID"].GetUint64());
    auto leaf_object = [&](const std::string& type, const std::string& id, const std::string& more) {
        return "{\"_type\":\"" + type + "\",\"_object_ID\":" + id + more + ",\"x\":0.75,\"n\":12,\"s\":\"new\"}";
    };

    std::vector<Case> cases;
    auto add = [&](std::string name, std::function<void(Doc&)> change) {
        Case c;
        c.name = name;
        c.change = change;
        cases.push_back(c);
        return &cases.back();
    };
    auto none = [](Doc&) {};
    add("base", none)->externals = 1;
    add("base-tolerant", none)->externals = 1, cases.back().tolerate = true;
    add("ext-unbound", none);
    add("no-i", [](Doc& d) { del(d, "root.i"); })->externals = 1;
    add("no-i-tolerant", [](Doc& d) { del(d, "root.i"); })->externals = 1, cases.back().tolerate = true;
    for (auto m : {"vec", "arr", "lst", "pr", "cx", "mp", "um", "us", "grid", "leafs", "sp", "raw", "nul", "plainp", "tracked",
                   "trackref", "poly", "ext", "nested", "mode", "s", "ull"}) {
        std::string member = m;
        add(std::string("no-") + m + "-tolerant", [member](Doc& d) { del(d, "root." + member); })->externals = 1;
        cases.back().tolerate = true;
    }
    add("no-version-strict", [](Doc& d) { del(d, "root._version_4Root"); })->externals = 1;
    add("no-version-tolerant", [](Doc& d) { del(d, "root._version_4Root"); })->externals = 1, cases.back().tolerate = true;
    add("no-version-unversioned", [](Doc& d) { del(d, "root._version_4Root"); })->externals = 1, cases.back().versions = false;
    add("unclustered", none)->externals = 1, cases.back().cluster = false;
    add("unclustered-tolerant", none)->externals = 1, cases.back().cluster = false, cases.back().tolerate = true;
    add("version-changed", [](Doc& d) { put(d, "root.leafs.0._version_Leaf", "7"); })->externals = 1;
    add("version-text", [](Doc& d) { put(d, "root.leafs.0._version_Leaf", "\"2\""); })->externals = 1;
    add("no-root-strict", [](Doc& d) { d.RemoveMember("root"); });
    add("no-root-tolerant", [](Doc& d) { d.RemoveMember("root"); })->tolerate = true;
    add("leaf-no-n-tolerant", [](Doc& d) { del(d, "root.leafs.1.n"); })->externals = 1, cases.back().tolerate = true;
    add("leaf-no-n-strict", [](Doc& d) { del(d, "root.leafs.1.n"); })->externals = 1;
    struct Bad {
        const char* name;
        const char* path;
        const char* json;
    };
    for (Bad b : std::vector<Bad>{{"i-fraction", "root.i", "1.5"},
                                  {"i-big", "root.i", "2147483648"},
                                  {"i-min", "root.i", "-2147483648"},
                                  {"u-negative", "root.u", "-1"},
                                  {"u-big", "root.u", "4294967296"},
                                  {"u-max", "root.u", "4294967295"},
                                  {"b-number", "root.b", "1"},
                                  {"s-number", "root.s", "3"},
                                  {"ul-negative", "root.ul", "-1"},
                                  {"ul-max", "root.ul", "18446744073709551615"},
                                  {"ull-text", "root.ull", "\"x\""},
                                  {"ull-over", "root.ull", "18446744073709551616"},
                                  {"ull-fraction", "root.ull", "1.0"},
                                  {"d-text", "root.d", "\"x\""},
                                  {"d-integer", "root.d", "3"},
                                  {"d-big-integer", "root.d", "18446744073709551615"},
                                  {"f-bool", "root.f", "true"},
                                  {"f-double", "root.f", "0.1"},
                                  {"f-overflow", "root.f", "1e300"},
                                  {"c-wrap", "root.c", "300"},
                                  {"c-negative", "root.c", "-191"},
                                  {"c-text", "root.c", "\"A\""},
                                  {"mode-unknown", "root.mode", "\"nope\""},
                                  {"mode-number-text", "root.mode", "\"5\""},
                                  {"mode-name", "root.mode", "\"OFF\""},
                                  {"mode-number", "root.mode", "5"},
                                  {"arr-short", "root.arr", "[1,2]"},
                                  {"arr-long", "root.arr", "[1,2,3,4]"},
                                  {"arr-item", "root.arr", "[1,\"2\",3]"},
                                  {"vec-number", "root.vec", "3"},
                                  {"vec-object", "root.vec", "{}"},
                                  {"vec-empty", "root.vec", "[]"},
                                  {"vec-item", "root.vec", "[1,true]"},
                                  {"grid-flat", "root.grid", "[1]"},
                                  {"nested-number", "root.nested", "1"},
                                  {"nested-array", "root.nested", "[]"},
                                  {"leafs-object", "root.leafs", "{}"},
                                  {"leafs-item", "root.leafs", "[3]"},
                                  {"sp-number", "root.sp", "3"},
                                  {"pr-array", "root.pr", "[1,2]"},
                                  {"mp-pair-missing", "root.mp", "[{\"first\":1}]"},
                                  {"us-other", "root.us", "[5]"},
                                  {"mp-unsorted", "root.mp", "[{\"first\":9,\"second\":\"a\"},{\"first\":-4,\"second\":\"b\"},{\"first\":9,\"second\":\"c\"},{\"first\":1,\"second\":\"d\"}]"},
                                  {"um-repeated", "root.um", "[{\"first\":4,\"second\":1.5},{\"first\":4,\"second\":2.5}]"},
                                  {"us-repeated", "root.us", "[5,5,5]"},
                                  {"lst-more", "root.lst", "[7,8,9]"},
                                  {"tracked-no-id", "root.tracked._object_ID", "null"},
                                  {"tracked-negative-id", "root.tracked._object_ID", "-1"},
                                  {"tracked-zero-id", "root.tracked._object_ID", "0"},
                                  {"sp-ref-unknown", "root.sp", "{\"_type\":\"Leaf\",\"_reference_ID\":77}"},
                                  {"sp-ref-zero", "root.sp", "{\"_type\":\"Leaf\",\"_reference_ID\":0}"},
                                  {"sp-ref-negative", "root.sp", "{\"_reference_ID\":-1}"},
                                  {"sp-ref-text", "root.sp", "{\"_reference_ID\":\"1\"}"},
                                  {"sp-ext-unknown", "root.sp", "{\"_type\":\"Leaf\",\"_external_ID\":5}"},
                                  {"sp-ext-negative", "root.sp", "{\"_external_ID\":-5}"},
                                  {"sp-ref-zero-ext", "root.sp", "{\"_reference_ID\":0,\"_external_ID\":55}"},
                                  {"sp-ref-and-ext", "root.sp", "{\"_reference_ID\":77,\"_external_ID\":55}"},
                                  {"sp-ext-and-object", "root.sp", "{\"_external_ID\":55,\"_object_ID\":5}"},
                                  {"sp-no-id", "root.sp", "{\"_type\":\"Leaf\"}"},
                                  {"sp-empty", "root.sp", "{}"},
                                  {"sp-type-number", "root.sp", "{\"_type\":3,\"_reference_ID\":0}"},
                                  {"sp-object-id-text", "root.sp", "{\"_object_ID\":\"5\"}"},
                                  {"poly-unregistered", "root.poly._type", "\"Nope\""},
                                  {"poly-no-type", "root.poly._type", "null"},
                                  {"plain-type", "root.plainp", "{\"_type\":\"Leaf\",\"_object_ID\":5,\"f\":2}"},
                                  {"nul-object", "root.nul", "{\"_object_ID\":5,\"x\":1,\"n\":2,\"s\":\"was null\"}"},
                                  {"raw-ref-tracked", "root.raw", "{\"_type\":\"Leaf\",\"_reference_ID\":0}"}}) {
        std::string path = b.path, json = b.json;
        add(b.name, [path, json](Doc& d) {
            if (json == "null")
                del(d, path);
            else
                put(d, path, json);
        })->externals = 1;
    }
    // A tracked object ID that a pointer also names: the pointer binds the tracked object.
    add("raw-to-tracked", [](Doc& d) {
        put(d, "root.raw", "{\"_type\":\"Leaf\",\"_reference_ID\":" + std::to_string(d["root"]["tracked"]["_object_ID"].GetUint64()) + "}");
    })->externals = 1;
    add("sp-leafb", [&](Doc& d) { put(d, "root.sp", leaf_object("LeafB", "999", ",\"_version_LeafB\":3,\"k\":12")); })->externals = 1;
    add("sp-leafb-no-k-strict", [&](Doc& d) { put(d, "root.sp", leaf_object("LeafB", "999", ",\"_version_LeafB\":3")); })->externals = 1;
    add("sp-leafb-no-k-tolerant", [&](Doc& d) { put(d, "root.sp", leaf_object("LeafB", "999", ",\"_version_LeafB\":3")); })->externals = 1;
    cases.back().tolerate = true;
    add("sp-duplicate-id", [&](Doc& d) { put(d, "root.sp", leaf_object("Leaf", leaf_a, "")); })->externals = 1;
    add("sp-zero-id", [&](Doc& d) { put(d, "root.sp", leaf_object("Leaf", "0", "")); })->externals = 1;
    add("conflict-rebind", none)->externals = 2;
    add("conflict-new", none)->externals = 2, cases.back().rebind = false;
    add("conflict-tolerant", [](Doc& d) { del(d, "root.leafs.0.x"); })->externals = 2, cases.back().tolerate = true;
    add("not-object", none)->raw = "[1]";
    add("syntax", none)->raw = "{\"root\":";
    add("empty-object", none)->raw = "{}";
    add("empty-object-tolerant", none)->raw = "{}", cases.back().tolerate = true;
    add("root-array", none)->raw = "{\"root\":[]}";
    add("duplicate-root", none)->raw = "{\"root\":{},\"root\":{}}";

    for (auto& c : cases) {
        std::string doc_text = c.raw;
        if (doc_text.empty()) {
            Doc d;
            d.CopyFrom(base, d.GetAllocator());
            c.change(d);
            doc_text = text(d);
        }
        std::string ext;
        if (c.externals >= 1)
            ext = "55=extR";
        if (c.externals >= 2)
            ext += ";" + leaf_a + "=conf";
        // Compact JSON has no raw tab: the commas of the document are written as tabs.
        std::string row = doc_text;
        std::replace(row.begin(), row.end(), ',', '\t');
        std::printf("doc,%s,%s\n", c.name.c_str(), row.c_str());
        std::printf("set,%s,%d,%d,%d,%d,%s\n", c.name.c_str(), c.tolerate, c.versions, c.cluster, c.rebind, ext.c_str());
        try {
            std::stringstream in_stream(doc_text);
            In ar(in_stream);
            bool tried = ar.TryTolerateMissingTokens(c.tolerate);
            ar.SetUseVersions(c.versions);
            ar.SetClusterClassVersions(c.cluster);
            ar.SetOnExternalConflictRebind(c.rebind);
            auto ext_r = std::make_shared<Leaf>(8.5, 8, "extR");
            auto conf = std::make_shared<Leaf>(-1.25, 10, "conf");
            if (c.externals >= 1)
                ar.RebindExternalPointer(ext_r, 55);
            if (c.externals >= 2)
                ar.RebindExternalPointer(conf, std::stoul(leaf_a));
            Root r;
            ar >> CHNVP(r, "root");
            std::stringstream ss;
            ChArchiveOutASCII ascii(ss);
            ascii << CHNVP(r, "root");
            std::istringstream lines(ss.str());
            std::string line;
            int k = 0;
            while (std::getline(lines, line))
                std::printf("result,%s,%d,%s\n", c.name.c_str(), k++, line.c_str());
            std::printf("state,%s,%d,%d,%d,%d,%s\n", c.name.c_str(), ar.CanTolerateMissingTokens(), tried,
                        ar.GetTolerateMissingTokens(), ar.GetCounterExternalConflictRebind(), ar.versions(c.tolerate).c_str());
        } catch (const std::exception& e) {
            std::string what = e.what();
            for (auto& ch : what)
                if (ch == '\n')
                    ch = ' ';
            std::printf("reject,%s,%s\n", c.name.c_str(), what.c_str());
        }
    }
    {
        std::stringstream bs;
        ChArchiveInBinary bin(bs);
        std::printf("binary,%d\n", bin.CanTolerateMissingTokens());
    }
    return 0;
}
CPP

"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" "$tmp/probe.cpp" -L"$build/lib" -lChrono_core \
    -Wl,-rpath,"$build/lib" -o "$tmp/probe"
"$tmp/probe" > "$out/archive-in.csv"
