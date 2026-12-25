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
#
# Headerless archive-in-xml.csv: ChArchiveInXML (ChArchiveXML.h) reading the document of
# ChArchiveOutXML, changed as text: elements removed and replaced, attributes changed,
# the number, flag and string texts that std::stoi, std::stoul, std::stoull,
# std::from_chars and strncmp take or refuse, and the markup that rapidxml::parse<0>
# takes or refuses. The rows set, state and reject are those of archive-in.csv, and:
#   base: the document of ChArchiveOutXML
#   doc: case, byte offset and byte count of the base document replaced, and the new text
#   result: only the lines that differ from the line with the same index of the case base
#   lines: case and its count of lines
#
# Headerless archive-in-binary.csv: ChArchiveInBinary (ChArchiveBinary.h) reading the
# stream of ChArchiveOutBinary, changed: IDs and pointer tags, streams that end early,
# sizes of strings and containers. The rows doc (the stream in hexadecimal), set, state,
# result and reject are those of archive-in.csv, and:
#   damaged: case and what the compiled reader does with a stream that is not sound:
#            "taken" (read without an error), the exception text or the signal
# A document text writes a backslash as \\, a line feed as \n, a carriage return as \r
# and a NUL as \0.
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
#include <sys/wait.h>
#include <unistd.h>
#include "chrono/serialization/ChArchiveASCII.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/serialization/ChArchiveXML.h"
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

template <class Archive>
struct In : Archive {
    using Archive::Archive;
    // With missing tokens tolerated, a version whose token is missing is an uninitialized int
    // (ChArchive.cpp:68): the versions are then printed as "?".
    std::string versions(bool tolerate) {
        std::map<std::string, int> sorted;
        for (auto& [t, v] : this->class_versions)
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

// Read the document of a case and print its rows; `row` is the text of the doc row.
template <class Archive>
static void run(const Case& c,
                const std::string& doc_text,
                const std::string& row,
                const std::string& leaf_a,
                std::vector<std::string>* base = nullptr) {
    std::string ext;
    if (c.externals >= 1)
        ext = "55=extR";
    if (c.externals >= 2)
        ext += ";" + leaf_a + "=conf";
    std::printf("doc,%s,%s\n", c.name.c_str(), row.c_str());
    std::printf("set,%s,%d,%d,%d,%d,%s\n", c.name.c_str(), c.tolerate, c.versions, c.cluster, c.rebind, ext.c_str());
    try {
        std::stringstream in_stream(doc_text);
        In<Archive> ar(in_stream);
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
        size_t k = 0;
        bool first = base && base->empty();
        for (; std::getline(lines, line); ++k) {
            if (!base || first || k >= base->size() || (*base)[k] != line)
                std::printf("result,%s,%zu,%s\n", c.name.c_str(), k, line.c_str());
            if (first)
                base->push_back(line);
        }
        if (base)
            std::printf("lines,%s,%zu\n", c.name.c_str(), k);
        // No constructor of ChArchiveInBinary sets the tolerance flag (ChArchive.cpp:54): printed as 0.
        const bool set = !std::is_same<Archive, ChArchiveInBinary>::value;
        std::printf("state,%s,%d,%d,%d,%d,%s\n", c.name.c_str(), ar.CanTolerateMissingTokens(), set && tried,
                    set && ar.GetTolerateMissingTokens(), ar.GetCounterExternalConflictRebind(), ar.versions(c.tolerate).c_str());
    } catch (const std::exception& e) {
        std::string what = e.what();
        for (auto& ch : what)
            if (ch == '\n')
                ch = ' ';
        std::printf("reject,%s,%s\n", c.name.c_str(), what.c_str());
    }
}

// The XML element at a dotted path of element names.
struct Span {
    size_t open, inner, close, end;
};
static Span element(const std::string& t, const std::string& path) {
    size_t lo = 0, hi = t.size();
    Span found{};
    std::stringstream ss(path);
    std::string part;
    while (std::getline(ss, part, '.')) {
        size_t at = lo;
        for (;;) {
            size_t open = t.find('<', at);
            if (open == std::string::npos || open >= hi)
                throw std::runtime_error("no element " + path);
            size_t stop = t.find_first_of(" >", open);
            std::string name = t.substr(open + 1, stop - open - 1);
            size_t inner = t.find('>', open) + 1;
            // The matching end: elements of the same name nest.
            size_t scan = inner, depth = 1, close = 0;
            while (depth) {
                close = t.find('<', scan);
                if (t[close + 1] == '/')
                    --depth;
                else
                    ++depth;
                scan = close + 1;
            }
            size_t end = t.find('>', close) + 1;
            if (name == part) {
                found = {open, inner, close, end};
                lo = inner;
                hi = close;
                break;
            }
            at = end;
        }
    }
    return found;
}

static std::string binary_document(bool versions, bool cluster) {
    Root r = make();
    std::stringstream ss;
    ChArchiveOutBinary ar(ss);
    ar.SetUseVersions(versions);
    ar.SetClusterClassVersions(cluster);
    ar.UnbindExternalPointer(ext_write, 55);
    ar << CHNVP(r, "root");
    return ss.str();
}

static int binary() {
    const std::string base = binary_document(true, true);
    auto hex = [](const std::string& bytes) {
        std::string t;
        char two[3];
        for (unsigned char c : bytes) {
            std::snprintf(two, sizeof two, "%02x", c);
            t += two;
        }
        return t;
    };
    auto word = [](size_t v) { return std::string(reinterpret_cast<const char*>(&v), sizeof v); };
    auto text = [&](const std::string& t) { return word(t.size()) + t; };
    // Replace the first occurrence of `a` after `from`, which must exist.
    auto swap = [](std::string t, const std::string& a, const std::string& b, size_t from = 0) {
        size_t at = t.find(a, from);
        if (at == std::string::npos)
            throw std::runtime_error("no such bytes");
        return t.replace(at, a.size(), b);
    };
    const size_t first = 1000000001;  // leafA
    const std::string leaf_a = std::to_string(first);
    auto show = [&](const std::string& name, const std::string& doc, int externals = 1, bool versions = true, bool cluster = true,
                    bool rebind = true) {
        Case c;
        c.name = name;
        c.versions = versions;
        c.cluster = cluster;
        c.rebind = rebind;
        c.externals = externals;
        run<ChArchiveInBinary>(c, doc, hex(doc), leaf_a);
    };
    show("base", base);
    show("no-versions", binary_document(false, true), 1, false);
    show("unclustered", binary_document(true, false), 1, true, false);
    show("trailing", base + "tail");
    show("conflict", base, 2);
    show("conflict-no-rebind", base, 2, true, true, false);
    show("no-external", base, 0);
    show("reference-external", swap(base, text("rID") + word(first), text("rID") + word(55)));
    show("reference-unknown", swap(base, text("rID") + word(first), text("rID") + word(99)));
    show("reference-null", swap(base, text("rID") + word(first), text("rID") + word(0)));
    show("object-again", swap(base, text("oID") + word(first + 1), text("oID") + word(first)));
    show("no-class", swap(base, text("typ") + text("Leaf"), ""));
    show("mode-other", swap(base, word(12345678901234567890ull) + std::string("\1\0\0\0", 4),
                            word(12345678901234567890ull) + std::string("\5\0\0\0", 4)));
    show("array-size", swap(base, word(3) + word(0x3FE0000000000000ull), word(2) + word(0x3FE0000000000000ull)));
    // Damaged streams, each in a child process: the reader takes one, throws or crashes.
    auto damaged = [&](const std::string& name, const std::string& doc) {
        std::printf("doc,%s,%s\nset,%s,0,1,1,1,55=extR\n", name.c_str(), hex(doc).c_str(), name.c_str());
        pid_t child = fork();
        if (child == 0) {
            std::string outcome = "taken";
            try {
                std::stringstream ss(doc);
                In<ChArchiveInBinary> ar(ss);
                ar.RebindExternalPointer(std::make_shared<Leaf>(8.5, 8, "extR"), 55);
                Root r;
                ar >> CHNVP(r, "root");
            } catch (const std::exception& e) {
                outcome = e.what();
            }
            std::printf("damaged,%s,%s\n", name.c_str(), outcome.c_str());
            _exit(0);
        }
        int status = 0;
        waitpid(child, &status, 0);
        if (WIFSIGNALED(status))
            std::printf("damaged,%s,signal %d\n", name.c_str(), WTERMSIG(status));
    };
    damaged("ends-in-number", base.substr(0, base.size() - 2));
    damaged("ends-in-size", base.substr(0, base.find(text("hi there")) + 4));
    damaged("tag-unknown", swap(base, text("rID") + word(0), text("xID") + word(0)));
    damaged("bool-two", std::string(base).replace(4, 1, "\2"));
    damaged("string-huge", swap(base, text("hi there"), word(size_t(1) << 63) + "hi there"));
    // The class of another layout: the values after it are not those of the stream.
    damaged("class-derived", swap(base, text("LeafB"), text("Leaf")));
    damaged("class-unknown", swap(base, text("LeafB"), text("LeafC")));
    return 0;
}

struct XmlCase : Case {
    std::string path;  // element changed; "" changes the whole document
    char what;         // 'e': replace the element, 'v': its contents, 'a': its attributes
    std::string text;
};

static int xml() {
    std::string base;
    {
        Root r = make();
        std::stringstream ss;
        ChArchiveOutXML ar(ss);
        ar.UnbindExternalPointer(ext_write, 55);
        ar << CHNVP(r, "root");
        base = ss.str();
    }
    auto id_of = [&](const std::string& path) {
        Span s = element(base, path);
        size_t at = base.find("_object_ID=\"", s.open) + 12;
        return base.substr(at, base.find('"', at) - at);
    };
    std::string leaf_a = id_of("root.leafs.0"), tracked = id_of("root.tracked");
    std::vector<XmlCase> cases;
    auto add = [&](std::string name, std::string path, char what, std::string text) {
        XmlCase c;
        c.name = name;
        c.path = path;
        c.what = what;
        c.text = text;
        c.externals = 1;
        cases.push_back(c);
        return &cases.back();
    };
    auto same = [&](std::string name) { return add(name, "root.b", 'v', "true"); };
    same("base");
    same("base-tolerant")->tolerate = true;
    same("ext-unbound")->externals = 0;
    same("unclustered")->cluster = false;
    same("unclustered-tolerant")->cluster = false, cases.back().tolerate = true;
    same("conflict-rebind")->externals = 2;
    same("conflict-new")->externals = 2, cases.back().rebind = false;
    add("conflict-tolerant", "root.leafs.0.x", 'e', "")->externals = 2, cases.back().tolerate = true;
    for (std::string m : {"b", "i", "d", "f", "c", "u", "s", "ul", "ull", "mode", "vec", "arr", "lst", "pr", "cx", "mp", "um", "us",
                          "grid", "leafs", "sp", "raw", "nul", "plainp", "tracked", "trackref", "poly", "ext", "nested"}) {
        add("no-" + m, "root." + m, 'e', "");
        add("no-" + m + "-tolerant", "root." + m, 'e', "")->tolerate = true;
    }
    add("no-version-strict", "root._version_4Root", 'e', "");
    add("no-version-tolerant", "root._version_4Root", 'e', "")->tolerate = true;
    add("no-version-unversioned", "root._version_4Root", 'e', "")->versions = false;
    add("version-changed", "root.leafs.0._version_Leaf", 'v', " 7x");
    add("version-text", "root.leafs.0._version_Leaf", 'v', "two");
    add("no-root-strict", "root", 'e', "<other/>");
    add("no-root-tolerant", "root", 'e', "<other/>")->tolerate = true;
    add("leaf-no-n-tolerant", "root.leafs.1.n", 'e', "")->tolerate = true;
    add("leaf-no-n-strict", "root.leafs.1.n", 'e', "");

    // The texts of each scalar type.
    std::vector<std::pair<std::string, std::string>> integers = {
        {"plain", "12"},          {"plus", "+12"},         {"minus", "-12"},
        {"space", " \n\t 12"},    {"formfeed", "\f\v12"},  {"trailing", "12abc"},
        {"fraction", "1.9"},      {"exponent", "1e3"},     {"hex", "0x10"},
        {"octal", "010"},         {"empty", ""},           {"blank", "  "},
        {"text", "x"},            {"sign", "-"},           {"two-signs", "+-1"},
        {"quoted", "\"5\""},      {"max-int", "2147483647"}, {"over-int", "2147483648"},
        {"min-int", "-2147483648"}, {"under-int", "-2147483649"}, {"max-uint", "4294967295"},
        {"over-uint", "4294967297"}, {"max-long", "18446744073709551615"}, {"over-long", "18446744073709551616"},
        {"minus-max-long", "-18446744073709551615"}, {"minus-over-long", "-18446744073709551616"},
        {"zeros", "00000000000000000000000012"}, {"nul", "1&#0;2"}, {"entity", "&#49;&#x32;"}, {"first-child", "<z/>12<z/>34"}};
    for (std::string m : {"i", "c", "u", "ul", "ull", "mode"})
        for (auto& [n, t] : integers)
            // The table holds UTF-8 lines without a NUL: no char 0 or over 127.
            if (m != "c" || (n != "minus" && n != "min-int" && n != "max-int" && n != "hex"))
                add(m + "-" + n, "root." + m, 'v', t);
    add("c-wrap", "root.c", 'v', "-190");
    add("c-wrap-up", "root.c", 'v', "2147483458");
    std::vector<std::pair<std::string, std::string>> reals = {
        {"plain", "2.5"},        {"plus", "+2.5"},      {"space", " 2.5"},      {"trailing", "2.5abc"},
        {"trailing-space", "2.5 "}, {"no-integer", ".5"}, {"no-fraction", "5."}, {"minus-point", "-.5"},
        {"point", "."},          {"minus", "-"},        {"empty", ""},          {"exponent", "1e3"},
        {"exponent-plus", "1E+3"}, {"exponent-open", "1e"}, {"exponent-sign", "1e-"}, {"exponent-text", "2ex"},
        {"two-points", "1.2.3"}, {"comma", "1,5"},      {"hex", "0x1p3"},       {"inf", "inf"},
        {"infinity", "-INFINITY"}, {"infinit", "infinit"}, {"nan", "nan"},      {"nan-digits", "NaN(12)"},
        {"nan-open", "nan("},    {"in", "in"},          {"text", "x"},          {"true", "true"},
        {"over", "1e400"},       {"under", "1e-400"},   {"minus-over", "-1e400"}, {"over-float", "1e39"},
        {"under-float", "1e-60"}, {"denormal", "5e-324"}, {"denormal-float", "1e-45"}, {"zero-exponent", "0e999999999999"},
        {"minus-zero", "-0.0"},  {"rounding", "0.1000000000000000055511151231257827021181583404541015625001"},
        // Just below the middle of the two smallest floats, which is the double nearest to it.
        {"float-rounding", "2.1019476964872256063855943749348741969203e-45"}, {"max", "1.7976931348623157e308"},
        {"half-over", "1.7976931348623159e308"}, {"nul", "1&#0;2"}, {"long-exponent", "1e00000000000000000000002"}};
    for (std::string m : {"d", "f"})
        for (auto& [n, t] : reals)
            add(m + "-" + n, "root." + m, 'v', t);
    std::vector<std::pair<std::string, std::string>> flags = {
        {"true", "true"}, {"false", "false"}, {"empty", ""},      {"t", "t"},        {"fal", "fal"},  {"True", "True"},
        {"one", "1"},     {"long", "trueX"},  {"space", " true"}, {"nul", "true&#0;"}, {"nul-text", "true&#0;x"}, {"t-nul", "t&#0;ue"}};
    for (auto& [n, t] : flags)
        add("b-" + n, "root.b", 'v', t);
    std::vector<std::pair<std::string, std::string>> strings = {
        {"empty", ""},           {"blank", "   "},        {"spaces", "  a  b "},   {"entities", "&lt;&gt;&amp;&apos;&quot;"},
        {"codes", "&#233;&#x20AC;&#x1F600;"}, {"unknown-entity", "&nbsp;&a;&am;&lt"}, {"code-open", "a&#65b"},
        {"code-hex-digits", "&#6A;"}, {"code-over", "ab&amp;c&#x110000;d"}, {"code-empty", "a&#;b"}, {"code-two-bytes", "&#x7f;&#x80;&#x7ff;&#x800;&#xffff;&#x10000;"}, {"nul", "a&#0;b"},
        {"nul-first", "&#0;b<z/>c"}, {"two-parts", "a<z/>b"}, {"child-first", "<z>q</z> b"}, {"comment", "a<!-- c -->b"},
        {"cdata", "<![CDATA[a<b]]>"}, {"cdata-after", "a<![CDATA[b]]>"}, {"utf8", "h\xc3\xa9"}, {"greater", "a>b"}, {"backslash", "a\\b"}};
    for (auto& [n, t] : strings)
        add("s-" + n, "root.s", 'v', t);
    add("mode-name", "root.mode", 'v', "OFF");
    add("mode-name-space", "root.mode", 'v', " OFF");
    add("mode-number-text", "root.mode", 'v', "5x");

    // Containers.
    add("vec-text", "root.vec", 'v', "3");
    add("vec-empty", "root.vec", 'v', "");
    add("vec-self-closed", "root.vec", 'e', "<vec/>");
    add("vec-reversed", "root.vec", 'v', "<1>7</1><0>8</0>");
    add("vec-other-name", "root.vec", 'v', "<0>7</0><x>8</x>");
    add("vec-repeated", "root.vec", 'v', "<0>7</0><0>8</0><1>9</1><2>3</2>");
    add("vec-comment", "root.vec", 'v', "<!-- c --><0>7</0><!-- d --><1>8</1>");
    add("vec-item-text", "root.vec", 'v', "<0>7</0>5");
    add("vec-item-bad", "root.vec", 'v', "<0>x</0>");
    add("vec-cdata", "root.vec", 'v', "<0>7</0><![CDATA[]]>");
    add("arr-short", "root.arr", 'v', "<0>1</0><1>2</1>");
    add("arr-long", "root.arr", 'v', "<0>1</0><1>2</1><2>3</2><3>4</3>");
    add("arr-misnamed", "root.arr", 'v', "<0>1</0><1>2</1><3>4</3>");
    add("lst-more", "root.lst", 'v', "<0>7</0><1>8</1><2>9</2>");
    add("grid-flat", "root.grid", 'v', "<0>1</0>");
    add("grid-nested", "root.grid", 'v', "<0><0>4</0><1>5</1></0><1></1>");
    add("mp-unsorted", "root.mp", 'v', "<0><first>9</first><second>a</second></0><1><first>-4</first><second>b</second></1><2><first>9</first><second>c</second></2>");
    add("mp-pair-missing", "root.mp", 'v', "<0><first>1</first></0>");
    add("mp-pair-missing-tolerant", "root.mp", 'v', "<0><first>1</first></0>")->tolerate = true;
    add("um-repeated", "root.um", 'v', "<0><first>4</first><second>1.5</second></0><1><first>4</first><second>2.5</second></1>");
    add("us-repeated", "root.us", 'v', "<0>5</0><1>5</1>");
    add("pr-text", "root.pr", 'v', "1");
    add("nested-text", "root.nested", 'v', "1");
    add("nested-text-tolerant", "root.nested", 'v', "1")->tolerate = true;
    add("i-repeated", "root.i", 'e', "<i>5</i><i>6</i>");
    add("i-repeated-many", "root.i", 'e', "<i>5</i><i>6</i><z/><z/><z/><z/><z/><z/>");
    add("root-empty", "root", 'v', "");
    add("root-two", "root", 'e', "<root></root><root><b>1</b></root>");

    // Object, reference and external IDs, and class names.
    std::string leaf = "<_version_Leaf>2</_version_Leaf><x>0.75</x><n>12</n><s>new</s>";
    std::string leafb = "<_version_LeafB>3</_version_LeafB>" + leaf + "<k>12</k>";
    std::vector<std::pair<std::string, std::string>> pointers = {
        {"ref-unknown", "_type=\"Leaf\" _reference_ID=\"77\""}, {"ref-zero", "_reference_ID=\"0\""}, {"ref-negative", "_reference_ID=\"-1\""},
        {"ref-text", "_reference_ID=\"x\""}, {"ref-empty", "_reference_ID=\"\""}, {"ref-trailing", "_type='Leaf' _reference_ID=' " + leaf_a + "z'"},
        {"ref-over", "_reference_ID=\"18446744073709551616\""}, {"ref-big", "_reference_ID=\"4294967301\""},
        {"ext-unknown", "_type=\"Leaf\" _external_ID=\"5\""}, {"ext-text", "_external_ID=\"x\""}, {"ext-known", "_type=\"Leaf\" _external_ID=\"55\""},
        {"ext-negative", "_external_ID=\"-5\""}, {"ref-zero-ext", "_type=\"Leaf\" _reference_ID=\"0\" _external_ID=\"55\""},
        {"ref-and-ext", "_reference_ID=\"77\" _external_ID=\"55\""}, {"ref-external", "_type=\"Leaf\" _reference_ID=\"55\""},
        {"no-id", "_type=\"Leaf\""}, {"none", ""}, {"id-text", "_object_ID=\"x\""}, {"id-zero", "_type=\"Leaf\" _object_ID=\"0\""},
        {"id-new", "_type=\"Leaf\" _object_ID=\"999\""}, {"id-no-type", "_object_ID=\"999\""}, {"id-duplicate", "_type=\"Leaf\" _object_ID=\"" + leaf_a + "\""},
        {"id-external", "_type=\"Leaf\" _object_ID=\"55\""}, {"type-unregistered", "_type=\"Nope\" _object_ID=\"999\""},
        {"type-repeated", "_type=\"LeafB\" _type=\"Leaf\" _object_ID=\"999\""}, {"type-entity", "_type=\"Leaf&#66;\" _object_ID=\"999\""},
        {"other-attributes", "foo='1' _object_ID=\"999\"_type=\"Leaf\"bar=\"<&amp;>\""}};
    for (auto& [n, t] : pointers) {
        add("sp-" + n, "root.sp", 'e', "<sp " + t + ">" + leafb + "</sp>");
        add("raw-" + n, "root.raw", 'e', "<raw " + t + ">" + leafb + "</raw>");
    }
    add("raw-to-tracked", "root.raw", 'e', "<raw _type=\"Leaf\" _reference_ID=\"" + tracked + "\"/>");
    add("nul-object", "root.nul", 'e', "<nul _object_ID=\"999\">" + leaf + "</nul>");
    add("plain-type", "root.plainp", 'a', " _type=\"Leaf\" _object_ID=\"999\"");
    add("tracked-no-id", "root.tracked", 'a', "");
    add("tracked-text-id", "root.tracked", 'a', " _object_ID=\"x\"");
    add("tracked-zero-id", "root.tracked", 'a', " _object_ID=\"0\"");
    add("tracked-new-id", "root.tracked", 'a', " _object_ID=\"998\"");
    add("nested-id-text", "root.nested", 'a', " _object_ID=\"x\"");
    add("nested-attribute", "root.nested", 'a', " other=\"1\"");

    // The markup.
    std::vector<std::pair<std::string, std::string>> markup = {
        {"empty", ""}, {"blank", " \n "}, {"declaration-only", "<?xml version=\"1.0\"?>"}, {"text", "x"},
        {"declaration", "<?xml version=\"1.0\"?><!DOCTYPE a [<!ELEMENT b []>]><?pi x?><!-- c --><!other><root/>"},
        {"bom", "\xef\xbb\xbf<root/>"}, {"unclosed", "<root>\n<b>true</b>\nx"}, {"unclosed-tag", "<root"}, {"unclosed-slash", "<root/"},
        {"no-name", "<root><\n>"}, {"wrong-close", "<root><b>true</c></root>"}, {"close-text", "<root></root x>"}, {"close-space", "<root></root >"},
        {"trailing", "<root></root>\ny\nz"}, {"attribute-no-value", "<root a>\n</root>"}, {"attribute-no-quote", "<root a=1></root>"},
        {"attribute-open", "<root a=\"1></root>"}, {"attribute-spaces", "<root a = '1' ></root>"}, {"attribute-code", "<root a=\"&#xZ;\"></root>"},
        {"attribute-code-open", "<root a=\"&#65\"></root>"}, {"comment-open", "<root><!-- c</root>"}, {"comment-short", "<root><!--></root>-->"},
        {"cdata-open", "<root><![CDATA[c</root>"}, {"cdata-top", "<![CDATA[c]]><root/>"}, {"cdata-top-only", "<![CDATA[c]]>"}, {"pi-open", "<?pi "}, {"xml-open", "<?xml "},
        {"doctype-open", "<!DOCTYPE a [ "}, {"doctype-no-end", "<!DOCTYPE a"}, {"other-open", "<!other"}, {"doctype-short", "<!DOCTYPE><root/>"},
        {"slash-name", "</root>"}, {"question-name", "<ro?ot></root>"}, {"nul-code-name", "<root><&#0;/></root>"}, {"xml-upper", "<?XmL ?><root/>"}, {"pi-short", "<?a?> <root/>"},
        {"carriage-returns", "\r<root\ra\r=\r'1'\r>\r</root\r>\r"}, {"attribute-mark", "<root !a='1'/>"},
        {"nul", std::string("<root/>\0<", 9)}, {"nul-inside", std::string("<root>\0</root>", 14)},
        {"code-over-line", "<root>a&amp;&#x110000; b\nc</root>"}, {"root-attribute-id", "<root _object_ID=\"x\"/>"}, {"deep", "<root>" + [] {
            std::string t;
            for (int k = 0; k < 200; ++k)
                t += "<z>";
            for (int k = 0; k < 200; ++k)
                t += "</z>";
            return t;
        }() + "</root>"}};
    for (auto& [n, t] : markup) {
        add("xml-" + n, "", 'e', t);
        add("xml-" + n + "-tolerant", "", 'e', t)->tolerate = true;
    }

    auto escaped = [](const std::string& t) {
        std::string o;
        for (char ch : t)
            o += ch == '\\'   ? std::string("\\\\")
                 : ch == '\n' ? std::string("\\n")
                 : ch == '\r' ? std::string("\\r")
                 : ch == '\0' ? std::string("\\0")
                              : std::string(1, ch);
        return o;
    };
    std::printf("base,%s\n", escaped(base).c_str());
    std::vector<std::string> base_lines;
    for (auto& c : cases) {
        size_t at = 0, count = base.size();
        if (!c.path.empty()) {
            Span s = element(base, c.path);
            size_t name = base.find_first_of(" >", s.open);
            at = c.what == 'e' ? s.open : c.what == 'v' ? s.inner : name;
            count = (c.what == 'e' ? s.end : c.what == 'v' ? s.close : s.inner - 1) - at;
        }
        std::string doc = base;
        doc.replace(at, count, c.text);
        run<ChArchiveInXML>(c, doc, std::to_string(at) + "," + std::to_string(count) + "," + escaped(c.text), leaf_a, &base_lines);
    }
    return 0;
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc > 1)
        return argv[1][0] == 'x' ? xml() : binary();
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
        // Compact JSON has no raw tab: the commas of the document are written as tabs.
        std::string row = doc_text;
        std::replace(row.begin(), row.end(), ',', '\t');
        run<ChArchiveInJSON>(c, doc_text, row, leaf_a);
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
"$tmp/probe" xml > "$out/archive-in-xml.csv"
"$tmp/probe" binary > "$out/archive-in-binary.csv"
