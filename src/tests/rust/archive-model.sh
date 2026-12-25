#!/usr/bin/env bash
# Usage: bash src/tests/rust/archive-model.sh BUILD OUT
# The generic archive of chrono/serialization against a shared Chrono_core build:
# ChArchiveOutASCII (ChArchiveASCII.h) over a class that writes every kind of
# ChArchive.h value (the ten scalar types, enum mappers, std::vector, a C array,
# std::list, std::pair, std::complex, std::map, std::unordered_map,
# std::unordered_set, nested vectors, shared and raw pointers to shared, null,
# tracked and shallow objects, VersionWrite), with the settings of ChArchive and
# ChArchiveOut (versions, clustering, suppressed names, cut, shallow, external
# pointers and tags, GetTag as ID); ChObjectExplorer (ChObjectExplorer.h)
# searches; ChArchivePointerMap and ChArchiveSetUniqueTags (ChArchiveUtils.h).
#
# Headerless archive-model.csv, first column the kind:
#   ascii: case, line index, the line of the dump (the rest of the row, tabs kept)
#   ascii-reject / ascii-crash: case and the exception text / the signal number
#   fetch: path, wildcards and user names as two digits, then "value", found flag
#          and the double of FetchValue; or the result index, name, typeid name,
#          IsArray, IsClass, IsPointer and the value of a fundamental type or
#          string; or "count" and the result count; or "crash" and the signal
#   isobject / reuse / subfetch: IsObject results, a second scan with the same
#          explorer, the results of FetchValues on a found value
#   pointermap: by reference or by value, tag and the label of the object
#   tags: mode, object label and tag after ChArchiveSetUniqueTags(100), and the
#         next ID
#
# Headerless archive-heads.csv, the same class through ChArchiveOutJSON
# (ChArchiveJSON.h) and ChArchiveOutBinary (ChArchiveBinary.h):
#   json: case, full precision flag, line index, the line of the text (tabs kept). Six
#         digits (flag 0) for the case default only.
#   binary: case and the stream in hexadecimal
#   text: a name, a kind and the document in hexadecimal of a class with a string and
#         numbers that JSON cannot hold (quote, backslash, line feed, NUL, infinity,
#         NaN), and whether ChArchiveInJSON or ChArchiveInBinary reads it back
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-model.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <complex>
#include <cstdio>
#include <cstring>
#include <limits>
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
#include "chrono/serialization/ChArchiveUtils.h"
#include "chrono/serialization/ChObjectExplorer.h"
#include "chrono/core/ChClassFactory.h"
using namespace chrono;

static bool write_null = true;
enum class Mode { SLOW, FAST, OFF = 5 };
struct Leaf {
    double x = 1.5;
    int n = -3;
    std::string s = "leaf";
    int tag = -1;
    Leaf() {}
    Leaf(double x_, int n_, std::string s_, int t = -1) : x(x_), n(n_), s(s_), tag(t) {}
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
    int GetTag() const { return tag; }
    void SetTag(int t) { tag = t; }
    std::string& ArchiveContainerName() { return s; }
};
namespace chrono {
CH_CLASS_VERSION(Leaf, 2)
CH_FACTORY_REGISTER(Leaf)
}
struct Plain {
    float f = 0.25f;
    void ArchiveOut(ChArchiveOut& ar) {
        ar.VersionWrite<Plain>();
        ar << CHNVP(f);
    }
};

struct Root {
    bool b = true;
    int i = -7;
    double d = 0.1;
    float f = 1.0f / 3;
    char c = 'A';
    unsigned int u = 4000000000u;
    std::string s = "hi there";
    unsigned long ul = 5000000000ul;
    unsigned long long ull = 12345678901234567890ull;
    Mode mode = Mode::FAST;
    Mode odd = static_cast<Mode>(9);
    std::vector<double> vec{1, -2.5};
    double arr[3] = {0.5, 1e-7, 123456789};
    std::list<int> lst{4, 5};
    std::pair<int, double> pr{3, -0.75};
    std::complex<double> cx{1, -2};
    std::map<int, std::string> mp{{1, "a"}, {2, "b"}};
    std::unordered_map<int, double> um{{7, 0.5}};
    std::unordered_set<int> us{11};
    std::vector<std::vector<double>> grid{{1}, {2, 3}, {}};
    std::vector<std::shared_ptr<Leaf>> leafs;
    std::shared_ptr<Leaf> sp;
    Leaf* raw = nullptr;
    std::shared_ptr<Leaf> nul;
    std::shared_ptr<Plain> plainp = std::make_shared<Plain>();
    Leaf tracked{2.5, 4, "tracked", 40};
    Leaf* trackref = nullptr;
    std::shared_ptr<Leaf> shallow;
    std::vector<double> shallowvec{9, 8};
    Plain nested;
    CH_ENUM_MAPPER_BEGIN(Mode_mapper, Mode);
    CH_ENUM_VAL(SLOW);
    CH_ENUM_VAL(FAST, "fast!");
    CH_ENUM_VAL(OFF);
    CH_ENUM_MAPPER_END(Mode_mapper);
    void ArchiveOut(ChArchiveOut& ar) {
        ar.VersionWrite<Root>();
        ar << CHNVP(b);
        ar << CHNVP(i);
        ar << CHNVP(d);
        ar << CHNVP(f);
        ar << CHNVP(c);
        ar << CHNVP(u);
        ar << CHNVP(s);
        ar << CHNVP(ul);
        ar << CHNVP(ull);
        Mode_mapper_class m1, m2;
        ar << CHNVP(m1(mode), "mode");
        ar << CHNVP(m2(odd), "odd");
        ar << CHNVP(vec);
        ar << CHNVP(arr);
        ar << CHNVP(lst);
        ar << CHNVP(pr);
        ar << CHNVP(cx);
        ar << CHNVP(mp);
        ar << CHNVP(um);
        ar << CHNVP(us);
        ar << CHNVP(grid);
        ar << CHNVP(leafs);
        ar << CHNVP(sp);
        ar << CHNVP(raw);
        if (write_null)
            ar << CHNVP(nul);
        ar << CHNVP(plainp);
        ar << CHNVP(tracked, "tracked", NVP_TRACK_OBJECT);
        ar << CHNVP(trackref);
        ar << CHNVP(shallow, "shallow", NVP_SHALLOW);
        ar << CHNVP(shallowvec, "shallowvec", NVP_SHALLOWCONTAINER);
        ar << CHNVP(nested);
        ar.VersionWrite<Plain>();
    }
};

static Root make() {
    Root r;
    auto a = std::make_shared<Leaf>(0.125, 1, "leafA", 7);
    auto b = std::make_shared<Leaf>(-4, 2, "leafB");
    r.leafs = {a, b, a};
    r.sp = a;
    static Leaf free_leaf(3.75, 3, "free", 9);
    r.raw = &free_leaf;
    r.trackref = &r.tracked;
    r.shallow = std::make_shared<Leaf>(6, 6, "shallowLeaf", 12);
    return r;
}

static void print_text(const std::string& name, const std::string& text) {
    std::istringstream in(text);
    std::string line;
    int k = 0;
    while (std::getline(in, line))
        std::printf("ascii,%s,%d,%s\n", name.c_str(), k++, line.c_str());
}

static std::string value_text(ChValue* v) {
    char t[64];
    if (v->GetTypeid() == typeid(double)) { std::snprintf(t, sizeof t, "%.17g", *(double*)v->GetRawPtr()); return t; }
    if (v->GetTypeid() == typeid(float)) { std::snprintf(t, sizeof t, "%.9g", *(float*)v->GetRawPtr()); return t; }
    if (v->GetTypeid() == typeid(int)) return std::to_string(*(int*)v->GetRawPtr());
    if (v->GetTypeid() == typeid(bool)) return std::to_string(*(bool*)v->GetRawPtr());
    if (v->GetTypeid() == typeid(char)) return std::to_string((int)*(char*)v->GetRawPtr());
    if (v->GetTypeid() == typeid(unsigned int)) return std::to_string(*(unsigned int*)v->GetRawPtr());
    if (v->GetTypeid() == typeid(unsigned long)) return std::to_string(*(unsigned long*)v->GetRawPtr());
    if (v->GetTypeid() == typeid(unsigned long long)) return std::to_string(*(unsigned long long*)v->GetRawPtr());
    if (v->GetTypeid() == typeid(std::string)) return *(std::string*)v->GetRawPtr();
    return "";
}

static std::string hex(const std::string& bytes) {
    std::string t;
    char two[3];
    for (unsigned char c : bytes) {
        std::snprintf(two, sizeof two, "%02x", c);
        t += two;
    }
    return t;
}

struct Odd {
    std::string s;
    double d = 0;
    float f = 0;
    void ArchiveOut(ChArchiveOut& ar) {
        ar << CHNVP(s, "s\"q");
        ar << CHNVP(d);
        ar << CHNVP(f);
    }
    void ArchiveIn(ChArchiveIn& ar) {
        ar >> CHNVP(s, "s\"q");
        ar >> CHNVP(d);
        ar >> CHNVP(f);
    }
};

template <class In>
static bool same(const std::string& text, const Odd& want) {
    try {
        std::stringstream ss(text);
        In ar(ss);
        Odd o;
        ar >> CHNVP(o, "o");
        return o.s == want.s && std::memcmp(&o.d, &want.d, 8) == 0 && std::memcmp(&o.f, &want.f, 4) == 0;
    } catch (const std::exception&) {
        return false;
    }
}

// The text of an archive head; the head is closed before the text is taken.
template <class Head, class Setup, class T, class... Args>
static std::string text_of(Setup setup, T& value, const char* name, Args... args) {
    std::ostringstream out;
    {
        Head ar(out, args...);
        setup(ar);
        ar << CHNVP(value, name);
    }
    return out.str();
}

static int heads() {
    Root root = make();
    struct Case { const char* name; std::function<void(ChArchiveOut&)> setup; };
    std::vector<Case> cases{
        {"default", [](ChArchiveOut&) {}},
        {"no-versions", [](ChArchiveOut& a) { a.SetUseVersions(false); }},
        {"versions-unclustered", [](ChArchiveOut& a) { a.SetClusterClassVersions(false); }},
        {"cut-all", [](ChArchiveOut& a) { a.SetCutAllPointers(true); }},
        {"cut-shallow", [](ChArchiveOut& a) { a.SetCutShallowPointers(true); a.SetEmptyShallowContainers(true); }},
        {"cut-some", [&](ChArchiveOut& a) { a.CutPointers().insert(root.leafs[1].get()); a.CutPointers().insert(root.raw); }},
        {"external", [&](ChArchiveOut& a) { a.UnbindExternalPointer(root.sp, 77); }},
        {"external-tags", [&](ChArchiveOut& a) { a.ExternalTags().insert(12); a.ExternalTags().insert(7); write_null = false; }},
        {"gettag", [](ChArchiveOut& a) { a.SetUseGetTagAsID(true); }},
    };
    for (auto& c : cases) {
        for (bool full : {true, false}) {
            if (!full && std::string(c.name) != "default")
                continue;
            std::istringstream in(text_of<ChArchiveOutJSON>(c.setup, root, "root", full));
            std::string line;
            for (int k = 0; std::getline(in, line); ++k)
                std::printf("json,%s,%d,%d,%s\n", c.name, full, k, line.c_str());
        }
        std::printf("binary,%s,%s\n", c.name, hex(text_of<ChArchiveOutBinary>(c.setup, root, "root")).c_str());
        write_null = true;
    }
    auto none = [](ChArchiveOut&) {};
    const double inf = std::numeric_limits<double>::infinity();
    std::vector<std::pair<const char*, Odd>> odds{{"quote", {"a\"b\\c\n", 1, 2}},
                                                 {"nul", {std::string("ab\0cd", 5), 1, 2}},
                                                 {"infinite", {"x", -inf, float(inf)}},
                                                 {"nan", {"x", std::numeric_limits<double>::quiet_NaN(), 1}}};
    for (auto& [name, odd] : odds) {
        std::string json = text_of<ChArchiveOutJSON>(none, odd, "o", true);
        std::printf("text,%s,json,%s,%d\n", name, hex(json).c_str(), same<ChArchiveInJSON>(json, odd));
        std::string six = text_of<ChArchiveOutJSON>(none, odd, "o", false);
        std::printf("text,%s,six,%s,%d\n", name, hex(six).c_str(), same<ChArchiveInJSON>(six, odd));
        std::string bin = text_of<ChArchiveOutBinary>(none, odd, "o");
        std::printf("text,%s,binary,%s,%d\n", name, hex(bin).c_str(), same<ChArchiveInBinary>(bin, odd));
    }
    return 0;
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc > 1)
        return heads();
    Root root = make();
    struct Case { const char* name; std::function<void(ChArchiveOutASCII&)> setup; };
    std::vector<Case> cases{
        {"default", [](ChArchiveOutASCII&) {}},
        {"versions", [](ChArchiveOutASCII& a) { a.SetUseVersions(true); }},
        {"versions-unclustered", [](ChArchiveOutASCII& a) { a.SetUseVersions(true); a.SetClusterClassVersions(false); }},
        {"suppress", [](ChArchiveOutASCII& a) { a.SetSuppressNames(true); }},
        {"cut-all", [](ChArchiveOutASCII& a) { a.SetCutAllPointers(true); }},
        {"cut-shallow", [](ChArchiveOutASCII& a) { a.SetCutShallowPointers(true); a.SetEmptyShallowContainers(true); }},
        {"cut-some", [&](ChArchiveOutASCII& a) { a.CutPointers().insert(root.leafs[1].get()); a.CutPointers().insert(root.raw); }},
        {"external", [&](ChArchiveOutASCII& a) { a.UnbindExternalPointer(root.sp, 77); }},
        {"external-tags", [&](ChArchiveOutASCII& a) { a.ExternalTags().insert(12); a.ExternalTags().insert(7); write_null = false; }},
        {"gettag", [](ChArchiveOutASCII& a) { a.SetUseGetTagAsID(true); }},
    };
    for (auto& c : cases) {
        std::ostringstream out;
        ChArchiveOutASCII ar(out);
        c.setup(ar);
        try {
            ar << CHNVP(root, "root");
            print_text(c.name, out.str());
        } catch (const std::exception& e) {
            std::printf("ascii-reject,%s,%s\n", c.name, e.what());
        }
        write_null = true;
    }
    // External tags with a null shared pointer: CallGetTag reads through the null pointer (ChArchive.h:1238).
    {
        pid_t child = fork();
        if (child == 0) {
            std::ostringstream out;
            ChArchiveOutASCII ar(out);
            ar.ExternalTags().insert(12);
            ar << CHNVP(root, "root");
            _exit(0);
        }
        int status = 0;
        waitpid(child, &status, 0);
        std::printf("ascii-crash,external-tags-null,%d\n", WIFSIGNALED(status) ? WTERMSIG(status) : 0);
    }
    // A tracked object written by value after a pointer to it was written.
    {
        struct Late {
            Leaf obj{1, 1, "late"};
            Leaf* ptr = &obj;
            void ArchiveOut(ChArchiveOut& ar) {
                ar << CHNVP(ptr);
                ar << CHNVP(obj, "obj", NVP_TRACK_OBJECT);
            }
        } late;
        std::ostringstream out;
        ChArchiveOutASCII ar(out);
        try {
            ar << CHNVP(late, "late");
            print_text("late", out.str());
        } catch (const std::exception& e) {
            std::printf("ascii-reject,late,%s\n", e.what());
        }
    }
    // ChObjectExplorer
    struct Query { const char* pattern; int mode; bool wild; bool users; };  // mode 0 FetchValue<double>, 1 FetchValues
    std::vector<Query> queries{{"d", 0, true, true}, {"leafs/1/x", 0, true, true}, {"lea?s/2/x", 0, true, true},
                               {"leafs/'leafB'/x", 0, true, true}, {"leafs/'leafB'/x", 0, true, false},
                               {"lea*/0/x", 0, false, true}, {"x", 0, true, true}, {"*", 1, true, true},
                               {"*/*", 1, true, true}, {"b", 1, true, true}, {"s*", 1, true, true}, {"u*", 1, true, true},
                               {"grid/*", 1, true, true}, {"vec/1", 1, true, true}, {"mode", 1, true, true},
                               {"sp/s", 1, true, true}, {"leafs/*/n", 1, true, true}, {"nested", 1, true, true},
                               {"tracked/x", 0, true, true}, {"nothing", 1, true, true}};
    for (auto& q : queries) {
        // Each query runs in a child process: a search that descends through a null pointer crashes.
        pid_t child = fork();
        if (child != 0) {
            int status = 0;
            waitpid(child, &status, 0);
            if (WIFSIGNALED(status))
                std::printf("fetch,%s,%d%d,crash,%d\n", q.pattern, q.wild, q.users, WTERMSIG(status));
            continue;
        }
        ChObjectExplorer ex;
        ex.SetUseWildcards(q.wild);
        ex.SetUseUserNames(q.users);
        if (q.mode == 0) {
            double v = -1;
            bool ok = ex.FetchValue(v, root, q.pattern);
            std::printf("fetch,%s,%d%d,value,%d,%.17g\n", q.pattern, q.wild, q.users, ok, v);
        } else {
            auto& r = ex.FetchValues(root, q.pattern);
            for (size_t k = 0; k < r.size(); ++k)
                std::printf("fetch,%s,%d%d,%zu,%s,%s,%d,%d,%d,%s\n", q.pattern, q.wild, q.users, k, r[k]->name(), r[k]->GetTypeidName(),
                            r[k]->IsArray(), r[k]->IsClass(), r[k]->IsPointer(), value_text(r[k]).c_str());
            std::printf("fetch,%s,%d%d,count,%zu\n", q.pattern, q.wild, q.users, r.size());
        }
        _exit(0);
    }
    {
        ChObjectExplorer ex;
        std::printf("isobject,root,%d\n", ex.IsObject(root));
        double x = 0;
        std::printf("isobject,double,%d\n", ex.IsObject(x));
        // A second scan of the same root with the same explorer: the pointer map of the first scan stays, so the
        // tracked member now follows its pointer and the scan throws.
        try {
            ex.FetchValues(root, "nested");
            std::printf("reuse,ok\n");
        } catch (const std::exception& e) {
            std::printf("reuse,reject,%s\n", e.what());
        }
        ChObjectExplorer fresh;
        auto& r = fresh.FetchValues(root, "nested");
        ChObjectExplorer sub;
        std::printf("isobject,nested,%d\n", sub.IsObject(*r[0]));
        auto& f = sub.FetchValues(*r[0], "*");
        for (auto* v : f)
            std::printf("subfetch,%s,%s\n", v->name(), value_text(v).c_str());
    }
    // ChArchivePointerMap and ChArchiveSetUniqueTags
    {
        ChArchivePointerMap pm;
        pm << CHNVP(root, "root");
        std::map<size_t, std::string> sorted;
        for (auto& [tag, ptr] : pm.pointer_map_id_ptr)
            sorted[tag] = static_cast<Leaf*>(ptr)->s;
        for (auto& [tag, name] : sorted)
            std::printf("pointermap,byref,%zu,%s\n", tag, name.c_str());
        std::printf("pointermap,byref,count,%zu,%zu\n", pm.pointer_map_id_ptr.size(), pm.pointer_map_ptr_id.size());
        ChArchivePointerMap pv;
        pv.process_objects_byval = true;
        pv << CHNVP(root, "root");
        sorted.clear();
        for (auto& [tag, ptr] : pv.pointer_map_id_ptr)
            sorted[tag] = static_cast<Leaf*>(ptr)->s;
        for (auto& [tag, name] : sorted)
            std::printf("pointermap,byval,%zu,%s\n", tag, name.c_str());
    }
    // Mode 0: retag all; 1: skip tagged objects; 2: by value off, by reference on, which the compiled out_ref
    // ignores (it tests process_objects_byval).
    for (int skip = 0; skip < 3; ++skip) {
        Root r2 = make();
        ChArchiveSetUniqueTags st(100);
        st.skip_already_tagged = skip == 1;
        st.process_objects_byval = skip != 2;
        st << CHNVP(r2, "root");
        std::printf("tags,%d,leafA,%d\ntags,%d,leafB,%d\ntags,%d,free,%d\ntags,%d,tracked,%d\ntags,%d,shallowLeaf,%d\ntags,%d,next,%d\n",
                    skip, r2.leafs[0]->tag, skip, r2.leafs[1]->tag, skip, r2.raw->tag, skip, r2.tracked.tag, skip,
                    r2.shallow->tag, skip, st.currentID);
        r2.raw->tag = 9;
    }
    return 0;
}
CPP

"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" "$tmp/probe.cpp" -L"$build/lib" -lChrono_core \
    -Wl,-rpath,"$build/lib" -o "$tmp/probe"
"$tmp/probe" > "$out/archive-model.csv"
"$tmp/probe" heads > "$out/archive-heads.csv"
