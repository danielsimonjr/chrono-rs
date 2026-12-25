#!/usr/bin/env bash
# Usage: bash src/tests/rust/class-factory.sh BUILD OUT
# ChClassFactory.h with classes of its own, against a shared Chrono_core build: the
# registry, the casting map by class name and by std::type_index, and the archives that
# create objects through the factory.
#
# Headerless class-factory.csv; the first column is the kind:
#   class: name, typeid name, version, is_polymorphic, is_default_constructible,
#          is_abstract, has_ArchiveInConstructor, has_ArchiveIn, has_ArchiveOutConstructor,
#          has_ArchiveOut, has_GetTag
#   step: step, action (register, unregister or none), class name and typeid name of the
#         registration, what is asked (a class name or a typeid name), 1 if it is a type,
#         whether it is registered, and the tag name of the type
#   refused: call, class, and the exception text ("~" stands for a line feed)
#   cast: from, 1 if from is a pointer type, to, 1 if to is a pointer type, 1 if to is from
#         or a base class of it (the result is the static_cast, for a raw and a shared
#         pointer), and 1 if the result is the pointer given (always, if to is no base)
#   upcast: from, typeid name of the pointer, to, typeid name of the pointer
#   json: case, line index, the line of a ChArchiveOutJSON text (tabs kept)
#   binary: case and the ChArchiveOutBinary stream in hexadecimal
#   ascii: case, line index, the line of a ChArchiveOutASCII text
#   input: case, call (pointer: archive_in >> CHNVP(p) of a pointer to the class; or the
#          factory function), class, json or binary, and the document in hexadecimal
#   read: case, "ok" or the exception text, and the numbers of the object that was read
# The cases "NAME" write a shared pointer "p" to the object; "NAME.archive_out" and
# "NAME.archive_out_constructor" call the factory with the object. The typeid names are
# those of GCC and Clang. A pointer to a class without ArchiveIn cannot be read: the
# reader does not compile for it (ChArchive.h:180), so WriteOnly is read by the factory only.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/class-factory.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <algorithm>
#include <cstdio>
#include <functional>
#include <memory>
#include <sstream>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChMarker.h"
#include "chrono/serialization/ChArchiveASCII.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"

namespace chrono {

// An abstract base class.
class Shape {
  public:
    virtual ~Shape() {}
    virtual double Area() const = 0;
    void ArchiveOut(ChArchiveOut& a) {
        a.VersionWrite<Shape>();
        a << CHNVP(m_id, "id");
    }
    void ArchiveIn(ChArchiveIn& a) {
        a.VersionRead<Shape>();
        a >> CHNVP(m_id, "id");
    }
    int m_id = 1;
};
// A default constructor and a class version.
class Square : public Shape {
  public:
    double Area() const override { return m_side * m_side; }
    void ArchiveOut(ChArchiveOut& a) {
        a.VersionWrite<Square>();
        Shape::ArchiveOut(a);
        a << CHNVP(m_side, "side");
    }
    void ArchiveIn(ChArchiveIn& a) {
        a.VersionRead<Square>();
        Shape::ArchiveIn(a);
        a >> CHNVP(m_side, "side");
    }
    double m_side = 0.5;
};
// The constructor takes a parameter, which the archive holds.
class Disk : public Shape {
  public:
    Disk(double radius) : m_radius(radius) {}
    double Area() const override { return m_radius; }
    void ArchiveOutConstructor(ChArchiveOut& a) { a << CHNVP(m_radius, "radius"); }
    static void* ArchiveInConstructor(ChArchiveIn& a) {
        double radius;
        a >> CHNVP(radius, "radius");
        return new Disk(radius);
    }
    void ArchiveOut(ChArchiveOut& a) {
        a.VersionWrite<Disk>();
        Shape::ArchiveOut(a);
        a << CHNVP(m_scale, "scale");
    }
    void ArchiveIn(ChArchiveIn& a) {
        a.VersionRead<Disk>();
        Shape::ArchiveIn(a);
        a >> CHNVP(m_scale, "scale");
    }
    double m_radius;
    double m_scale = 0.25;
};
// Neither a default constructor nor an archive constructor.
class Fixed : public Shape {
  public:
    Fixed(int k) : m_k(k) {}
    double Area() const override { return m_k; }
    void ArchiveOut(ChArchiveOut& a) { a << CHNVP(m_k, "k"); }
    void ArchiveIn(ChArchiveIn& a) { a >> CHNVP(m_k, "k"); }
    int m_k;
};
// No archive functions at all.
class Plain {
  public:
    virtual ~Plain() {}
    int m_n = 6;
};
// ArchiveOut without ArchiveIn, and the reverse.
class WriteOnly {
  public:
    virtual ~WriteOnly() {}
    void ArchiveOut(ChArchiveOut& a) { a << CHNVP(m_n, "n"); }
    int GetTag() const { return -1; }
    int m_n = 4;
};
class ReadOnly {
  public:
    virtual ~ReadOnly() {}
    void ArchiveIn(ChArchiveIn& a) { a >> CHNVP(m_n, "n"); }
    int m_n = 5;
};
// A Disk by value (without its constructor parameter) and pointers to shapes.
class Holder {
  public:
    virtual ~Holder() {}
    void ArchiveOut(ChArchiveOut& a) {
        a << CHNVP(m_disk, "disk");
        a << CHNVP(m_first, "first");
        a << CHNVP(m_again, "again");
    }
    void ArchiveIn(ChArchiveIn& a) {
        a >> CHNVP(m_disk, "disk");
        a >> CHNVP(m_first, "first");
        a >> CHNVP(m_again, "again");
    }
    Disk m_disk = Disk(2.5);
    std::shared_ptr<Shape> m_first;
    Shape* m_again = nullptr;
};
// Multiple inheritance: the second base has another address.
class Root {
  public:
    virtual ~Root() {}
    double m_r = 1;
};
class Second : public Root {
  public:
    double m_s = 2;
};
class Both : public Square, public Second {};
// Registered in main only.
class Late1 {};
class Late2 {};
class Late3 {};

CH_FACTORY_REGISTER(Shape)
CH_FACTORY_REGISTER(Square)
CH_FACTORY_REGISTER(Disk)
CH_FACTORY_REGISTER(Fixed)
CH_FACTORY_REGISTER(Plain)
CH_FACTORY_REGISTER(WriteOnly)
CH_FACTORY_REGISTER(ReadOnly)
CH_FACTORY_REGISTER(Holder)
CH_UPCASTING(Square, Shape)
CH_UPCASTING(Disk, Shape)
CH_UPCASTING(Both, Square)
CH_UPCASTING(Both, Second)
CH_UPCASTING_SANITIZED(Second, Root, Second_Root_tag)
CH_CLASS_VERSION(Square, 3)

}  // namespace chrono
using namespace chrono;

static std::string flat(std::string s) {
    std::replace(s.begin(), s.end(), '\n', '~');
    return s;
}

template <class T>
static void klass(const char* name) {
    auto* c = ChClassFactory::GetClass(name);
    std::printf("class,%s,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", c->get_tag_name().c_str(), c->get_type_index().name(),
                class_factory::ChClassVersion<T>::version, c->is_polymorphic(), c->is_default_constructible(),
                c->is_abstract(), c->has_ArchiveInConstructor(), c->has_ArchiveIn(), c->has_ArchiveOutConstructor(),
                c->has_ArchiveOut(), c->has_GetTag());
}

static int step = 0;
static void ask(const char* action, const char* name, const std::type_index& type) {
    for (const char* n : {"A", "B", "C"})
        std::printf("step,%d,%s,%s,%s,%s,0,%d,\n", step, action, name, type.name(), n, ChClassFactory::IsClassRegistered(std::string(n)));
    for (std::type_index t : {std::type_index(typeid(Late1)), std::type_index(typeid(Late2)), std::type_index(typeid(Late3))}) {
        bool is = ChClassFactory::IsClassRegistered(t);
        std::printf("step,%d,%s,%s,%s,%s,1,%d,%s\n", step, action, name, type.name(), t.name(), is,
                    is ? ChClassFactory::GetClassTagName(t).c_str() : "");
    }
    ++step;
}
template <class T>
static ChClassRegistration<T>* enroll(const char* name) {
    auto* r = new ChClassRegistration<T>(name);
    ask("register", name, typeid(T));
    return r;
}
template <class T>
static void withdraw(ChClassRegistration<T>* r) {
    std::string name = r->get_tag_name();
    delete r;  // ~ChClassRegistration calls ClassUnregister
    ask("unregister", name.c_str(), typeid(T));
}

static void refused(const char* call, const char* name, std::function<void()> f) {
    std::string text = "no exception";
    try {
        f();
    } catch (const std::exception& e) {
        text = e.what();
    } catch (const std::string& e) {  // _create throws a string
        text = e;
    }
    std::printf("refused,%s,%s,%s\n", call, name, flat(text).c_str());
}

template <class From, class To>
static void upcast(const char* from, const char* to) {
    std::printf("upcast,%s,%s,%s,%s\n", from, typeid(From*).name(), to, typeid(To*).name());
}

// All forms of ChCastingMap::Convert; `expected` is the static_cast.
template <class From, class To>
static void cast(const char* from, const char* to, std::shared_ptr<From> object, To* expected) {
    void* raw = getVoidPointer<From>(object.get());
    std::shared_ptr<void> shared(object, raw);
    std::type_index f = typeid(From*), t = typeid(To*);
    void* r[4] = {ChCastingMap::Convert(std::string(from), std::string(to), raw), ChCastingMap::Convert(std::string(from), t, raw),
                  ChCastingMap::Convert(f, std::string(to), raw), ChCastingMap::Convert(f, t, raw)};
    std::shared_ptr<void> s[4] = {
        ChCastingMap::Convert(std::string(from), std::string(to), shared), ChCastingMap::Convert(std::string(from), t, shared),
        ChCastingMap::Convert(f, std::string(to), shared), ChCastingMap::Convert(f, t, shared)};
    for (int k = 0; k < 4; ++k) {
        bool is_f = k >= 2, is_t = k % 2;
        if (r[k] != s[k].get() || s[k].owner_before(shared) || shared.owner_before(s[k]))
            throw std::logic_error("raw and shared conversion differ");
        bool base = std::is_base_of<To, From>::value;
        if (r[k] != (base ? static_cast<void*>(expected) : raw))
            throw std::logic_error("unexpected conversion");
        std::printf("cast,%s,%d,%s,%d,%d,%d\n", is_f ? f.name() : from, is_f, is_t ? t.name() : to, is_t, base, r[k] == raw);
    }
}

static void lines(const char* kind, const std::string& name, const std::string& text) {
    std::istringstream in(text);
    std::string line;
    for (int k = 0; std::getline(in, line); ++k)
        std::printf("%s,%s,%d,%s\n", kind, name.c_str(), k, line.c_str());
}
static void hex(const std::string& name, const std::string& bytes) {
    std::printf("binary,%s,", name.c_str());
    for (unsigned char c : bytes)
        std::printf("%02x", c);
    std::printf("\n");
}
static void write(const std::string& name, std::function<void(ChArchiveOut&)> f) {
    std::ostringstream json, binary, ascii;
    {
        ChArchiveOutJSON a(json);
        f(a);
    }
    {
        ChArchiveOutBinary a(binary);
        f(a);
    }
    {
        ChArchiveOutASCII a(ascii);
        f(a);
    }
    lines("json", name, json.str());
    hex(name, binary.str());
    lines("ascii", name, ascii.str());
}
template <class T>
static void object(const std::string& name, std::shared_ptr<T> p) {
    write(name, [&](ChArchiveOut& a) { a << CHNVP(p, "p"); });
    write(name + ".archive_out", [&](ChArchiveOut& a) { ChClassFactory::archive_out(name, a, p.get()); });
    write(name + ".archive_out_constructor",
          [&](ChArchiveOut& a) { ChClassFactory::archive_out_constructor(name, a, p.get()); });
}

static void numbers(Shape* s) {
    if (auto* q = dynamic_cast<Square*>(s))
        std::printf(",Square,%d,%.17g\n", q->m_id, q->m_side);
    else if (auto* d = dynamic_cast<Disk*>(s))
        std::printf(",Disk,%.17g,%d,%.17g\n", d->m_radius, d->m_id, d->m_scale);
    else
        std::printf(",null\n");
}
static void numbers(WriteOnly* w) { std::printf(",WriteOnly,%d\n", w->m_n); }
static void numbers(ReadOnly* w) { std::printf(",ReadOnly,%d\n", w->m_n); }
static void numbers(Fixed* f) { std::printf(",Fixed,%d\n", f->m_k); }
static void numbers(Holder* h) {
    std::printf(",Holder,%.17g,%d,%.17g,%d", h->m_disk.m_radius, h->m_disk.m_id, h->m_disk.m_scale, h->m_again == h->m_first.get());
    numbers(h->m_first.get());
}

template <class T>
static void read(const char* name, std::function<void(T*&)> f) {
    T* p = nullptr;
    std::string text = "ok";
    try {
        f(p);
    } catch (const std::exception& e) {
        text = e.what();
    } catch (const std::string& e) {
        text = e;
    }
    std::printf("read,%s,%s", name, flat(text).c_str());
    if (text == "ok")
        numbers(p);
    else
        std::printf("\n");
}
static void input(const char* name, const char* call, const char* type, const char* format, const std::string& bytes) {
    std::printf("input,%s,%s,%s,%s,", name, call, type, format);
    for (unsigned char c : bytes)
        std::printf("%02x", c);
    std::printf("\n");
}
// archive_in >> CHNVP(p) of a pointer to T, which is registered.
template <class T>
static void document(const char* name, const std::string& text) {
    input(name, "pointer", ChClassFactory::GetClassTagName(typeid(T)).c_str(), "json", text);
    read<T>(name, [&](T*& p) {
        std::istringstream in(text);
        ChArchiveInJSON a(in);
        a >> CHNVP(p, "p");
    });
}
template <class T, class S>
static void stream(const char* name, std::shared_ptr<S> q) {
    std::stringstream s;
    {
        ChArchiveOutBinary a(s);
        a << CHNVP(q, "p");
    }
    input(name, "pointer", ChClassFactory::GetClassTagName(typeid(T)).c_str(), "binary", s.str());
    read<T>(name, [&](T*& p) {
        ChArchiveInBinary a(s);
        a >> CHNVP(p, "p");
    });
}

int main() {
    klass<Shape>("Shape");
    klass<Square>("Square");
    klass<Disk>("Disk");
    klass<Fixed>("Fixed");
    klass<Plain>("Plain");
    klass<WriteOnly>("WriteOnly");
    klass<ReadOnly>("ReadOnly");
    klass<Holder>("Holder");

    // The registry. The registration A of Late1 is not withdrawn: once A is unregistered,
    // its destructor reads through a null pointer (ChClassFactory.h:305).
    ask("none", "", typeid(void));
    enroll<Late1>("A");
    withdraw(enroll<Late2>("A"));
    auto* b = enroll<Late3>("B");
    auto* c = enroll<Late3>("C");
    withdraw(b);
    withdraw(c);

    std::istringstream empty("{}");
    ChArchiveInJSON in(empty);
    std::ostringstream sink;
    ChArchiveOutJSON out(sink);
    Square square;
    Square* made = nullptr;
    for (const char* n : {"NoSuchClass", "square", ""}) {
        refused("create", n, [&] { ChClassFactory::create(n, &made); });
        refused("archive_in_create", n, [&] { ChClassFactory::create(n, in, &made); });
        refused("archive_in", n, [&] { ChClassFactory::archive_in(n, in, &square); });
        refused("archive_out", n, [&] { ChClassFactory::archive_out(n, out, &square); });
        refused("archive_out_constructor", n, [&] { ChClassFactory::archive_out_constructor(n, out, &square); });
    }
    refused("tag_name", typeid(Both).name(), [&] { ChClassFactory::GetClassTagName(typeid(Both)); });
    Fixed* fixed_made = nullptr;
    Disk* disk_made = nullptr;
    Shape* shape_made = nullptr;
    refused("create", "Fixed", [&] { ChClassFactory::create("Fixed", &fixed_made); });
    refused("archive_in_create", "Fixed", [&] { ChClassFactory::create("Fixed", in, &fixed_made); });
    refused("create", "Shape", [&] { ChClassFactory::create("Shape", &shape_made); });
    refused("create", "Disk", [&] { ChClassFactory::create("Disk", &disk_made); });
    refused("archive_in_create", "Disk", [&] { ChClassFactory::create("Disk", in, &disk_made); });

    upcast<Square, Shape>("Square", "Shape");
    upcast<Disk, Shape>("Disk", "Shape");
    upcast<Both, Square>("Both", "Square");
    upcast<Both, Second>("Both", "Second");
    upcast<Second, Root>("Second", "Root");
    upcast<ChBody, ChPhysicsItem>("ChBody", "ChPhysicsItem");
    upcast<ChBodyEasySphere, ChBody>("ChBodyEasySphere", "ChBody");
    upcast<ChMarker, ChFrameMoving<double>>("ChMarker", "ChFrameMoving<double>");
    auto both = std::make_shared<Both>();
    cast<Both, Square>("Both", "Square", both, both.get());
    cast<Both, Second>("Both", "Second", both, both.get());
    cast<Both, Shape>("Both", "Shape", both, both.get());
    cast<Both, Root>("Both", "Root", both, both.get());
    cast<Both, Both>("Both", "Both", both, both.get());
    cast<Second, Shape>("Second", "Shape", std::shared_ptr<Second>(both), static_cast<Shape*>(both.get()));  // not a base
    cast<Square, Both>("Square", "Both", std::shared_ptr<Square>(both), both.get());                       // a downcast
    cast<Late1, Late2>("Late1", "Late2", std::make_shared<Late1>(), static_cast<Late2*>(nullptr));         // unknown types
    auto sphere = std::make_shared<ChBodyEasySphere>(.4, 1500, false, false);
    cast<ChBodyEasySphere, ChPhysicsItem>("ChBodyEasySphere", "ChPhysicsItem", sphere, sphere.get());
    cast<ChBodyEasySphere, ChContactable>("ChBodyEasySphere", "ChContactable", sphere, sphere.get());
    auto marker = std::make_shared<ChMarker>();
    cast<ChMarker, ChFrameMoving<double>>("ChMarker", "ChFrameMoving<double>", marker, marker.get());

    object("Square", std::make_shared<Square>());
    auto disk = std::make_shared<Disk>(1.5);
    object("Disk", disk);
    object("Fixed", std::make_shared<Fixed>(7));
    object("Plain", std::make_shared<Plain>());
    object("WriteOnly", std::make_shared<WriteOnly>());
    object("ReadOnly", std::make_shared<ReadOnly>());
    auto holder = std::make_shared<Holder>();
    holder->m_first = disk;
    holder->m_again = disk.get();
    object("Holder", holder);

    const std::string head = "{\"p\":{\"_object_ID\":5,", square_text = "\"_version_Square\":3,\"_version_Shape\":0,\"id\":8,\"side\":0.75}}",
                      disk_text = "\"_version_Disk\":0,\"_version_Shape\":0,\"id\":9,\"scale\":-2}}";
    document<Shape>("square", head + "\"_type\":\"Square\"," + square_text);
    document<Shape>("disk", head + "\"_type\":\"Disk\",\"radius\":3.5," + disk_text);
    document<Shape>("disk-without-radius", head + "\"_type\":\"Disk\"," + disk_text);
    document<Shape>("fixed", head + "\"_type\":\"Fixed\",\"k\":2}}");
    document<Shape>("abstract", head + "\"_type\":\"Shape\",\"_version_Shape\":0,\"id\":2}}");
    document<Shape>("unknown-abstract", head + "\"_type\":\"NoSuchClass\"," + square_text);
    document<Square>("unknown-default", head + "\"_type\":\"NoSuchClass\"," + square_text);
    document<Disk>("unknown-constructor", head + "\"_type\":\"NoSuchClass\",\"radius\":3.5," + disk_text);
    document<Fixed>("unknown-fixed", head + "\"_type\":\"NoSuchClass\",\"k\":2}}");
    document<ReadOnly>("read-only", head + "\"_type\":\"ReadOnly\",\"n\":99}}");
    document<Holder>("holder",
                     head + "\"_type\":\"Holder\",\"disk\":{\"_version_Disk\":0,\"_version_Shape\":0,\"id\":3,\"scale\":4},"
                            "\"first\":{\"_type\":\"Disk\",\"_object_ID\":6,\"radius\":3.5,\"id\":9,\"scale\":-2},"
                            "\"again\":{\"_type\":\"Disk\",\"_reference_ID\":6}}}");
    stream<Shape>("binary-square", std::make_shared<Square>());
    stream<Shape>("binary-disk", disk);
    stream<Shape>("binary-fixed", std::make_shared<Fixed>(7));
    stream<Holder>("binary-holder", holder);
    // ArchiveIn and the archive constructor called through the factory: a level of members.
    auto level = [](const std::string& text) { return "{" + text.substr(0, text.size() - 1); };
    auto open = [](const char* name, const char* call, const char* type, const std::string& text) {
        input(name, call, type, "json", text);
        return std::istringstream(text);
    };
    {
        auto s = open("archive_in-square", "archive_in", "Square", level(square_text));
        ChArchiveInJSON a(s);
        read<Shape>("archive_in-square", [&](Shape*& p) {
            auto* q = new Square;
            ChClassFactory::archive_in("Square", a, q);
            p = q;
        });
    }
    {
        auto s = open("archive_in-disk", "archive_in", "Disk", level("\"radius\":3.5," + disk_text));
        ChArchiveInJSON a(s);
        read<Shape>("archive_in-disk", [&](Shape*& p) {
            auto* q = new Disk(1.5);
            ChClassFactory::archive_in("Disk", a, q);
            p = q;
        });
    }
    {
        auto s = open("archive_in_create-disk", "archive_in_create", "Disk", level("\"radius\":3.5," + disk_text));
        ChArchiveInJSON a(s);
        read<Shape>("archive_in_create-disk", [&](Shape*& p) { ChClassFactory::create("Disk", a, &p); });
    }
    {
        auto s = open("archive_in_create-square", "archive_in_create", "Square", level(square_text));
        ChArchiveInJSON a(s);
        read<Shape>("archive_in_create-square", [&](Shape*& p) { ChClassFactory::create("Square", a, &p); });
    }
    input("create-square", "create", "Square", "json", "");
    read<Shape>("create-square", [&](Shape*& p) { ChClassFactory::create("Square", &p); });
    {
        auto s = open("archive_in-write-only", "archive_in", "WriteOnly", "{\"n\":99}");
        ChArchiveInJSON a(s);
        read<WriteOnly>("archive_in-write-only", [&](WriteOnly*& p) {
            p = new WriteOnly;
            ChClassFactory::archive_in("WriteOnly", a, p);
        });
    }
    {
        auto s = open("archive_in-read-only", "archive_in", "ReadOnly", "{\"n\":99}");
        ChArchiveInJSON a(s);
        read<ReadOnly>("archive_in-read-only", [&](ReadOnly*& p) {
            p = new ReadOnly;
            ChClassFactory::archive_in("ReadOnly", a, p);
        });
    }
}
CPP

"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" "$tmp/probe.cpp" -L"$build/lib" -lChrono_core \
    -Wl,-rpath,"$build/lib" -o "$tmp/probe"
"$tmp/probe" > "$tmp/class-factory.csv"
cp "$tmp/class-factory.csv" "$out/class-factory.csv"
