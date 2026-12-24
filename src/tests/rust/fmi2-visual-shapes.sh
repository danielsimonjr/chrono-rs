#!/usr/bin/env bash
# Usage: bash src/tests/rust/fmi2-visual-shapes.sh BUILD OUT
# ChOutputFMU and FmuChronoComponentBase::AddFmuVisualShapes of
# chrono_fmi/fmi2/ChFmuForgeExport.h, compiled from the header with the
# fmu-forge sources (FMU_FORGE_DIR, default the submodule) against a shared
# Chrono_core build; the FMI module need not be enabled.
#
# The compiled AddFmuVisualShapes throws for every Chrono shape: ChOutputFMU
# writes the class version as a continuous Integer (ChArchive.cpp:50), which
# fmu-forge refuses. The "visual" cases therefore use stand-in shapes, each a
# subclass of a Chrono shape class with an empty ArchiveOut, so the real
# function runs to its end (the "visual-real" case keeps a real box and
# records the throw, also with SetUseVersions(false) in "visual-unversioned"). The stand-in of ChVisualShapeCone is a shape type the
# function does not know.
#
# Headerless fmi2-visual-shapes.csv, first column the case:
#   item: index, name, identifier, custom name, shape count (-1: no visual
#         model), x, y, z, e0, e1, e2, e3 of GetVisualModelFrame
#   shape: item index, shape class, x, y, z, e0, e1, e2, e3 of the shape frame
#   var: the description rows of chrono_rs::fmi3::Description::rows (index,
#        name, value reference, type, causality, variability, initial, unit,
#        start, derivative, description) of the exported modelDescription.xml
#   move: item index, then the moved visual model frame (7 numbers)
#   value: name, the value of the getter after the move, then the value of
#          GetVisualModelFrame() * shape frame after the move
#   get: name and value of each variable of the archive case through the getter
#        of its type (a String may hold commas: the value is the rest of the row)
#   reject: the message of the exception
#   member: shape class, variable name, archive type, causality and variability
#           (the ChCausalityType and ChVariabilityType values) and the value of
#           each scalar member that ChOutputFMU without class versions receives
#           from the ArchiveOut of a real shape ("members" case)
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
forge=${FMU_FORGE_DIR:-$(setting FMU_FORGE_DIR)}
forge=${forge:-$root/src/chrono_thirdparty/fmu-forge}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fmi2-visual-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "chrono_fmi/fmi2/ChFmuForgeExport.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/assets/ChVisualShapeCone.h"
using namespace chrono;
using namespace chrono::fmi2;
using V = FmuVariable;
static void logger(fmi2ComponentEnvironment, fmi2String, fmi2Status, fmi2String, fmi2String, ...) {}
static fmi2CallbackFunctions callbacks{logger, nullptr, nullptr, nullptr, nullptr};
struct Probe : public FmuChronoComponentBase {
    Probe() : FmuChronoComponentBase("probe", fmi2CoSimulation, FMU_GUID, "file:///tmp", &callbacks, fmi2False, fmi2False) {}
    bool is_cosimulation_available() const override { return true; }
    bool is_modelexchange_available() const override { return false; }
    ChOutputFMU& serializer() { return variables_serializer; }
    double real(const std::string& name) {
        for (auto& v : GetScalarVariables())
            if (v.GetName() == name) {
                fmi2ValueReference vr = v.GetValueReference();
                double x = 0;
                fmi2GetVariable(&vr, 1, &x, V::Type::Real);
                return x;
            }
        return 0;
    }
    // Every variable through the getter of its type, in the order of the description.
    void values(const std::string& name) {
        for (auto& v : GetScalarVariables()) {
            fmi2ValueReference vr = v.GetValueReference();
            std::printf("%s,get,%s,", name.c_str(), v.GetName().c_str());
            if (v.GetType() == V::Type::Real) {
                double x = 0;
                fmi2GetVariable(&vr, 1, &x, V::Type::Real);
                std::printf("%.17g\n", x);
            } else if (v.GetType() == V::Type::String) {
                fmi2String x = nullptr;
                fmi2GetVariable(&vr, 1, &x, V::Type::String);
                std::printf("%s\n", x);
            } else {
                fmi2Integer x = 0;
                fmi2GetVariable(&vr, 1, &x, v.GetType());
                std::printf("%d\n", x);
            }
        }
    }
};
fmu_forge::fmi2::FmuComponentBase* fmu_forge::fmi2::fmi2InstantiateIMPL(fmi2String, fmi2Type, fmi2String, fmi2String,
                                                                        const fmi2CallbackFunctions*, fmi2Boolean, fmi2Boolean) {
    return nullptr;
}
// Stand-in shapes: the Chrono class with no archive members.
#define STAND_IN(T) struct T##Stub : public T { void ArchiveOut(ChArchiveOut&) override {} };
STAND_IN(ChVisualShapeBox) STAND_IN(ChVisualShapeSphere) STAND_IN(ChVisualShapeCylinder) STAND_IN(ChVisualShapeCapsule)
STAND_IN(ChVisualShapeEllipsoid) STAND_IN(ChVisualShapeBarrel) STAND_IN(ChVisualShapeLine) STAND_IN(ChVisualShapePath)
STAND_IN(ChVisualShapeTriangleMesh) STAND_IN(ChVisualShapeSurface) STAND_IN(ChVisualShapeModelFile) STAND_IN(ChGlyphs)
STAND_IN(ChVisualShapeCone)

static void frame(const ChFrame<>& f) {
    std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", f.GetPos().x(), f.GetPos().y(), f.GetPos().z(), f.GetRot().e0(),
                f.GetRot().e1(), f.GetRot().e2(), f.GetRot().e3());
}
static std::string class_of(const std::shared_ptr<ChVisualShape>& s) {
    std::string n = typeid(*s).name();  // e.g. 20ChVisualShapeBoxStub
    size_t a = n.find("Ch"), b = n.rfind("Stub");
    return n.substr(a, b - a);
}

int main(int argc, char** argv) {
    std::string dir = argv[1];
    // The archive members of ChOutputFMU. The members live as long as the probe.
    struct Inner {
        double a = 1.5;
        std::vector<double> list{2, -3.25};
        void ArchiveOut(ChArchiveOut& ar) { ar << CHNVP(a); ar << CHNVP(list); }
    };
    struct Outer {
        double x = 0.125;
        float f = 0.1f;
        bool flag = true;
        int count = -7;
        char letter = 'A';
        unsigned int big = 4000000000u;
        unsigned long wide = 5000000000ul;
        unsigned long long huge = 12345678901234ull;
        std::string label = "tag 7";
        double gain = 2, in = 3;
        Inner inner;
        std::vector<Inner> nested{Inner(), Inner()};
        void ArchiveOut(ChArchiveOut& ar) {
            ar << CHNVP(x);
            ar << CHNVP(f);
            ar << ChNameValue<bool>("flag", flag, 0, ChCausalityType::input, ChVariabilityType::discrete);
            ar << ChNameValue<int>("count", count, 0, ChCausalityType::parameter, ChVariabilityType::fixed);
            ar << ChNameValue<char>("letter", letter, 0, ChCausalityType::local, ChVariabilityType::discrete);
            ar << ChNameValue<unsigned int>("big", big, 0, ChCausalityType::local, ChVariabilityType::tunable);
            ar << ChNameValue<unsigned long>("wide", wide, 0, ChCausalityType::local, ChVariabilityType::discrete);
            ar << ChNameValue<unsigned long long>("huge", huge, 0, ChCausalityType::local, ChVariabilityType::constant);
            ar << ChNameValue<std::string>("label", label, 0, ChCausalityType::parameter, ChVariabilityType::fixed);
            ar << ChNameValue<double>("gain", gain, 0, ChCausalityType::parameter, ChVariabilityType::tunable);
            ar << ChNameValue<double>("in", in, 0, ChCausalityType::input, ChVariabilityType::continuous);
            ar << CHNVP(inner);
            ar << CHNVP(nested);
        }
    };
    struct BadInt {
        double before = 1;
        int n = 2;
        void ArchiveOut(ChArchiveOut& ar) { ar << CHNVP(before); ar << CHNVP(n); }
    };
    auto run = [&](const std::string& name, const std::function<void(Probe&)>& body) {
        Probe probe;
        try {
            body(probe);
            std::system(("mkdir -p '" + dir + "/" + name + "'").c_str());
            probe.ExportModelDescription(dir + "/" + name);
        } catch (const std::exception& e) {
            std::printf("%s,reject,%s\n", name.c_str(), e.what());
        }
    };
    Outer outer;
    double root_x = -0.5;
    float root_f = 0.25f;
    run("archive", [&](Probe& p) {
        p.serializer() << CHNVP(root_x);
        p.serializer() << CHNVP(outer, "outer");
        p.serializer() << CHNVP(root_f);
        p.values("archive");
    });
    BadInt bad;
    run("archive-integer", [&](Probe& p) { p.serializer() << CHNVP(bad, "bad"); });

    // Visual shapes: bodies, an item without a visual model and a nested assembly.
    ChSystemNSC sys;
    std::vector<std::shared_ptr<ChBody>> bodies;
    std::vector<std::string> custom;
    auto make = [&](const std::string& name, const std::string& custom_name, ChVector3d pos, ChQuaternion<> rot) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetName(name);
        b->SetPos(pos);
        b->SetRot(rot);
        bodies.push_back(b);
        custom.push_back(custom_name);
        return b;
    };
    auto q = [](double angle, ChVector3d axis) { return QuatFromAngleAxis(angle, axis); };
    auto crate = make("crate", "", ChVector3d(1, 2, 3), q(0.3, ChVector3d(0, 0, 1)));
    crate->AddVisualShape(chrono_types::make_shared<ChVisualShapeBoxStub>(), ChFrame<>(ChVector3d(0.5, 0, 0)));
    crate->AddVisualShape(chrono_types::make_shared<ChVisualShapeSphereStub>(), ChFrame<>(ChVector3d(0, 0.25, -1), q(1.1, ChVector3d(1, 1, 0).GetNormalized())));
    auto plain = make("", "", ChVector3d(-4, 0.5, 0), q(-2.0, ChVector3d(0, 1, 0)));
    plain->AddVisualShape(chrono_types::make_shared<ChVisualShapeCylinderStub>(), ChFrame<>(ChVector3d(0, 0, 0.75)));
    plain->AddVisualShape(chrono_types::make_shared<ChVisualShapeConeStub>());
    auto tagged = make("", "wheel", ChVector3d(0, -1, 2), QUNIT);
    for (auto s : std::vector<std::shared_ptr<ChVisualShape>>{
             chrono_types::make_shared<ChVisualShapeCapsuleStub>(), chrono_types::make_shared<ChVisualShapeEllipsoidStub>(),
             chrono_types::make_shared<ChVisualShapeBarrelStub>(), chrono_types::make_shared<ChVisualShapeLineStub>(),
             chrono_types::make_shared<ChVisualShapePathStub>(), chrono_types::make_shared<ChVisualShapeTriangleMeshStub>(),
             chrono_types::make_shared<ChVisualShapeSurfaceStub>(), chrono_types::make_shared<ChVisualShapeModelFileStub>(),
             chrono_types::make_shared<ChGlyphsStub>()})
        tagged->AddVisualShape(s, ChFrame<>(ChVector3d(0.1, 0.2, 0.3), q(0.7, ChVector3d(0, 0, 1))));
    auto bare = make("bare", "ignored", ChVector3d(9, 9, 9), QUNIT);  // no visual model
    for (auto& b : bodies)
        sys.AddBody(b);
    auto describe = [&](const std::string& name) {
        for (size_t i = 0; i < bodies.size(); ++i) {
            auto& b = bodies[i];
            auto model = b->GetVisualModel();
            std::printf("%s,item,%zu,%s,%d,%s,%d", name.c_str(), i, b->GetName().c_str(), b->GetIdentifier(), custom[i].c_str(),
                        model ? (int)model->GetNumShapes() : -1);
            frame(b->GetVisualModelFrame());
            std::printf("\n");
            if (model)
                for (auto& inst : model->GetShapeInstances()) {
                    std::printf("%s,shape,%zu,%s", name.c_str(), i, class_of(inst.shape).c_str());
                    frame(inst.frame);
                    std::printf("\n");
                }
        }
    };
    auto move = [&](const std::string& name, Probe& p) {
        bodies[0]->SetPos(ChVector3d(10, -2, 0.5));
        bodies[0]->SetRot(q(-0.9, ChVector3d(0, 1, 0)));
        bodies[1]->SetPos(ChVector3d(0, 0, 0));
        bodies[2]->SetRot(q(2.5, ChVector3d(1, 0, 0)));
        for (size_t i = 0; i < 3; ++i) {
            std::printf("%s,move,%zu", name.c_str(), i);
            frame(bodies[i]->GetVisualModelFrame());
            std::printf("\n");
        }
        int k = 0;
        for (size_t i = 0; i < bodies.size(); ++i) {
            auto model = bodies[i]->GetVisualModel();
            if (!model)
                continue;
            for (auto& inst : model->GetShapeInstances()) {
                ChFrame<> now = bodies[i]->GetVisualModelFrame() * inst.frame;
                std::string base = "VISUALIZER[" + std::to_string(k++) + "].frame.";
                const char* parts[] = {"pos.x", "pos.y", "pos.z", "rot.e0", "rot.e1", "rot.e2", "rot.e3"};
                double want[] = {now.GetPos().x(), now.GetPos().y(), now.GetPos().z(), now.GetRot().e0(),
                                 now.GetRot().e1(), now.GetRot().e2(), now.GetRot().e3()};
                for (int j = 0; j < 7; ++j)
                    std::printf("%s,value,%s,%.17g,%.17g\n", name.c_str(), (base + parts[j]).c_str(), p.real(base + parts[j]), want[j]);
            }
        }
    };
    describe("visual");
    run("visual", [&](Probe& p) {
        for (size_t i = 0; i < bodies.size(); ++i)
            p.AddFmuVisualShapes(*bodies[i], custom[i]);
        move("visual", p);
    });
    // The real shape class throws.
    auto real = chrono_types::make_shared<ChBody>();
    real->SetName("real");
    real->AddVisualShape(chrono_types::make_shared<ChVisualShapeBox>(1, 2, 3));
    run("visual-real", [&](Probe& p) { p.AddFmuVisualShapes(*real); });
    // Without class versions (ChArchive.h:902) the call still throws: the first shape member, is_visible, is a
    // continuous Boolean.
    run("visual-unversioned", [&](Probe& p) {
        p.serializer().SetUseVersions(false);
        p.AddFmuVisualShapes(*real);
    });
    // The members that ChOutputFMU would write for each real shape, through a recording ChOutputFMU without class
    // versions: name, type, causality, variability and value of each scalar.
    struct Recorder : public ChOutputFMU {
        using ChOutputFMU::ChOutputFMU;
        std::string cls;
        void row(const char* type, const std::string& name, ChCausalityType c, ChVariabilityType v, const std::string& value) {
            std::printf("members,member,%s,%s,%s,%d,%d,%s\n", cls.c_str(), getCurrentVarName(name).c_str(), type, (int)c,
                        (int)v, value.c_str());
            ++nitems.top();
        }
        static std::string real(double x) { char t[40]; std::snprintf(t, sizeof t, "%.17g", x); return t; }
        void out(ChNameValue<bool> b) override { row("Boolean", b.name(), b.GetCausality(), b.GetVariability(), b.value() ? "1" : "0"); }
        void out(ChNameValue<int> b) override { row("Integer", b.name(), b.GetCausality(), b.GetVariability(), std::to_string(b.value())); }
        void out(ChNameValue<double> b) override { row("Real", b.name(), b.GetCausality(), b.GetVariability(), real(b.value())); }
        void out(ChNameValue<float> b) override { row("Float", b.name(), b.GetCausality(), b.GetVariability(), real(b.value())); }
        void out(ChNameValue<char> b) override { row("Char", b.name(), b.GetCausality(), b.GetVariability(), std::to_string((int)b.value())); }
        void out(ChNameValue<unsigned int> b) override { row("Unsigned", b.name(), b.GetCausality(), b.GetVariability(), std::to_string(b.value())); }
        void out(ChNameValue<std::string> b) override { row("String", b.name(), b.GetCausality(), b.GetVariability(), b.value()); }
        void out(ChNameValue<unsigned long> b) override { row("UnsignedLong", b.name(), b.GetCausality(), b.GetVariability(), std::to_string(b.value())); }
        void out(ChNameValue<unsigned long long> b) override { row("UnsignedLong", b.name(), b.GetCausality(), b.GetVariability(), std::to_string(b.value())); }
        void out(ChNameValue<ChEnumMapperBase> b) override { row("Enum", b.name(), b.GetCausality(), b.GetVariability(), b.value().GetValueAsString()); }
    };
    auto hidden = chrono_types::make_shared<ChVisualShapeBox>(0.5, 1.25, 4);
    hidden->SetVisible(false);
    hidden->SetMutable(true);
    hidden->SetDoubleFaced(true);
    std::vector<std::pair<std::string, std::shared_ptr<ChVisualShape>>> shapes{
        {"ChVisualShapeBox", chrono_types::make_shared<ChVisualShapeBox>(1, 2, 3)},
        {"ChVisualShapeBox", hidden},
        {"ChVisualShapeSphere", chrono_types::make_shared<ChVisualShapeSphere>(0.7)},
        {"ChVisualShapeEllipsoid", chrono_types::make_shared<ChVisualShapeEllipsoid>(1, 2.5, -3)},
        {"ChVisualShapeCylinder", chrono_types::make_shared<ChVisualShapeCylinder>(0.4, 1.5)},
        {"ChVisualShapeCapsule", chrono_types::make_shared<ChVisualShapeCapsule>(0.3, 0.8)},
        {"ChVisualShapeBarrel", chrono_types::make_shared<ChVisualShapeBarrel>(-0.5, 0.75, 1.5, 0.25, -0.125)}};
    for (size_t i = 0; i < shapes.size(); ++i) {
        Probe holder;
        Recorder rec(holder);
        rec.SetUseVersions(false);
        rec.cls = shapes[i].first;
        std::string name = "VISUALIZER[" + std::to_string(i) + "].shape";
        rec << CHNVP(shapes[i].second, name.c_str());
    }
    return argc == 2 ? 0 : 1;
}
CPP

flags=(-std=c++17 -O1 -g0 -DNDEBUG -DFMU_GUID='"probe-guid"' -DFMU_MODEL_IDENTIFIER='"probe"'
       -I"$root/src" -I"$build" -isystem "$eigen" -I"$forge" -I"$forge/fmi2"
       -I"$root/src/chrono_thirdparty/yaml-cpp/include")
"$compiler" "${flags[@]}" "$tmp/probe.cpp" "$forge/fmi2/FmuForgeExport.cpp" -L"$build/lib" -lChrono_core \
    -Wl,-rpath,"$build/lib" -lpthread -ldl -o "$tmp/probe"
mkdir -p "$tmp/xml"
"$tmp/probe" "$tmp/xml" > "$tmp/rows.csv"

python3 - "$tmp/xml" "$tmp/rows.csv" "$out/fmi2-visual-shapes.csv" <<'PY'
import csv, os, sys, xml.etree.ElementTree as ET
def rows(path):
    root = ET.parse(path).getroot()
    out = []
    for i, v in enumerate(root.find("ModelVariables").findall("*"), 1):
        t = v[0]
        ty = t.tag
        out.append(["var", str(i), v.get("name"), v.get("valueReference"), ty, v.get("causality", "local"),
                    v.get("variability", "continuous"), v.get("initial", "none"),
                    t.get("unit", "") if ty == "Real" else "", t.get("start", ""), t.get("derivative", ""),
                    v.get("description", "")])
    return out
probe = [line.rstrip("\n").split(",", 2) for line in open(sys.argv[2])]
with open(sys.argv[3], "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    for case in ["archive", "archive-integer", "visual", "visual-real", "visual-unversioned", "members"]:
        for line in open(sys.argv[2]):
            fields = line.rstrip("\n").split(",")
            if fields[0] == case and fields[1] in ("item", "shape"):
                w.writerow(fields)
        path = os.path.join(sys.argv[1], case, "modelDescription.xml")
        if os.path.exists(path):
            for row in rows(path):
                w.writerow([case] + row)
        for line in open(sys.argv[2]):
            fields = line.rstrip("\n").split(",")
            if fields[0] == case and fields[1] in ("move", "value", "get", "member"):
                w.writerow(fields)
            if fields[0] == case and fields[1] == "reject":
                w.writerow(line.rstrip("\n").split(",", 2))
PY
