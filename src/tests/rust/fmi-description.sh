#!/usr/bin/env bash
# Usage: bash src/tests/rust/fmi-description.sh BUILD OUT
# BUILD is a static Chrono build with CH_ENABLE_MODULE_FMI, CH_ENABLE_MODULE_VEHICLE
# and FMU export (BUILD_SHARED_LIBS=OFF); FMU_FORGE_DIR may point outside the tree.
# The vehicle FMU targets FMU2cs_ForceElementTire, FMU2cs_PathFollowerDriver,
# FMU2me_PathFollowerDriver, FMU2cs_Powertrain and FMU2cs_WheeledVehiclePtrain must
# be built: their modelDescription.xml files are part of the table.
#
# Headerless fmi-description.csv: fixture, then the canonical rows of
# chrono_rs::fmi3::Description::rows: model (version, name, cosim, modex), unit
# (name and eight exponents), var (index, name, value reference, type, causality,
# variability, initial, unit, start, derivative, description), output,
# derivative and unknown (reference, dependencies). A fixture the C++ refuses has
# one row "reject". Model-structure rows are sorted by reference: fmu-forge keeps
# them in unordered maps. The resource prefix of a vehicle FMU start value is cut
# to "resources/".
set -euo pipefail
build=$(realpath "${1:?Provide the static Chrono FMI build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
forge=$(setting FMU_FORGE_DIR)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fmi-description.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

# One probe per standard. Each fixture adds variables through FmuChronoComponentBase
# and exports, or records the refusal of the C++.
cat > "$tmp/probe2.cpp" <<'CPP'
#include <cstdio>
#include <functional>
#include <map>
#include <string>
#include "chrono_fmi/fmi2/ChFmuForgeExport.h"
using namespace chrono;
using namespace chrono::fmi2;
using V = FmuVariable;
static void logger(fmi2ComponentEnvironment, fmi2String, fmi2Status, fmi2String, fmi2String, ...) {}
static fmi2CallbackFunctions callbacks{logger, nullptr, nullptr, nullptr, nullptr};
struct Probe : public FmuChronoComponentBase {
    Probe() : FmuChronoComponentBase("probe", fmi2CoSimulation, FMU_GUID, "file:///tmp", &callbacks, fmi2False, fmi2False) {}
    bool is_cosimulation_available() const override { return true; }
    bool is_modelexchange_available() const override { return true; }
    double mass = 2.5, x = 0.5, dx = 0, out = 0, calc = 7;
    int count = 3, flag = 1;
    std::string file = "a,b \"q\"";
    ChVector3d force{1, 2, 3}, v{0, 0, 0}, a{0, 0, 0};
    ChQuaternion<> q{1, 0, 0, 0};
    ChCoordsysd frame{ChVector3d(4, 5, 6), ChQuaternion<>(1, 0, 0, 0)};
    ChFrameMoving<> ref;
    void Full() {
        AddFmuVariable(&mass, "mass", V::Type::Real, "kg", "mass", V::CausalityType::parameter, V::VariabilityType::fixed);
        AddFmuVariable(&count, "count", V::Type::Integer, "1", "count", V::CausalityType::parameter, V::VariabilityType::fixed);
        AddFmuVariable(&flag, "flag", V::Type::Boolean, "1", "flag", V::CausalityType::input, V::VariabilityType::discrete);
        AddFmuVariable(&file, "file", V::Type::String, "1", "file, quoted", V::CausalityType::parameter, V::VariabilityType::fixed);
        AddFmuVecVariable(force, "force", "N", "force", V::CausalityType::input, V::VariabilityType::continuous);
        AddFmuQuatVariable(q, "q", "1", "rotation", V::CausalityType::output, V::VariabilityType::continuous, V::InitialType::exact);
        AddFmuCsysVariable(frame, "frame", "m", "frame", V::CausalityType::output, V::VariabilityType::continuous, V::InitialType::exact);
        AddFmuFrameMovingVariable(ref, "ref", "m", "m/s", "reference", V::CausalityType::input, V::VariabilityType::continuous);
        AddFmuVariable(&x, "x", V::Type::Real, "m", "state", V::CausalityType::local, V::VariabilityType::continuous);
        AddFmuVariable(&dx, "der(x)", V::Type::Real, "m/s", "rate", V::CausalityType::local, V::VariabilityType::continuous);
        AddFmuVecVariable(v, "v", "m/s", "speed", V::CausalityType::local, V::VariabilityType::continuous);
        AddFmuVecVariable(a, "a", "m/s2", "acceleration", V::CausalityType::local, V::VariabilityType::continuous);
        AddFmuVariable(&out, "out", V::Type::Real, "N", "output", V::CausalityType::output, V::VariabilityType::continuous);
        AddFmuVariable(&calc, "calc", V::Type::Real, "m", "calculated", V::CausalityType::calculatedParameter, V::VariabilityType::fixed);
        DeclareStateDerivative("der(x)", "x", {"v"});
        DeclareStateDerivative("a", "v", {"x", "force"});
        DeclareVariableDependencies("out", {"mass", "q"});
        DeclareVariableDependencies("out", {"x"});
        DeclareVariableDependencies("calc", {"mass"});
    }
};
fmu_forge::fmi2::FmuComponentBase* fmu_forge::fmi2::fmi2InstantiateIMPL(fmi2String, fmi2Type, fmi2String, fmi2String,
                                                                        const fmi2CallbackFunctions*, fmi2Boolean, fmi2Boolean) {
    return nullptr;
}
int main(int argc, char** argv) {
    std::map<std::string, std::function<void(Probe&)>> cases = {
        {"fmi2-probe", [](Probe& p) { p.Full(); }},
        {"fmi2-integer-continuous", [](Probe& p) { p.AddFmuVariable(&p.count, "n", V::Type::Integer, "1", "", V::CausalityType::local, V::VariabilityType::continuous); }},
        {"fmi2-input-exact", [](Probe& p) { p.AddFmuVariable(&p.x, "u", V::Type::Real, "1", "", V::CausalityType::input, V::VariabilityType::continuous, V::InitialType::exact); }},
        {"fmi2-constant-parameter", [](Probe& p) { p.AddFmuVariable(&p.x, "c", V::Type::Real, "1", "", V::CausalityType::parameter, V::VariabilityType::constant); }},
        {"fmi2-continuous-parameter", [](Probe& p) { p.AddFmuVariable(&p.x, "c", V::Type::Real, "1", "", V::CausalityType::parameter, V::VariabilityType::continuous); }},
        {"fmi2-unknown-unit", [](Probe& p) { p.AddFmuVariable(&p.x, "c", V::Type::Real, "furlong", "", V::CausalityType::local, V::VariabilityType::continuous); }},
        {"fmi2-duplicate", [](Probe& p) { p.AddFmuVariable(&p.x, "time", V::Type::Real, "s", "", V::CausalityType::local, V::VariabilityType::continuous); }},
        {"fmi2-csys-derivative", [](Probe& p) { p.Full(); p.DeclareStateDerivative("frame", "frame", {}); }},
        {"fmi2-output-without-dependencies", [](Probe& p) { p.AddFmuVariable(&p.out, "o", V::Type::Real, "1", "", V::CausalityType::output, V::VariabilityType::continuous); }},
        {"fmi2-missing-dependency", [](Probe& p) { p.Full(); p.DeclareVariableDependencies("out", {"nothing"}); }},
    };
    for (auto& [name, build] : cases) {
        Probe probe;
        try {
            build(probe);
            std::string dir = std::string(argv[1]) + "/" + name;
            std::system(("mkdir -p '" + dir + "'").c_str());
            probe.ExportModelDescription(dir);
        } catch (const std::exception&) {
            std::printf("%s,reject\n", name.c_str());
        }
    }
    return argc == 2 ? 0 : 1;
}
CPP

cat > "$tmp/probe3.cpp" <<'CPP'
#include <cstdio>
#include <functional>
#include <map>
#include <string>
#include "chrono_fmi/fmi3/ChFmuForgeExport.h"
using namespace chrono;
using namespace chrono::fmi3;
using V = FmuVariable;
static void logger(fmi3InstanceEnvironment, fmi3Status, fmi3String, fmi3String) {}
struct Probe : public FmuChronoComponentBase {
    Probe() : FmuChronoComponentBase(fmu_forge::fmi3::FmuType::COSIMULATION, "probe", FMU_GUID, "file:///tmp", fmi3False, fmi3False, nullptr, logger) {}
    bool is_cosimulation_available() const override { return true; }
    bool is_modelexchange_available() const override { return false; }
    double mass = 2.5, x = 0.5, dx = 0, out = 0, calc = 7;
    int count = 3;
    bool flag = true;
    std::string file = "a,b \"q\"";
    ChVector3d force{1, 2, 3}, v{0, 0, 0}, a{0, 0, 0};
    ChQuaternion<> q{1, 0, 0, 0};
    ChCoordsysd frame{ChVector3d(4, 5, 6), ChQuaternion<>(1, 0, 0, 0)};
    ChFrameMoving<> ref;
    void Full() {
        const auto automatic = V::InitialType::automatic;
        AddFmuVariable(&mass, "mass", V::Type::Float64, "kg", "mass", V::CausalityType::parameter, V::VariabilityType::fixed);
        AddFmuVariable(&count, "count", V::Type::Int32, "1", "count", V::CausalityType::parameter, V::VariabilityType::fixed);
        AddFmuVariable(&flag, "flag", V::Type::Boolean, "1", "flag", V::CausalityType::input, V::VariabilityType::discrete);
        AddFmuVariable(&file, "file", V::Type::String, "1", "file, quoted", V::CausalityType::parameter, V::VariabilityType::fixed);
        AddFmuVecVariable(force, "force", "N", "force", V::CausalityType::input, V::VariabilityType::continuous, automatic);
        AddFmuQuatVariable(q, "q", "1", "rotation", V::CausalityType::output, V::VariabilityType::continuous, V::InitialType::exact);
        AddFmuCsysVariable(frame, "frame", "m", "frame", V::CausalityType::output, V::VariabilityType::continuous, V::InitialType::exact);
        AddFmuFrameMovingVariable(ref, "ref", "m", "m/s", "reference", V::CausalityType::input, V::VariabilityType::continuous, automatic);
        AddFmuVariable(&x, "x", V::Type::Float64, "m", "state", V::CausalityType::local, V::VariabilityType::continuous);
        AddFmuVecVariable(v, "v", "m/s", "speed", V::CausalityType::local, V::VariabilityType::continuous, automatic);
        AddFmuVariable(&out, "out", V::Type::Float64, "N", "output", V::CausalityType::output, V::VariabilityType::continuous);
        AddFmuVariable(&calc, "calc", V::Type::Float64, "m", "calculated", V::CausalityType::calculatedParameter, V::VariabilityType::fixed);
        DeclareVariableDependencies("out", {"mass", "ref"});
        DeclareVariableDependencies("v", {"x"});
        DeclareVariableDependencies("calc", {"mass"});
    }
};
fmu_forge::fmi3::FmuComponentBase* fmu_forge::fmi3::fmi3InstantiateIMPL(fmu_forge::fmi3::FmuType, fmi3String, fmi3String, fmi3String,
                                                                        fmi3Boolean, fmi3Boolean, fmi3InstanceEnvironment,
                                                                        fmi3LogMessageCallback) {
    return nullptr;
}
int main(int argc, char** argv) {
    std::map<std::string, std::function<void(Probe&)>> cases = {
        {"fmi3-probe", [](Probe& p) { p.Full(); }},
        {"fmi3-integer-continuous", [](Probe& p) { p.AddFmuVariable(&p.count, "n", V::Type::Int32, "1", "", V::CausalityType::local, V::VariabilityType::continuous); }},
        {"fmi3-input-approx", [](Probe& p) { p.AddFmuVariable(&p.x, "u", V::Type::Float64, "1", "", V::CausalityType::input, V::VariabilityType::continuous, V::InitialType::approx); }},
        {"fmi3-constant-parameter", [](Probe& p) { p.AddFmuVariable(&p.x, "c", V::Type::Float64, "1", "", V::CausalityType::parameter, V::VariabilityType::constant); }},
        {"fmi3-unknown-unit", [](Probe& p) { p.AddFmuVariable(&p.x, "c", V::Type::Float64, "furlong", "", V::CausalityType::local, V::VariabilityType::continuous); }},
        {"fmi3-duplicate", [](Probe& p) { p.AddFmuVariable(&p.x, "time", V::Type::Float64, "s", "", V::CausalityType::local, V::VariabilityType::continuous); }},
        // ChFmuForgeExport.h defaults a family to InitialType::none, which a local continuous variable refuses.
        {"fmi3-family-default-initial", [](Probe& p) { p.AddFmuVecVariable(p.v, "w", "m/s", "speed"); }},
        // ChFmuForgeExport.h::addDerivative refuses every declaration.
        {"fmi3-derivative", [](Probe& p) {
             p.AddFmuVariable(&p.x, "x", V::Type::Float64, "m", "", V::CausalityType::local, V::VariabilityType::continuous);
             p.AddFmuVariable(&p.dx, "der(x)", V::Type::Float64, "m/s", "", V::CausalityType::local, V::VariabilityType::continuous);
             p.DeclareVariableDependencies("x", {});
             p.DeclareVariableDependencies("der(x)", {"x"});
             p.DeclareStateDerivative("der(x)", "x", {"x"});
         }},
    };
    for (auto& [name, build] : cases) {
        Probe probe;
        try {
            build(probe);
            std::string dir = std::string(argv[1]) + "/" + name;
            std::system(("mkdir -p '" + dir + "'").c_str());
            probe.ExportModelDescription(dir);
        } catch (const std::exception&) {
            std::printf("%s,reject\n", name.c_str());
        }
    }
    return argc == 2 ? 0 : 1;
}
CPP

flags=(-std=c++17 -O1 -g0 -DNDEBUG -DFMU_GUID='"probe-guid"' -DFMU_MODEL_IDENTIFIER='"probe"'
       -I"$root/src" -I"$build" -isystem "$eigen" -I"$forge")
libs=(-L"$build/lib" -lChrono_core -lyaml-cpp -lpthread -ldl)
for v in 2 3; do
    "$compiler" "${flags[@]}" -I"$forge/fmi$v" "$tmp/probe$v.cpp" "$forge/fmi$v/FmuForgeExport.cpp" "${libs[@]}" -o "$tmp/probe$v"
done
rejects="$tmp/rejects.csv"
mkdir -p "$tmp/xml"
"$tmp/probe2" "$tmp/xml" > "$rejects"
"$tmp/probe3" "$tmp/xml" >> "$rejects"
fmus="$build/bin/vehicleFMU"
for unit in FMU2cs_ForceElementTire FMU2cs_PathFollowerDriver FMU2me_PathFollowerDriver FMU2cs_Powertrain FMU2cs_WheeledVehiclePtrain; do
    mkdir -p "$tmp/xml/$unit"
    cp "$fmus/$unit/modelDescription.xml" "$tmp/xml/$unit/"
done

python3 - "$tmp/xml" "$rejects" "$out/fmi-description.csv" <<'PY'
import csv, os, sys, xml.etree.ElementTree as ET
base = ["kg", "m", "s", "A", "K", "mol", "cd", "rad"]
def rows(path):
    root = ET.parse(path).getroot()
    v2 = root.get("fmiVersion") == "2.0"
    out = [["model", root.get("fmiVersion"), root.get("modelName"),
            str(int(root.find("CoSimulation") is not None)), str(int(root.find("ModelExchange") is not None))]]
    for u in sorted(root.find("UnitDefinitions"), key=lambda u: u.get("name")):
        b = u.find("BaseUnit")
        out.append(["unit", u.get("name")] + [str(int(b.get(k, "0"))) for k in base])
    for i, v in enumerate(root.find("ModelVariables").findall("*"), 1):
        t = v[0] if v2 else v
        ty = t.tag
        start = t.get("start", t.find("Start").get("value") if t.find("Start") is not None else "")
        if "resources/" in start:
            start = "resources/" + start.split("resources/", 1)[1]
        out.append(["var", str(i), v.get("name"), v.get("valueReference"), ty, v.get("causality", "local"),
                    v.get("variability", "continuous"), v.get("initial", "none"),
                    t.get("unit", "") if ty in ("Real", "Float64", "Float32") else "", start,
                    t.get("derivative", ""), v.get("description", "")])
    s = root.find("ModelStructure")
    key = "index" if v2 else "valueReference"
    groups = ([("output", s.findall("Outputs/Unknown")), ("derivative", s.findall("Derivatives/Unknown")),
               ("unknown", s.findall("InitialUnknowns/Unknown"))] if v2 else
              [("output", s.findall("Output")), ("derivative", s.findall("ContinuousStateDerivative")),
               ("unknown", s.findall("InitialUnknown"))])
    for kind, items in groups:
        entries = [(int(e.get(key)), " ".join(e.get("dependencies", "").split())) for e in items]
        if kind != "output":
            entries.sort()
        for r, deps in entries:
            out.append([kind, str(r)] if kind == "output" else [kind, str(r), deps])
    return out
with open(sys.argv[3], "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    for name in sorted(os.listdir(sys.argv[1])):
        if not os.path.exists(os.path.join(sys.argv[1], name, "modelDescription.xml")):
            continue  # the export threw after the folder was made: a "reject" row follows
        for row in rows(os.path.join(sys.argv[1], name, "modelDescription.xml")):
            w.writerow([name] + row)
    # The probes also print the messages of ExportModelDescription.
    for line in open(sys.argv[2]):
        if line.strip().endswith(",reject"):
            w.writerow(line.strip().split(","))
PY
