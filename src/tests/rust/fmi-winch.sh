#!/usr/bin/env bash
# bash fmi-winch.sh BUILD OUT   (shared Chrono_core build)
# Reference of the ChExternalFmu calls that the Van der Pol units of fmi-external.sh have no variables for. The REAL
# ChExternalFmu.cpp, ChExternalFmu.h and both ChFmuForgeImport.h are compiled unchanged; a stand-in for the import classes
# of fmu-forge holds the variables of the unit of rust/src/fmi3/winch.rs in memory in place of an archive:
# x' = gear u + offset.x + 2 offset.y + 3 offset.z, turns = 2 gear + 1 after each GetDerivatives. The stand-in keeps the
# variables sorted by name (FMI 2, with the index from 1 of a description that groups them by type) or value reference
# (FMI 3), which is the order that PrintFmuVariables shows.
# Rows, V the FMI version (texts are written as their byte codes):
#   1 V, kind (0 states, 1 real, 2 int, 3 inputs), codes   the names of a list, sorted, with a line feed after each
#   2 V, codes              what Load prints after SetVerbose(true), the file named "winch.fmu"
#   3 V, codes              what PrintFmuVariables prints
#   4 V, step, x, der(x), gear, turns, u, offset     GetStates and GetReal/Int/VecVariable after each step of 0.01 s,
#                         with u = 2 sin(5 t) + 0.3
#   5 V, value, gear        SetIntVariable of a double, then GetIntVariable
#   6 V, logging, calls     SetDebugLogging calls that reached the unit so far
#   7 V, codes              the categories of the last of those calls, with a line feed after each
# Row 8, codes: the names of the variables that the REAL ChOutputFMU of fmi2/ChFmuForgeExport.h (cut from the header)
# gives to a unit for two pointers to one object, a pointer to another object, a null pointer and an object that holds
# the first pointer again, with a line feed after each.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/fmi2" "$tmp/fmi3"
cat > "$tmp/unit.h" <<'CPP'
#pragma once
#include <algorithm>
#include <map>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>
namespace fmu_forge {
enum class FmuVersion { FMI2, FMI3 };
inline FmuVersion g_version = FmuVersion::FMI2;
inline FmuVersion GetFmuVersion(const std::string&) { return g_version; }
inline int g_debug_calls = 0;
inline std::vector<std::string> g_categories;
// The variables of the unit in the order of the model description.
struct Row { const char* name; int type; int causality; int variability; int initial; bool state, derivative; std::variant<double, int, std::string> value; };
enum { REAL, INTEGER, STRING };
enum { PARAMETER, OUTPUT, LOCAL, INPUT, INDEPENDENT };
enum { FIXED, TUNABLE, DISCRETE, CONTINUOUS, CONSTANT };
enum { NONE, EXACT, CALCULATED };
inline std::vector<Row> winch() {
    return {{"time", REAL, INDEPENDENT, CONTINUOUS, NONE, false, false, 0.}, {"gear", INTEGER, INPUT, DISCRETE, NONE, false, false, 3},
            {"turns", INTEGER, OUTPUT, DISCRETE, EXACT, false, false, 0}, {"label", STRING, PARAMETER, FIXED, EXACT, false, false, std::string("winch")},
            {"x", REAL, OUTPUT, CONTINUOUS, EXACT, true, false, 0.5}, {"der(x)", REAL, LOCAL, CONTINUOUS, CALCULATED, false, true, 0.},
            {"u", REAL, INPUT, CONTINUOUS, NONE, false, false, 0.}, {"offset.x", REAL, INPUT, CONTINUOUS, NONE, false, false, 0.},
            {"offset.y", REAL, INPUT, CONTINUOUS, NONE, false, false, 0.}, {"offset.z", REAL, INPUT, CONTINUOUS, NONE, false, false, 0.}};
}
struct Data {
    std::vector<Row> rows = winch();
    Row& at(const std::string& name) {
        for (auto& r : rows) if (r.name == name) return r;
        throw std::out_of_range(name);
    }
    double real(const char* name) { return std::get<double>(at(name).value); }
    double rate() { return std::get<int>(at("gear").value) * real("u") + real("offset.x") + 2 * real("offset.y") + 3 * real("offset.z"); }
    template <typename T> void get(const std::string& name, T& v) { v = name == "der(x)" ? T(rate()) : std::get<T>(at(name).value); }
    void get(const std::string& name, double& v) { v = name == "der(x)" ? rate() : std::get<double>(at(name).value); }
    void get(const std::string& name, int& v) { v = std::get<int>(at(name).value); }
    template <typename T> void set(const std::string& name, const T& v) { at(name).value = v; }
    void states(double* x, size_t) { x[0] = real("x"); }
    void set_states(const double* x, size_t) { set("x", x[0]); }
    void derivatives(double* d, size_t) { d[0] = rate(); set("turns", 2 * std::get<int>(at("gear").value) + 1); }
};
}  // namespace fmu_forge
CPP
# The import classes of both standards: the names that ChExternalFmu.cpp and ChFmuForgeImport.h use.
cat > "$tmp/fmi2/FmuForgeImport.h" <<'CPP'
#pragma once
#include "unit.h"
enum fmi2Status { fmi2OK, fmi2Error };
enum fmi2Type { fmi2ModelExchange, fmi2CoSimulation };
using fmi2ValueReference = unsigned int;
constexpr int fmi2True = 1, fmi2False = 0;
namespace fmu_forge { namespace fmi2 {
struct FmuVariable {
    enum class Type { Real, Integer, String };
    enum class CausalityType { parameter, output, local, input, independent };
    enum class VariabilityType { fixed, tunable, discrete, continuous, constant };
    enum class InitialType { none, exact, calculated };
    Row row; unsigned int index;
    static std::string Type_toString(Type t) { return t == Type::Real ? "Real" : t == Type::Integer ? "Integer" : "String"; }
    Type GetType() const { return Type(row.type); }
    CausalityType GetCausality() const { return CausalityType(row.causality); }
    VariabilityType GetVariability() const { return VariabilityType(row.variability); }
    InitialType GetInitial() const { return InitialType(row.initial); }
    bool IsState() const { return row.state; }
    bool IsDeriv() const { return row.derivative; }
    unsigned int GetIndex() const { return index; }
    unsigned int GetValueReference() const { return index; }
};
class FmuUnit {
  public:
    FmuUnit() {
        // The export side of fmu-forge writes the variables of FMI 2.0 grouped by type.
        std::stable_sort(data.rows.begin(), data.rows.end(), [](const Row& a, const Row& b) { return a.type < b.type; });
        unsigned int i = 0;
        for (auto& r : data.rows) scalarVariables[r.name] = {r, ++i};
    }
    void SetVerbose(bool) {}
    void Load(fmi2Type, const std::string&) {}
    void Load(fmi2Type, const std::string&, const std::string&) {}
    void Instantiate(const std::string&, bool, bool) {}
    void Instantiate(const std::string&, const std::string&, bool, bool) {}
    void SetupExperiment(int, double, double, int, double) {}
    void SetDebugLogging(int, const std::vector<std::string>& c) { g_debug_calls++; g_categories = c; }
    void SetTime(double) {}
    size_t GetNumStates() const { return 1; }
    const std::map<std::string, FmuVariable>& GetVariablesList() const { return scalarVariables; }
    template <typename T> fmi2Status GetVariable(const std::string& n, T& v, FmuVariable::Type) { data.get(n, v); return fmi2OK; }
    template <typename T> fmi2Status GetVariable(unsigned int i, T& v, FmuVariable::Type) { data.get(std::string(data.rows[i - 1].name), v); return fmi2OK; }
    template <typename T> fmi2Status SetVariable(const std::string& n, const T& v, FmuVariable::Type) { data.set(n, v); return fmi2OK; }
    template <typename T> fmi2Status SetVariable(unsigned int i, const T& v, FmuVariable::Type) { data.set(std::string(data.rows[i - 1].name), v); return fmi2OK; }
    fmi2Status SetVariable(const std::string& n, const std::string& v) { data.set(n, v); return fmi2OK; }
    void EnterInitializationMode() {}
    void ExitInitializationMode() {}
    void SetContinuousStates(const double* x, size_t n) { data.set_states(x, n); }
    void GetContinuousStates(double* x, size_t n) { data.states(x, n); }
    void GetDerivatives(double* d, size_t n) { data.derivatives(d, n); }
  protected:
    Data data;
    std::map<std::string, FmuVariable> scalarVariables;
};
}}
CPP
cat > "$tmp/fmi3/FmuForgeImport.h" <<'CPP'
#pragma once
#include "unit.h"
enum class fmi3Status { fmi3OK, fmi3Error };
using fmi3ValueReference = unsigned int;
constexpr int fmi3True = 1, fmi3False = 0;
namespace fmu_forge { namespace fmi3 {
enum class FmuType { MODEL_EXCHANGE, COSIMULATION };
struct FmuVariable {
    enum class Type { Float64, Int32, String, Float32, UInt32, Int64, UInt64 };
    enum class CausalityType { parameter, output, local, input, independent };
    enum class VariabilityType { fixed, tunable, discrete, continuous, constant };
    enum class InitialType { none, exact, calculated };
    Row row;
    static std::string Type_toString(Type t) { return t == Type::Float64 ? "Float64" : t == Type::Int32 ? "Int32" : "String"; }
    std::string GetName() const { return row.name; }
    Type GetType() const { return Type(row.type); }
    CausalityType GetCausality() const { return CausalityType(row.causality); }
    VariabilityType GetVariability() const { return VariabilityType(row.variability); }
    InitialType GetInitial() const { return InitialType(row.initial); }
    bool IsState() const { return row.state; }
    bool IsDeriv() const { return row.derivative; }
};
class FmuUnit {
  public:
    FmuUnit() { unsigned int i = 0; for (auto& r : data.rows) scalarVariables[i++] = {r}; }
    void SetVerbose(bool) {}
    void Load(FmuType, const std::string&) {}
    void Load(FmuType, const std::string&, const std::string&) {}
    void Instantiate(const std::string&, bool, bool) {}
    void Instantiate(const std::string&, const std::string&, bool, bool) {}
    void SetDebugLogging(int, const std::vector<std::string>& c) { g_debug_calls++; g_categories = c; }
    void SetTime(double) {}
    size_t GetNumStates() const { return 1; }
    const std::map<unsigned int, FmuVariable>& GetVariablesList() const { return scalarVariables; }
    bool GetValueReference(const std::string& n, fmi3ValueReference& vr) const {
        for (auto& v : scalarVariables) if (v.second.GetName() == n) { vr = v.first; return true; }
        return false;
    }
    template <typename T> fmi3Status GetVariable(const std::string& n, T& v) { data.get(n, v); return fmi3Status::fmi3OK; }
    template <typename T> fmi3Status SetVariable(const std::string& n, const T& v) { data.set(n, v); return fmi3Status::fmi3OK; }
    void EnterInitializationMode(int, double, double, int, double) {}
    void ExitInitializationMode() {}
    void SetContinuousStates(const double* x, size_t n) { data.set_states(x, n); }
    void GetContinuousStates(double* x, size_t n) { data.states(x, n); }
    void GetContinuousStateDerivatives(double* d, size_t n) { data.derivatives(d, n); }
  protected:
    Data data;
    std::map<unsigned int, FmuVariable> scalarVariables;
};
}}
CPP
# The macros, the tables and the class ChOutputFMU of the header.
tr -d '\r' < "$root/src/chrono_fmi/fmi2/ChFmuForgeExport.h" \
    | sed -n '/^using FmuVariable = /,/^\/\/\/ Extension of FmuComponentBase/p' | sed '/^\/\/\/ Extension/d' > "$tmp/output.inc"
cat > "$tmp/shared.cpp" <<'CPP'
#include <deque>
#include <functional>
#include <memory>
#include <stack>
#include <string>
#include <unordered_map>
#include "chrono/serialization/ChArchive.h"
using fmi2Boolean = int; using fmi2Integer = int; using fmi2Real = double; using fmi2String = const char*;
namespace fmu_forge { namespace fmi2 {
struct FmuVariable {
    enum class Type { Real, Integer, Boolean, String };
    enum class CausalityType { parameter, calculatedParameter, input, output, local, independent };
    enum class VariabilityType { constant, fixed, tunable, discrete, continuous };
};
struct FmuComponentBase {
    std::string names;
    template <class V> void AddFmuVariable(V, const std::string& n, FmuVariable::Type, const char*, const char*, FmuVariable::CausalityType, FmuVariable::VariabilityType) { names += n + "\n"; }
};
}}
namespace chrono { namespace test {
#include "output.inc"
struct Leaf {
    double a = 1, b = 2;
    void ArchiveOut(ChArchiveOut& archive) { archive << CHNVP(a); archive << CHNVP(b); }
};
struct Holder {
    double before = 3, after = 4;
    std::shared_ptr<Leaf> leaf;
    void ArchiveOut(ChArchiveOut& archive) { archive << CHNVP(before); archive << CHNVP(leaf); archive << CHNVP(after); }
};
}}
std::string SharedNames() {
    using namespace chrono;
    fmu_forge::fmi2::FmuComponentBase unit;
    test::ChOutputFMU out(unit);
    out.SetUseVersions(false);
    auto one = std::make_shared<test::Leaf>(), again = one, two = std::make_shared<test::Leaf>();
    std::shared_ptr<test::Leaf> none;
    test::Holder holder;
    holder.leaf = one;
    out << CHNVP(one);
    out << CHNVP(again);
    out << CHNVP(two);
    out << CHNVP(none);
    out << CHNVP(holder);
    return unit.names;
}
CPP
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_fmi/ChExternalFmu.h"
#include "unit.h"
using namespace chrono;
std::string SharedNames();
static std::ofstream csv;
static void codes(const std::string& s) { for (unsigned char c : s) csv << ',' << int(c); csv << '\n'; }
template <typename F> static std::string printed(F f) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    f();
    std::cout.rdbuf(old);
    return text.str();
}
static std::string lines(const std::vector<std::string>& v) { std::string s; for (auto& x : v) s += x + "\n"; return s; }
static void run(int V) {
    fmu_forge::g_version = V == 2 ? fmu_forge::FmuVersion::FMI2 : fmu_forge::FmuVersion::FMI3;
    fmu_forge::g_debug_calls = 0;
    fmu_forge::g_categories.clear();
    ChSystemSMC sys;
    auto fmu = chrono_types::make_shared<ChExternalFmu>();
    fmu->SetVerbose(true);
    const auto text = printed([&] { fmu->Load("unit", "winch.fmu"); });
    int k = 0;
    for (const auto& l : {fmu->GetStatesList(), fmu->GetRealParametersList(), fmu->GetIntParametersList(), fmu->GetRealInputsList()}) {
        std::vector<std::string> v(l.begin(), l.end());
        std::sort(v.begin(), v.end());
        csv << "1," << V << ',' << k++;
        codes(lines(v));
    }
    csv << "2," << V; codes(text);
    csv << "3," << V; codes(printed([&] { fmu->PrintFmuVariables(); }));
    for (int on : {1, 0, 1}) {
        fmu->SetDebugLogging(on, on ? std::vector<std::string>{"logEvents", "logStatus"} : std::vector<std::string>{});
        csv << "6," << V << ',' << on << ',' << fmu_forge::g_debug_calls << '\n';
    }
    csv << "7," << V; codes(lines(fmu_forge::g_categories));
    fmu->SetInitialCondition("x", -0.25);
    fmu->SetIntParameterValue("gear", 4);
    fmu->SetStringParameterValue("label", "drum");
    fmu->SetRealInputFunction("u", [](double t) { return 2 * std::sin(5 * t) + 0.3; });
    fmu->Initialize();
    sys.Add(fmu);
    auto row = [&](int step) {
        const auto v = fmu->GetVecVariable("offset");
        csv << "4," << V << ',' << step << ',' << fmu->GetStates()(0) << ',' << fmu->GetRealVariable("der(x)") << ',' << fmu->GetIntVariable("gear") << ','
            << fmu->GetIntVariable("turns") << ',' << fmu->GetRealVariable("u") << ',' << v.x() << ',' << v.y() << ',' << v.z() << '\n';
    };
    for (int step = 1; step <= 12; step++) {
        sys.DoStepDynamics(0.01);
        row(step);
        if (step == 3) fmu->SetVecVariable("offset", ChVector3d(0.1, -0.7, 1.3));
        if (step == 6) fmu->SetIntVariable("gear", -2.9);
        if (step == 9) fmu->SetVecVariable("offset", ChVector3d(-5, 1e-3, 0.25));
    }
    for (double g : {7., 7.99, -7.99, -0.5, 0., 2147483647., -2147483648.}) {
        fmu->SetIntVariable("gear", g);
        csv << "5," << V << ',' << g << ',' << fmu->GetIntVariable("gear") << '\n';
    }
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    run(2);
    run(3);
    csv << '8'; codes(SharedNames());
}
CPP
"$compiler" -std=c++17 -O2 -DCH_API_COMPILE_FMI -I"$tmp" -I"$root/src" -I"$build" -I"$eigen" -isystem "$root/src/chrono_thirdparty" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" "$tmp/main.cpp" "$tmp/shared.cpp" "$root/src/chrono_fmi/ChExternalFmu.cpp" -L"$build/lib" -lChrono_core \
    -Wl,-rpath,"$build/lib" -o "$tmp/winch"
"$tmp/winch" "$out/fmi-winch.csv"
