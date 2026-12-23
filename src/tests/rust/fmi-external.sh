#!/usr/bin/env bash
# Usage: bash src/tests/rust/fmi-external.sh BUILD OUT
# BUILD is any Chrono build with Chrono_core (shared or static). The script builds the Van der
# Pol model-exchange FMUs of src/demos/fmi/modex (fmu2_vdp, fmu3_vdp) with the fmu-forge CMake
# projects, as the demos do, then compiles the real ChExternalFmu.cpp against Chrono_core and
# loads both FMUs through it in a ChSystemSMC (Euler implicit linearized, the default). Writes
# OUT/fmi-external.csv, headerless, 17 significant digits:
#   num,V,states                       GetNumStates of the FMI V (2 or 3) unit
#   list,V,kind,name                   GetStatesList, GetRealParametersList, GetIntParametersList
#                                      and GetRealInputsList, sorted by name
#   check,V,kind,name,ok               whether SetInitialCondition (state), SetRealInputFunction
#                                      (input), SetRealParameterValue (real), SetIntParameterValue
#                                      (int) and SetStringParameterValue (string) accept the name
#   step,V,scene,k,t,y0,y1,x,v,der(x),der(v),u
#                                      GetStates and the variables after step k (k = 0: the
#                                      initial states and the variables after Initialize)
#                                      (der(v) at k = 0 is printed as 0: the C++ unit leaves it
#                                      uninitialized)
#   reject,V,code,thrown               setters called after Initialize
# Scenes: 0 FMI 2, the demo (x = 2.5, mu = 1.5, u = sin t as a std::function), 1000 steps of
# 0.01 s; 1 FMI 3, x = -1, v = 0.5, mu = 0.3 and u a ChFunctionSine (0.8, 0.25 Hz, phase 0.4)
# through SetRealInputChFunction, 400 steps of 0.02 s; 2 FMI 2, the FMU defaults and no input
# function, u set to 0.7 with SetRealVariable after step 100, 300 steps of 0.005 s; 3 FMI 2,
# every setter called twice for one name (x = 1 then -0.5, mu = 2 then 0.4) and u given as a
# ChFunctionSine (0.3, 0.1 Hz), then as std::function cos t, then as std::function sin t,
# 50 steps of 0.01 s.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
forge="$root/src/chrono_thirdparty/fmu-forge"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fmi-external.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

# The two FMUs, each with the CMake of its demo directory reduced to the fmu-forge project.
for v in 2 3; do
    mkdir -p "$tmp/fmu$v"
    cat > "$tmp/fmu$v/CMakeLists.txt" <<CMAKE
cmake_minimum_required(VERSION 3.18)
project(vdp$v CXX)
include(FetchContent)
set(FMU_MODEL_IDENTIFIER FMU${v}me_vdp)
set(FMU_MAIN_DIRECTORY "$tmp/fmu$v/out")
set(FMU_RESOURCES_DIRECTORY "")
set(FMU_DEPENDENCIES "")
set(USE_CUSTOM_TYPESPLATFORM OFF)
set(FMU_TESTING OFF)
FetchContent_Declare(FMU${v}me_vdp SOURCE_DIR "$forge/fmi$v")
FetchContent_MakeAvailable(FMU${v}me_vdp)
target_sources(FMU${v}me_vdp PRIVATE "$root/src/demos/fmi/modex/fmu${v}_vdp/vdpFMU.cpp")
target_include_directories(FMU${v}me_vdp PRIVATE "$forge" "$root/src/demos/fmi/modex/fmu${v}_vdp")
CMAKE
    cmake -S "$tmp/fmu$v" -B "$tmp/fmu$v/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER="$compiler" > "$tmp/fmu$v/log" 2>&1
    cmake --build "$tmp/fmu$v/build" -j 4 >> "$tmp/fmu$v/log" 2>&1
done
fmu2=$(find "$tmp/fmu2/out" -name 'FMU2me_vdp.fmu' | head -1)
fmu3=$(find "$tmp/fmu3/out" -name 'FMU3me_vdp.fmu' | head -1)
test -f "$fmu2" && test -f "$fmu3"

cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <set>
#include <vector>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono_fmi/ChExternalFmu.h"

using namespace chrono;

static std::ofstream csv;
static const std::vector<std::string> names = {"der(v)", "der(x)", "mu", "nope", "u", "v", "x"};

template <typename F>
static bool throws(F f) {
    try {
        f();
    } catch (std::exception&) {
        return true;
    }
    return false;
}

static void lists(ChExternalFmu& fmu, int version) {
    csv << "num," << version << "," << fmu.GetNumStates() << "\n";
    const std::pair<const char*, std::unordered_set<std::string>> all[] = {
        {"states", fmu.GetStatesList()}, {"real", fmu.GetRealParametersList()},
        {"int", fmu.GetIntParametersList()}, {"inputs", fmu.GetRealInputsList()}};
    for (const auto& l : all) {
        std::set<std::string> sorted(l.second.begin(), l.second.end());
        for (const auto& n : sorted) csv << "list," << version << "," << l.first << "," << n << "\n";
    }
    // Each check on a fresh copy of the loaded FMU would reload it; the setters only record
    // accepted names before Initialize, so one instance answers them all.
    for (const auto& n : names) {
        csv << "check," << version << ",state," << n << "," << !throws([&] { fmu.SetInitialCondition(n, 0.0); }) << "\n";
        csv << "check," << version << ",input," << n << "," << !throws([&] { fmu.SetRealInputFunction(n, [](double) { return 0.0; }); }) << "\n";
        csv << "check," << version << ",real," << n << "," << !throws([&] { fmu.SetRealParameterValue(n, 0.0); }) << "\n";
        csv << "check," << version << ",int," << n << "," << !throws([&] { fmu.SetIntParameterValue(n, 0); }) << "\n";
        csv << "check," << version << ",string," << n << "," << !throws([&] { fmu.SetStringParameterValue(n, "a"); }) << "\n";
    }
}

static void row(ChExternalFmu& fmu, int version, int scene, int k, double t, const ChVectorDynamic<>& y) {
    csv << "step," << version << "," << scene << "," << k << "," << t << "," << y(0) << "," << y(1);
    // der(v) before the first step is the uninitialized member `a` of vdpFMU.h: printed as 0 so
    // that the table regenerates identically; the replays do not compare it.
    for (const char* n : {"x", "v", "der(x)", "der(v)", "u"})
        csv << "," << ((k == 0 && std::string(n) == "der(v)") ? 0.0 : fmu.GetRealVariable(n));
    csv << "\n";
}

static void run(const std::string& file, int version, int scene, const std::string& unpack) {
    auto fmu = chrono_types::make_shared<ChExternalFmu>();
    fmu->Load("vdp", file, unpack);
    if (scene < 2) {
        // The lists and checks on a separate instance: its setters must not reach the run.
        auto probe = chrono_types::make_shared<ChExternalFmu>();
        probe->Load("probe", file, unpack + "_probe");
        lists(*probe, version);
    }
    double dt = 0.01;
    int steps = 1000;
    if (scene == 0) {
        fmu->SetInitialCondition("x", 2.5);
        fmu->SetRealParameterValue("mu", 1.5);
        fmu->SetRealInputFunction("u", [](double time) { return std::sin(time); });
    } else if (scene == 1) {
        fmu->SetInitialCondition("x", -1.0);
        fmu->SetInitialCondition("v", 0.5);
        fmu->SetRealParameterValue("mu", 0.3);
        fmu->SetRealInputChFunction("u", chrono_types::make_shared<ChFunctionSine>(0.8, 0.25, 0.4));
        dt = 0.02;
        steps = 400;
    } else if (scene == 2) {
        dt = 0.005;
        steps = 300;
    } else {
        fmu->SetInitialCondition("x", 1.0);
        fmu->SetInitialCondition("x", -0.5);
        fmu->SetRealParameterValue("mu", 2.0);
        fmu->SetRealParameterValue("mu", 0.4);
        fmu->SetRealInputChFunction("u", chrono_types::make_shared<ChFunctionSine>(0.3, 0.1));
        fmu->SetRealInputFunction("u", [](double time) { return std::cos(time); });
        fmu->SetRealInputFunction("u", [](double time) { return std::sin(time); });
        steps = 50;
    }
    fmu->Initialize();
    ChSystemSMC sys;
    sys.Add(fmu);
    ChVectorDynamic<> y = fmu->GetInitialStates();
    row(*fmu, version, scene, 0, 0.0, y);
    double t = 0;
    for (int k = 1; k <= steps; ++k) {
        if (scene == 2 && k == 101) fmu->SetRealVariable("u", 0.7);
        sys.DoStepDynamics(dt);
        t += dt;
        row(*fmu, version, scene, k, sys.GetChTime(), fmu->GetStates());
    }
    if (scene < 2) {
        csv << "reject," << version << ",0," << throws([&] { fmu->SetInitialCondition("x", 1.0); }) << "\n";
        csv << "reject," << version << ",1," << throws([&] { fmu->SetRealParameterValue("mu", 1.0); }) << "\n";
        csv << "reject," << version << ",2," << throws([&] { fmu->SetRealInputFunction("u", [](double) { return 0.0; }); }) << "\n";
        csv << "reject," << version << ",3," << throws([&] { fmu->SetIntParameterValue("mu", 1); }) << "\n";
        csv << "reject," << version << ",4," << throws([&] { fmu->SetStringParameterValue("mu", "a"); }) << "\n";
    }
}

int main(int argc, char** argv) {
    if (argc != 5) return 1;
    csv.open(argv[3]);
    csv << std::setprecision(17);
    std::string unpack = argv[4];
    run(argv[1], 2, 0, unpack + "/u0");
    run(argv[2], 3, 1, unpack + "/u1");
    run(argv[1], 2, 2, unpack + "/u2");
    run(argv[1], 2, 3, unpack + "/u3");
    csv.close();
    return csv ? 0 : 1;
}
CPP
mkdir -p "$tmp/unpack"
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_FMI \
    -DFMI2_PLATFORM=\"linux64\" -DFMI3_PLATFORM=\"x86_64-linux\" -DSHARED_LIBRARY_SUFFIX=\".so\" -I"$root/src" -I"$build" -I"$forge" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_fmi/ChExternalFmu.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -ldl -o "$tmp/reference"
"$tmp/reference" "$fmu2" "$fmu3" "$out/fmi-external.csv" "$tmp/unpack"
