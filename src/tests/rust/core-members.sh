#!/usr/bin/env bash
# Usage: bash core-members.sh BUILD OUT [EDITED_SYSTEM.json]
# Check tag and container-name dispatch against the existing core-archive system.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
source_json=$(dirname "$0")/../../../rust/tests/core-archive-0.json
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-members.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/probe.cpp" <<'CPP'
#include "chrono/core/ChChrono.h"
#include "chrono/core/ChTypes.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace chrono;

static_assert(!ChDetect_GetTag<int>::value && !ChDetect_SetTag<int>::value);
static_assert(!ChDetect_ArchiveContainerName<double>::value);

template<class T>
void inspect(T& item, int tag, bool edited) {
    ChValueSpecific<T> value(item, "item", 0);
    if (!value.HasGetTag() || !value.HasSetTag() || !value.HasArchiveContainerName())
        throw std::runtime_error("missing object metadata");
    auto name = value.CallArchiveContainerName();
    int original = value.CallGetTag();
    if (edited) {
        if (original != tag) throw std::runtime_error("reloaded signed tag differs");
    } else {
        value.CallSetTag(tag);
        if (value.CallGetTag() != tag || name != value.CallArchiveContainerName())
            throw std::runtime_error("unexpected metadata edit");
        std::cout << value.GetClassRegisteredName() << ',' << name << ',' << original << ',' << tag << '\n';
    }
}

void verify(const char* path, bool edited) {
    auto system = chrono_types::make_unique<ChSystemNSC>();
    auto& sys = *system;
    std::ifstream file(path);
    if (!file) throw std::runtime_error("missing system");
    ChArchiveInJSON archive(file);
    archive >> CHNVP(sys);
    auto a=sys.GetBodies().at(0);
    auto b=sys.GetBodies().at(1);
    auto link=std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(sys.GetLinks().at(0));
    if (!link || link->GetBody1()!=a.get() || link->GetBody2()!=b.get())
        throw std::runtime_error("invalid motor references");
    inspect(*a, std::numeric_limits<int>::min(),edited);
    inspect(*b, std::numeric_limits<int>::max(),edited);
    inspect(*link, 0,edited);
}

int main(int argc,char** argv) {
    auto ramp=chrono_types::make_shared<ChFunctionRamp>(2.,-.5);
    ChValueSpecific<ChFunctionRamp> value(*ramp,"ramp",0);
    if(value.HasGetTag() || value.HasSetTag() || value.HasArchiveContainerName()) return 1;
    verify(argv[1],false);
    if (argc>2) verify(argv[2],true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$source_json" "${@:3}" > "$out/core-members.csv"
