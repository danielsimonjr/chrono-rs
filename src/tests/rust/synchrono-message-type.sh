#!/usr/bin/env bash
# Usage: bash synchrono-message-type.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR] (as synchrono-messages.sh)
# With FlatBuffers headers of the API of the generated header (1.12.0 works).
# GetMessageType of a real SynSimulationMessage after its constructor, and after SetMessageType with each value of
# SynFlatBuffers::Type. Rows of synchrono-message-type.csv: the value given (-1 for none), GetMessageType.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${3:-${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/synchrono-message-type.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include "chrono_synchrono/flatbuffer/message/SynSimulationMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynMessageUtils.cpp"
#include <iostream>
using namespace chrono::synchrono;
int main() {
    SynSimulationMessage message(AgentKey(1, 2), AgentKey(3, 4), true);
    std::cout << "-1," << int(message.GetMessageType()) << '\n';
    for (auto type : SynFlatBuffers::EnumValuesType()) {
        message.SetMessageType(type);
        std::cout << int(type) << ',' << int(message.GetMessageType()) << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++20 -O0 -w -DNDEBUG -DCH_API_COMPILE_SYNCHRONO -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$fb" -isystem "$yaml" \
    "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/type"
"$tmp/type" > "$out/synchrono-message-type.csv"
