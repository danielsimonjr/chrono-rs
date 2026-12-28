#!/usr/bin/env bash
# Linux x86-64. Build the complete multicore_math source list in each precision
# and link the consumer against staged public headers and the matching library.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cxx=${CXX:-c++}
math=$root/src/chrono/multicore_math
consumer=$root/src/tests/unit_tests/multicore/utest_MCORE_backends.cpp
"$cxx" --version

mkdir -p "$tmp/include/chrono/core" "$tmp/include/chrono/multicore_math"
cp "$root"/src/chrono/core/{ChApiCE,ChPlatform}.h "$tmp/include/chrono/core/"
cp "$math"/*.h "$tmp/include/chrono/multicore_math/"
# Only the precision and SIMD settings from ChConfig are needed here.
touch "$tmp/include/chrono/ChVersion.h"
check() {
    local name=$1
    shift
    echo "Testing $name $*"
    local flags=(-std=c++17 -ffp-contract=off -frounding-math -I"$tmp/include" "$@")
    "$cxx" "${flags[@]}" -DCH_API_COMPILE -fPIC -shared -Wl,-z,defs \
        "$math"/{real2,real3,real4,vec3,matrix}.cpp -o "$tmp/libmath.so"
    nm -DC --defined-only "$tmp/libmath.so" | grep -F 'chrono::Sort('
    "$cxx" "${flags[@]}" "$consumer" -L"$tmp" -lmath -Wl,-rpath,"$tmp" -o "$tmp/regression"
    "$tmp/regression"
}

config=$tmp/include/chrono/ChConfig.h
echo '#pragma once' > "$config"
check scalar-float -O2 -mno-avx
echo '#define USE_COLLISION_DOUBLE' >> "$config"
check scalar-double -O2 -mno-avx
cat > "$config" <<'CPP'
#pragma once
#define CHRONO_SIMD_ENABLED
#define CHRONO_HAS_SSE
#define CHRONO_SSE_1_0
#define CHRONO_SSE_2_0
#define CHRONO_SSE_3_0
#define CHRONO_SSE_4_1
CPP
echo '#include "chrono/multicore_math/simd_sse.h"' | \
    "$cxx" -std=c++17 -msse4.1 -mno-avx -I"$tmp/include" -x c++ -fsyntax-only -
check sse-float -O2 -msse4.1 -mno-avx
cat >> "$config" <<'CPP'
#define USE_COLLISION_DOUBLE
#define CHRONO_SSE_4_2
#define CHRONO_HAS_AVX
#define CHRONO_AVX_1_0
#define CHRONO_AVX_2_0
CPP
check avx-double -O0 -mavx2
check avx-double -O2 -mavx2
