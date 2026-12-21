#!/usr/bin/env bash
# bash src/tests/rust/thread-team.sh BUILD OUT
# Compile ChOMP with and without OpenMP and save actual worker results.
# Columns: OpenMP, requested, override, maximum, workers, worker, from, to,
# weighted sum, processor count consistent and positive. Rows ordered by worker.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
root=$(sed -n 's/^CMAKE_HOME_DIRECTORY:[^=]*=//p' "$build/CMakeCache.txt")
cat > "$out/thread-team.cpp" <<'CPP'
#include "chrono/utils/ChOpenMP.h"
#include <array>
#include <iostream>
using chrono::ChOMP;
int main() {
#ifdef _OPENMP
    constexpr bool enabled=true;
#else
    constexpr bool enabled=false;
#endif
    for (int requested : {1,2,3,5,8}) {
        ChOMP::SetNumThreads(requested);
        if (ChOMP::GetNumThreads()!=1 || ChOMP::GetThreadNum()!=0) return 1;
        int processors=ChOMP::GetNumProcs();
        for (int forced : {0,3}) {
            std::array<std::array<int,7>,8> rows{};
            auto sample=[&] {
                int i=ChOMP::GetThreadNum(), n=ChOMP::GetNumThreads();
                int start=37*i/n, end=37*(i+1)/n, sum=0;
                for (int j=start;j<end;++j) sum+=(j+1)*(j+1);
                rows.at(i)={ChOMP::GetMaxThreads(),n,i,start,end,sum,processors>0 && processors==ChOMP::GetNumProcs()};
            };
            if (forced) {
                #pragma omp parallel num_threads(forced)
                {sample();}
            } else {
                #pragma omp parallel
                {sample();}
            }
            if (rows[0][1] != (enabled ? (forced ? forced : requested) : 1)) return 2;
            for (int i=0;i<rows[0][1];++i) {
                std::cout << enabled << ',' << requested << ',' << forced;
                for (int v:rows[i]) std::cout << ',' << v;
                std::cout << '\n';
            }
        }
    }
}
CPP
compile() {
    "${CXX:-g++}" -std=c++17 -I"$build" -I"$root/src" "$out/thread-team.cpp" \
        "$root/src/chrono/utils/ChOpenMP.cpp" "$@" -o "$out/team"
}
compile
"$out/team" > "$out/thread-team.csv"
compile -fopenmp
OMP_DYNAMIC=FALSE OMP_THREAD_LIMIT=8 "$out/team" >> "$out/thread-team.csv"
