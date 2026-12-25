#!/usr/bin/env bash
# Usage: bash utils-validation-state.sh BUILD OUT
# Writes from the real utils::ChValidation and utils::ChISO2631_Vibration_SeatCushionLogger:
#   OUT/utils-validation-state.csv   the state of ChValidation, no header, rows by kind:
#     norm,code,name                         GetNormTypeAsString of 0 L2, 1 RMS, 2 INF
#     path,step,GetValidationDataPath,GetValidationDataFile("a/b.txt")
#                                            step 0 default, 1 after SetValidationDataPath("ref"),
#                                            2 after SetValidationDataPath("x/y/")
#     empty,sim headers,sim columns,ref headers,ref columns,norms   sizes after ChValidation()
#     size,case,GetNumColumns,GetNumRows     case 0 two files, 1 one file
#     header,case,table,column,text          GetHeadersSimData (table 0), GetHeadersRefData (1)
#     data,case,table,column,values...       GetSimData (table 0), GetRefData (1), 17 digits
#     file,table,text                        the input files, with ; for a line break
#   OUT/utils-seat-plot.txt          GeneratePlotFile after 60 samples at 50 Hz
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-validation-state.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include "chrono/utils/ChFilters.h"
#include "chrono/utils/ChValidation.h"

using namespace chrono;
using namespace chrono::utils;

static void Tables(int id, const ChValidation& v, bool reference) {
    std::cout << "size," << id << ',' << v.GetNumColumns() << ',' << v.GetNumRows() << '\n';
    for (int t = 0; t < (reference ? 2 : 1); t++) {
        const auto& headers = t ? v.GetHeadersRefData() : v.GetHeadersSimData();
        const auto& data = t ? v.GetRefData() : v.GetSimData();
        for (size_t c = 0; c < headers.size(); c++)
            std::cout << "header," << id << ',' << t << ',' << c << ',' << headers[c] << '\n';
        for (size_t c = 0; c < data.size(); c++) {
            std::cout << "data," << id << ',' << t << ',' << c;
            for (int r = 0; r < data[c].size(); r++)
                std::cout << ',' << data[c][r];
            std::cout << '\n';
        }
    }
}

int main(int argc, char** argv) {
    const std::string dir = argv[1];
    std::cout << std::setprecision(17);
    using Norm = ChValidation::NormType;
    int code = 0;
    for (auto n : {Norm::L2, Norm::RMS, Norm::INF})
        std::cout << "norm," << code++ << ',' << ChValidation::GetNormTypeAsString(n) << '\n';
    auto path = [](int step) {
        std::cout << "path," << step << ',' << GetValidationDataPath() << ',' << GetValidationDataFile("a/b.txt") << '\n';
    };
    path(0);
    SetValidationDataPath("ref");
    path(1);
    SetValidationDataPath("x/y/");
    path(2);

    ChValidation v;
    std::cout << "empty," << v.GetHeadersSimData().size() << ',' << v.GetSimData().size() << ','
              << v.GetHeadersRefData().size() << ',' << v.GetRefData().size() << ',' << v.GetL2norms().size() << '\n';
    const std::string text[2] = {"# simulation\ntime x-pos y_vel\n0 1.25 -3\n0.1 2.5 4e-3\n0.2 -0.75 1e2\n",
                                 "t ref_x ref_y\n0 1 -3.5\n0.1 2 0.125\n0.2 -1 99\n0.3 0 7\n"};
    for (int i = 0; i < 2; i++) {
        std::ofstream(dir + "/" + std::to_string(i) + ".txt") << text[i];
        std::string line = text[i];
        for (auto& c : line)
            if (c == '\n')
                c = ';';
        std::cout << "file," << i << ',' << line << '\n';
    }
    if (!v.Process(dir + "/0.txt", dir + "/1.txt"))
        return 1;
    Tables(0, v, true);
    ChValidation single;
    if (!single.Process(dir + "/0.txt"))
        return 1;
    Tables(1, single, false);

    ChISO2631_Vibration_SeatCushionLogger log(0.02);
    for (int i = 0; i < 60; i++) {
        const double t = i * 0.02;
        log.AddData(10, 2 * std::sin(9 * t) - 0.2, 1.5 * std::sin(21 * t + 0.3), 3 * std::sin(14 * t) + 0.5 * std::cos(37 * t));
    }
    log.GeneratePlotFile(argv[2], "seat rail, 50 Hz");
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" "$out/utils-seat-plot.txt" > "$out/utils-validation-state.csv"
