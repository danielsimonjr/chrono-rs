#!/usr/bin/env bash
# Usage: bash utils-validation.sh BUILD OUT
# Writes OUT/utils-validation.csv from the real utils::ChValidation, 17 digits, no header.
# Rows by kind:
#   0,case,table,row,values...      input tables (table 0 simulation, 1 reference)
#   1,case,column,L2,RMS,INF        norms after a successful Process (column after time)
#   2,case,ok                       result of Process (1 or 0)
#   3,case,norm,tolerance,pass      ChValidation::Test with norm 0 L2, 1 RMS, 2 INF
#   4,case,ok                       Test on the same tables written to space-separated files
# Cases: 0 equal lengths (37 rows), 1 longer simulation, 2 longer reference, 3 two rows,
# 4 three rows, 5 four rows, 6 single table (Process(sim)), 7 time mismatch of 1e-9,
# 8 column count mismatch, 9 eleven rows, 10 single table from a file with comments.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-validation.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#include "chrono/utils/ChValidation.h"

using namespace chrono;
using namespace chrono::utils;
using Columns = std::vector<std::vector<double>>;

static Columns Table(int rows, int cols, double phase, double dt) {
    Columns c(cols, std::vector<double>(rows));
    for (int r = 0; r < rows; r++) {
        c[0][r] = r * dt;
        for (int k = 1; k < cols; k++)
            c[k][r] = std::sin(0.37 * r + phase * k) * std::pow(10.0, k - 2) + 1e-3 * k;
    }
    return c;
}

static void Inputs(int id, int table, const Columns& c) {
    for (size_t r = 0; r < c[0].size(); r++) {
        std::cout << "0," << id << ',' << table << ',' << r;
        for (const auto& col : c)
            std::cout << ',' << col[r];
        std::cout << '\n';
    }
}

static void WriteFile(const std::string& name, const Columns& c, bool comments) {
    std::ofstream f(name);
    f << std::setprecision(17);
    if (comments)
        f << "# validation table\n#\n";
    for (size_t k = 0; k < c.size(); k++)
        f << (k ? " " : "") << (k ? "x" + std::to_string(k) : std::string("time"));
    f << '\n';
    for (size_t r = 0; r < c[0].size(); r++) {
        for (size_t k = 0; k < c.size(); k++)
            f << (k ? " " : "") << c[k][r];
        f << '\n';
    }
}

static void Case(int id, const Columns& sim, const Columns* ref, const std::string& dir) {
    Inputs(id, 0, sim);
    if (ref)
        Inputs(id, 1, *ref);
    ChValidation v;
    auto s = ChValidation::CreateData(sim);
    bool ok = ref ? v.Process(s, ChValidation::CreateData(*ref)) : v.Process(s);
    std::cout << "2," << id << ',' << ok << '\n';
    if (ok) {
        for (size_t k = 0; k + 1 < v.GetNumColumns(); k++)
            std::cout << "1," << id << ',' << k << ',' << v.GetL2norm(k) << ',' << v.GetRMSnorm(k) << ','
                      << v.GetINFnorm(k) << '\n';
    }
    const ChValidation::NormType types[3] = {ChValidation::NormType::L2, ChValidation::NormType::RMS,
                                             ChValidation::NormType::INF};
    for (int t = 0; t < 3; t++) {
        // A tolerance equal to the largest norm passes; one just below it fails.
        double top = 0;
        if (ok) {
            const auto& n = t == 0 ? v.GetL2norms() : t == 1 ? v.GetRMSnorms() : v.GetINFnorms();
            for (int k = 0; k < n.size(); k++)
                top = std::max(top, n[k]);
        }
        for (double tol : {top, std::nextafter(top, -1.0), 1e3}) {
            ChValidation::DataVector norms;
            bool pass = ref ? ChValidation::Test(s, ChValidation::CreateData(*ref), types[t], tol, norms)
                            : ChValidation::Test(s, types[t], tol, norms);
            std::cout << "3," << id << ',' << t << ',' << tol << ',' << pass << '\n';
        }
    }
    WriteFile(dir + "/sim.txt", sim, true);
    ChValidation::DataVector norms;
    bool file_ok;
    if (ref) {
        WriteFile(dir + "/ref.txt", *ref, false);
        file_ok = ChValidation::Test(dir + "/sim.txt", dir + "/ref.txt", ChValidation::NormType::RMS, 1e3, norms);
    } else {
        file_ok = ChValidation::Test(dir + "/sim.txt", ChValidation::NormType::RMS, 1e3, norms);
    }
    std::cout << "4," << id << ',' << file_ok << '\n';
}

int main(int argc, char** argv) {
    const std::string dir = argv[1];
    std::cout << std::setprecision(17);
    auto a = Table(37, 4, 0.0, 0.01), b = Table(37, 4, 0.05, 0.01);
    Case(0, a, &b, dir);
    auto c = Table(40, 3, 0.1, 0.02), d = Table(33, 3, 0.4, 0.02);
    Case(1, c, &d, dir);
    auto e = Table(6, 5, 0.2, 0.5), f = Table(9, 5, -0.3, 0.5);
    Case(2, e, &f, dir);
    auto g = Table(2, 3, 0.3, 1.0), h = Table(2, 3, 0.9, 1.0);
    Case(3, g, &h, dir);
    auto i = Table(3, 3, 0.3, 1.0), j = Table(3, 3, 0.9, 1.0);
    Case(4, i, &j, dir);
    auto k = Table(4, 3, 0.3, 1.0), l = Table(4, 3, 0.9, 1.0);
    Case(5, k, &l, dir);
    auto m = Table(23, 4, 0.7, 0.1);
    Case(6, m, nullptr, dir);
    auto n = Table(8, 3, 0.0, 0.1), o = Table(8, 3, 0.0, 0.1);
    o[0][5] += 1e-9;
    Case(7, n, &o, dir);
    auto p = Table(8, 3, 0.0, 0.1), q = Table(8, 4, 0.0, 0.1);
    Case(8, p, &q, dir);
    auto r = Table(11, 2, 0.6, 0.25), s = Table(11, 2, 0.1, 0.25);
    Case(9, r, &s, dir);
    auto t = Table(5, 3, 1.1, 0.2);
    Case(10, t, nullptr, dir);
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
# ChValidation prints its warnings and errors to the same stream: keep the data rows.
"$tmp/reference" "$tmp" | grep '^[0-4],' > "$out/utils-validation.csv"
