#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-nastran.sh BUILD OUT (shared Chrono_core)
# ChFfrfNastranLoader::Load and ChFfrfNastranModel::GetNodeIndex (ChFfrfNastranLoader.h) on a five-grid export written
# here: GRID cards out of ID order in small, free and continued fields with Nastran reals (no E, D exponents), two
# CTETRA on two PSOLID and two MAT1 (E and NU; E and G), ignored PARAM, SPC1 and EIGRL cards, a G-set numbering that
# differs from the card and the ID order, and OUTPUT4 columns written from their first to their last nonzero.
# Writes OUT/fea-ffrf-nastran.bdf, .f06 and .op4 (the inputs), OUT/fea-ffrf-nastran.csv (headerless, one field per
# row: code,count,values; M and K as row,col,value triplets; codes from 0: grid_ids, positions, M, K, tetrahedra, element_ids, node_index) and OUT/fea-ffrf-nastran.txt, one line per malformed
# variant: "label<TAB>what()". The variants are built from the base files by the edits named in their labels; the
# Rust replay makes the same edits.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-nastran.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/nastran.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <vector>
#include "chrono/fea/ChFfrfNastranLoader.h"

using namespace chrono;
using namespace chrono::fea;
using Mat = Eigen::MatrixXd;

const std::vector<int> ids = {7, 12, 30, 41, 55};      // ascending grid IDs
const int first_row[] = {18, 0, 24, 6, 12};             // zero-based G-set row of component 1 of each grid
const int ng = 30;

std::string Deck(const std::string& extra, const std::string& grid12) {
    std::ostringstream s;
    s << "SOL 103\nCEND\nBEGIN BULK\n$ comment line\nPARAM,PRTDOF,1\nEIGRL   1                       4\n"
      << "GRID    30              1.-1    0.      .5\n"
      << grid12
      << "GRID,55,,1.0,1.0D0,1.0\n"
      << "GRID    7               0.      0.      0.      \n"
      << "GRID    41              0.      1.25+0  0.      \n"
      << "+       continued card is skipped\n"
      << "SPC1    1       123     7\n"
      << "PSOLID  1       11\n"
      << "PSOLID,2,22\n"
      << "MAT1    11      2.1+5           .27     7.8-3\n"
      << "MAT1,22,7.0E4,2.6E4,,2.7-3\n"
      << "CTETRA  101     1       7       12      30      41\n"
      << "CTETRA,102,2,12,30,41,55\n"
      << extra << "ENDDATA\n";
    return s.str();
}
const std::string grid12 = "GRID    12              1.0     0.      0.\n";

std::string Table(const std::function<void(std::ostringstream&, int, int)>& entry = nullptr) {
    std::ostringstream s;
    s << "header\n DEGREE OF FREEDOM TABLE SORTED ON GRID POINT (TDOF)\n\n EXTERNAL  INTERNAL\n GRD-COMP  GRD-COMP\n NUMBER    NUMBER  G\n\n";
    for (int i = 0; i < 5; ++i) {
        if (entry)
            entry(s, i, 0);
        else {
            s << "    " << ids[i] << "-1      " << i + 1 << "-1     " << first_row[i] + 1 << "\n";
            for (int c = 2; c <= 6; ++c)
                s << "        -" << c << "        -" << c << "     " << first_row[i] + c << "\n";
        }
        s << "\n";
    }
    s << " DEGREE OF FREEDOM TABLE SORTED ON INTERNAL SEQUENCE\n";
    return s.str();
}

Mat Nodes(bool mass) {
    Mat a = Mat::Zero(15, 15);
    for (int i = 0; i < 15; ++i)
        for (int j = 0; j < 15; ++j)
            a(i, j) = mass ? (i == j ? 1 + 0.25 * i : 0) : std::cos(0.3 * i * j) + (i == j ? 40 : 0);
    return a;
}

Mat Scatter(const Mat& nodes) {
    Mat g = Mat::Zero(ng, ng);
    for (int a = 0; a < 15; ++a)
        for (int b = 0; b < 15; ++b)
            g(first_row[a / 3] + a % 3, first_row[b / 3] + b % 3) = nodes(a, b);
    return g;
}

// Records of an OUTPUT4 file; options damage one part of it.
struct Op4Options {
    int rows = ng, type = 2, header_size_extra = 0, marker_damage = 0;
    bool truncate = false, skip_mgg = false, early_end = false, bad_column = false;
};

std::string Op4(const Mat& kgg, const Mat& mgg, const Op4Options& o = {}) {
    std::ostringstream out;
    auto record = [&](const std::vector<int32_t>& ints, const std::string& name, const std::vector<double>& values, int extra = 0) {
        int32_t size = int32_t(4 * ints.size() + name.size() + 8 * values.size() + extra);
        int32_t head = o.marker_damage ? o.marker_damage : size;
        out.write(reinterpret_cast<const char*>(&head), 4);
        out.write(reinterpret_cast<const char*>(ints.data()), 4 * ints.size());
        out.write(name.data(), name.size());
        out.write(reinterpret_cast<const char*>(values.data()), 8 * values.size());
        for (int i = 0; i < extra; ++i)
            out.put(' ');
        out.write(reinterpret_cast<const char*>(&size), 4);
    };
    std::vector<std::pair<std::string, Mat>> list{{"KGG     ", kgg}};
    if (!o.skip_mgg)
        list.push_back({"MGG     ", mgg});
    for (const auto& [name, matrix] : list) {
        record({int32_t(matrix.cols()), o.rows, 1, o.type}, name, {}, o.header_size_extra);
        for (int j = 0; j < matrix.cols(); ++j) {
            if (o.early_end && j == 3)
                break;
            int top = 0, bottom = int(matrix.rows()) - 1;
            while (top < bottom && matrix(top, j) == 0)
                ++top;
            while (bottom > top && matrix(bottom, j) == 0)
                --bottom;
            std::vector<double> values;
            for (int i = top; i <= bottom; ++i)
                values.push_back(matrix(i, j));
            record({j + 1, top + 1 + (o.bad_column && j == 2 ? ng : 0), 2 * int32_t(values.size())}, "", values);
        }
        if (!o.early_end)
            record({int32_t(matrix.cols()) + 1, 1, 2}, "", {0.0});
    }
    std::string s = out.str();
    if (o.truncate)
        s.resize(s.size() - 7);
    return s;
}

void Write(const std::string& file, const std::string& text) {
    std::ofstream(file, std::ios::binary) << text;
}

int main() {
    std::cout << std::setprecision(17);
    const Mat K = Scatter(Nodes(false)), M = Scatter(Nodes(true));
    const std::string bdf = Deck("", grid12), f06 = Table(), op4 = Op4(K, M);
    Write("fea-ffrf-nastran.bdf", bdf);
    Write("fea-ffrf-nastran.f06", f06);
    Write("fea-ffrf-nastran.op4", op4);
    auto model = ChFfrfNastranLoader::Load("fea-ffrf-nastran.bdf", "fea-ffrf-nastran.op4", "fea-ffrf-nastran.f06");
    const std::vector<std::string> names{"grid_ids", "positions", "M", "K", "tetrahedra", "element_ids", "node_index"};
    auto list = [&](const char* name, const std::vector<double>& v) {
        std::cout << std::find(names.begin(), names.end(), name) - names.begin() << ',' << v.size();
        for (double x : v)
            std::cout << ',' << x;
        std::cout << '\n';
    };
    list("grid_ids", std::vector<double>(model.grid_ids.begin(), model.grid_ids.end()));
    std::vector<double> p(model.positions.data(), model.positions.data() + model.positions.size());
    std::vector<double> rows;  // row-major copy
    for (int i = 0; i < model.positions.rows(); ++i)
        for (int k = 0; k < 3; ++k)
            rows.push_back(model.positions(i, k));
    list("positions", rows);
    for (auto [name, a] : {std::make_pair("M", &model.M), std::make_pair("K", &model.K)}) {
        std::vector<double> t;
        for (int o = 0; o < a->outerSize(); ++o)
            for (ChSparseMatrix::InnerIterator e(*a, o); e; ++e)
                t.insert(t.end(), {double(e.row()), double(e.col()), e.value()});
        list(name, t);
    }
    std::vector<double> tets;
    for (auto& t : model.tetrahedra)
        tets.insert(tets.end(), {double(t.nodes[0]), double(t.nodes[1]), double(t.nodes[2]), double(t.nodes[3]), t.young_modulus, t.poisson_ratio});
    list("tetrahedra", tets);
    list("element_ids", std::vector<double>(model.element_ids.begin(), model.element_ids.end()));
    list("node_index", {double(model.GetNodeIndex(7)), double(model.GetNodeIndex(41)), double(model.GetNodeIndex(55))});

    std::ofstream text("fea-ffrf-nastran.txt");
    auto variant = [&](const std::string& label, const std::string& b, const std::string& o, const std::string& f) {
        Write("v.bdf", b);
        Write("v.op4", o);
        Write("v.f06", f);
        try {
            ChFfrfNastranLoader::Load("v.bdf", "v.op4", "v.f06");
            text << label << "\tno exception\n";
        } catch (const std::exception& e) {
            text << label << '\t' << e.what() << '\n';
        }
    };
    variant("card_rbe2", Deck("RBE2    1       7       123     12\n", grid12), op4, f06);
    variant("grid_cp", Deck("", "GRID    12      3       1.0     0.      0.\n"), op4, f06);
    variant("grid_superelement", Deck("", "GRID    12              1.0     0.      0.              0       5\n"), op4, f06);
    variant("wtmass", Deck("PARAM,WTMASS,0.00259\n", grid12), op4, f06);
    variant("ctetra10", Deck("CTETRA,103,1,7,12,30,41,55\n", grid12), op4, f06);
    variant("mat1_one", Deck("MAT1,33,2.0+5\n", grid12), op4, f06);
    variant("bad_real", Deck("", "GRID    12              1.2.3   0.      0.\n"), op4, f06);
    variant("bad_integer", Deck("", "GRID    12x             1.0     0.      0.\n"), op4, f06);
    variant("tab", Deck("", "GRID\t12\t\t1.0\t0.\t0.\n"), op4, f06);
    variant("repeated_grid", Deck(grid12, grid12), op4, f06);
    variant("no_bulk", "SOL 103\nCEND\nGRID,1,,0.,0.,0.\n", op4, f06);
    variant("no_property", Deck("CTETRA,104,9,7,12,30,41\n", grid12), op4, f06);
    variant("unknown_grid", Deck("CTETRA,105,1,7,12,30,99\n", grid12), op4, f06);
    variant("f06_no_table", bdf, op4, "header\nno table here\n");
    variant("f06_second_table", bdf, op4, f06.substr(0, f06.rfind(" DEGREE")) + " DEGREE OF FREEDOM TABLE SORTED ON GRID POINT\n    7-1      1-1     19\n");
    variant("f06_scalar", bdf, op4, Table([](std::ostringstream& s, int i, int) {
        s << "    " << ids[i] << "-0      " << i + 1 << "-0     " << first_row[i] + 1 << "\n";
    }));
    variant("f06_missing", bdf, op4, Table([](std::ostringstream& s, int i, int) {
        s << "    " << ids[i] << "-1      " << i + 1 << "-1     " << first_row[i] + 1 << "\n";
        for (int c = 2; c <= (i == 2 ? 5 : 6); ++c)
            s << "        -" << c << "        -" << c << "     " << first_row[i] + c << "\n";
    }));
    Op4Options o;
    o.truncate = true;
    variant("op4_truncated", bdf, Op4(K, M, o), f06);
    o = {};
    o.marker_damage = -8;
    variant("op4_marker", bdf, Op4(K, M, o), f06);
    o = {};
    o.header_size_extra = 4;
    variant("op4_header", bdf, Op4(K, M, o), f06);
    o = {};
    o.rows = -ng;
    variant("op4_sparse", bdf, Op4(K, M, o), f06);
    o = {};
    o.type = 1;
    variant("op4_single", bdf, Op4(K, M, o), f06);
    o = {};
    o.bad_column = true;
    variant("op4_column", bdf, Op4(K, M, o), f06);
    o = {};
    o.early_end = true;
    variant("op4_early_end", bdf, Op4(K, M, o), f06);
    o = {};
    o.skip_mgg = true;
    variant("op4_no_mgg", bdf, Op4(K, M, o), f06);
    Mat bad = K;
    bad(first_row[2] + 4, first_row[2] + 4) = std::numeric_limits<double>::quiet_NaN();
    variant("op4_nan", bdf, Op4(bad, M), f06);
    bad = K;
    bad(first_row[1] + 3, first_row[1] + 3) = 1;
    variant("op4_rotational", bdf, Op4(bad, M), f06);
    variant("op4_size", bdf, Op4(K.topLeftCorner(24, 24), M.topLeftCorner(24, 24)), f06);
    try {
        model.GetNodeIndex(8);
    } catch (const std::exception& e) {
        text << "node_index_unknown\t" << e.what() << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/nastran.cpp" \
    -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/nastran"
(cd "$tmp" && "$tmp/nastran" > fea-ffrf-nastran.csv)
cp "$tmp"/fea-ffrf-nastran.{bdf,f06,op4,csv,txt} "$out/"
