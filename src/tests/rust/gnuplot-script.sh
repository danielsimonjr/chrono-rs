#!/usr/bin/env bash
# Usage: bash gnuplot-script.sh BUILD OUT (shared Chrono_core)
# Every command of postprocess::ChGnuPlot in one script: raw commands, the
# three colour sequences and an unknown one, labels, legend, grid, ranges
# with automatic bounds, aspect, window title, canvas, data, matrix, table,
# function and derivative plots, file plots, replot, the output terminals,
# subplots with ignored indices, data block names that collide across
# subplots, and the flush. OUT/gnuplot-script.csv has
# one row per script line: line number and the bytes in hexadecimal.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/gnuplot-script.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/gnuplot.cpp" <<'CPP'
#include <fstream>
#include <iostream>
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono_postprocess/ChGnuPlot.h"
using namespace chrono;

// Read the script as the destructor writes it, without starting gnuplot.
struct Probe : postprocess::ChGnuPlot {
    using ChGnuPlot::ChGnuPlot;
    std::string Finish() {
        FlushPlots(m_commandfile);
        return m_commandfile;
    }
};

int main(int argc, char** argv) {
    std::string text;
    {
        Probe g(std::string(argv[1]) + "/unused.gpl");
        g.SetCommand("set samples 50");
        g << "set key left" << "set border 3";
        g.SetColorSequence(0);
        g.SetColorSequence(1);
        g.SetTitle("All commands");
        g.SetLabelX("t [s]");
        g.SetLabelY("y [m]");
        g.SetLabelY2("v [m/s]");
        g.SetLabelZ("z");
        g.SetLegend("bottom right box opaque");
        g.HideLegend();
        g.SetGrid(false, 2.5, ChColor(.25f, 1.f, 0.f));
        g.SetGrid();
        g.SetRangeX(-1.5, 2.25);
        g.SetRangeY(-0.0, 1e20, true, false);
        g.SetRangeY2(0.125, -3, false, true);
        g.SetRangeZ(0, 0, true, true);
        g.SetAspectRatio(-1);
        g.SetAspectRatio(0.6180339887);
        g.SetAxesSquare(true);
        g.SetAxesSquare(false);
        g.SetAxesEqual();
        g.SetOutputWindowTitle("Window");
        g.SetCanvasSize(800, 600);
        g.Plot(std::vector<double>{-0.0, 1e-7, 123456.7890125}, std::vector<double>{-2.5e-7, 5e-7, -1}, "vector", " with points ");
        g.Plot("data.dat", 1, 3, "file", " with points ");
        g.Plot(std::vector<double>{1, 2}, std::vector<double>{3, 4});
        g.Replot();
        g.OutputWindow(1, false);
        ChMatrixDynamic<> m(2, 3);
        m << 1, 2, 3, 4, 5, 6;
        g.Plot(m, 2, 0, "matrix");
        g.OutputWindow(2, true);
        ChFunctionInterp table;
        table.AddPoint(0.5, 2);
        table.AddPoint(-1, 0.25);
        table.AddPoint(3, -4);
        g.Plot(table, "table", " with linespoints ");
        g.OutputPNG("a.png", 640, 480);
        ChFunctionPoly poly;
        poly.SetCoefficients({1, -2, 0.5});
        g.Plot(poly, 0, 1, 0.1, "poly");
        g.Plot(poly, 1, -0.5, 0.25, 0.25, "der1");
        g.Plot(poly, 2, 0, 0.3, 0.1, "der2");
        g.Plot(poly, 5, 0, 0.2, 0.1, "der5");
        g.Plot(poly, 0, 1, 1, 0.5, "empty");
        g.OutputPDF("b.pdf");
        g.OutputEPS("c.eps", 5, 2.5, false);
        g.OutputEPS("d.eps");
        g.OutputCustomTerminal("e.svg", "set terminal svg size 350,262\n");
        g.OutputPNG("f.png");
        g.StartSubplot(2, 2, 0);
        g.Plot(std::vector<double>{0}, std::vector<double>{0}, "s0");
        g.StartSubplot(2, 2, 1);
        g.Plot(std::vector<double>{1}, std::vector<double>{1}, "s1");
        g.Plot(std::vector<double>{1}, std::vector<double>{2}, "s1b");
        g.StartSubplot(2, 2, 2);
        g.StartSubplot(2, 2, 1);  // behind the current index: ignored
        g.StartSubplot(2, 2, 4);  // out of range: ignored
        g.Plot(std::vector<double>{2}, std::vector<double>{2}, "s2");
        g.StartSubplot(2, 2, 3);
        g.Plot(std::vector<double>{3}, std::vector<double>{3}, "s3");
        g.EndSubplot();
        g.EndSubplot();
        g.SetColorSequence(2);
        g.SetColorSequence(3);
        // Data block names $x<idx><i> collide: plot 11 of subplot 1 and plot 1
        // of subplot 11 are both $x111.
        g.StartSubplot(4, 3, 0);
        g.StartSubplot(4, 3, 1);
        for (int k = 0; k < 12; ++k)
            g.Plot(std::vector<double>{double(k)}, std::vector<double>{1}, "p" + std::to_string(k));
        for (int k = 2; k <= 11; ++k)  // FlushPlots throws on a skipped index
            g.StartSubplot(4, 3, k);
        g.Plot(std::vector<double>{0}, std::vector<double>{9}, "q0");
        g.Plot(std::vector<double>{1}, std::vector<double>{9}, "q1");
        g.EndSubplot();
        text = g.Finish();
    }
    std::ofstream(std::string(argv[1]) + "/script.gpl") << text;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/gnuplot.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/gnuplot"
"$tmp/gnuplot" "$tmp" 2> /dev/null
python3 - "$tmp/script.gpl" "$out/gnuplot-script.csv" <<'PY'
import sys
lines = open(sys.argv[1], "rb").read().split(b"\n")
with open(sys.argv[2], "w") as out:
    for number, line in enumerate(lines):
        out.write(f"{number},{line.hex()}\n")
PY
