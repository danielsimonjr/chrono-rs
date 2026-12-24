#!/usr/bin/env bash
# Usage: bash gnuplot-run.sh BUILD OUT (shared Chrono_core)
# What the destructor of postprocess::ChGnuPlot runs, compiled with CHRONO_HAS_GNUPLOT
# and a stand-in gnuplot first on PATH that records its arguments and the script file.
#   scene 0: the default file name and persistence, a plot flushed with FlushPlots(),
#            a second plot that the destructor flushes.
#   scene 1: the file name "run plot.gpl", SetPersist(false), a PNG output and a plot.
#   scene 2: no plot; SetPersist(false) then SetPersist(true).
# OUT/gnuplot-run.csv, one row per line: scene, part (0 the script file name, 1 the
# arguments of gnuplot separated by spaces, 2 the script), line number and the bytes of
# the line in hexadecimal.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/gnuplot-run.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/bin" "$tmp/work"
# The stand-in: the scene number comes from the environment of the program.
cat > "$tmp/bin/gnuplot" <<'SH'
#!/usr/bin/env bash
dir="$GNUPLOT_RECORD/$GNUPLOT_SCENE"
mkdir -p "$dir"
printf '%s' "$1" > "$dir/file"
printf '%s' "$*" > "$dir/args"
cp -- "$1" "$dir/script"
touch "$dir/done"
SH
chmod +x "$tmp/bin/gnuplot"
cat > "$tmp/run.cpp" <<'CPP'
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>
#include "chrono_postprocess/ChGnuPlot.h"
using namespace chrono::postprocess;
// Each scene in its own directory: gnuplot runs in the background and reads the file later.
static void Scene(const char* n) {
    setenv("GNUPLOT_SCENE", n, 1);
    std::filesystem::create_directories(std::string("../") + n);
    std::filesystem::current_path(std::string("../") + n);
}
int main() {
    Scene("0");
    {
        ChGnuPlot g;
        g.SetTitle("first");
        g.Plot(std::vector<double>{0, 1.5}, std::vector<double>{2, -3.25}, "a", " with lines");
        g.FlushPlots();
        g.SetCommand("set grid");
        g.Plot(std::vector<double>{4}, std::vector<double>{5}, "b");
    }
    Scene("1");
    {
        ChGnuPlot g("run plot.gpl");
        g.SetPersist(false);
        g.OutputPNG("out.png", 320, 200);
        g.Plot(std::vector<double>{1, 2}, std::vector<double>{3, 4}, "c");
    }
    Scene("2");
    {
        ChGnuPlot g;
        g.SetPersist(false);
        g.SetPersist(true);
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DCHRONO_HAS_GNUPLOT -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/run.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/run"
(cd "$tmp/work" && PATH="$tmp/bin:$PATH" GNUPLOT_RECORD="$tmp/record" "$tmp/run")
# The destructor starts gnuplot in the background: wait for the three records.
for scene in 0 1 2; do
    for _ in $(seq 100); do [ -e "$tmp/record/$scene/done" ] && break; sleep 0.1; done
    [ -e "$tmp/record/$scene/done" ] || { echo "no gnuplot run for scene $scene" >&2; exit 1; }
done
python3 - "$tmp/record" "$out/gnuplot-run.csv" <<'PY'
import sys
from pathlib import Path
record = Path(sys.argv[1])
with open(sys.argv[2], "w") as out:
    for scene in range(3):
        for part, name in enumerate(["file", "args", "script"]):
            for number, line in enumerate((record / str(scene) / name).read_bytes().split(b"\n")):
                out.write(f"{scene},{part},{number},{line.hex()}\n")
PY
