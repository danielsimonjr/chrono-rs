#!/usr/bin/env bash
# Restart a fresh C++ world for each of the 2048 exported steps per seam run.
#   bash src/tests/rust/mesh-restart.sh BUILD OUT
# Original C++ trajectories are reference/flight.csv and reference/slide.csv.
# Compare {friction,slide}/flight.csv with one-step native or Wasm predictions
# from the corresponding original trajectory. Each iterations.csv records
# scene (4*cylinder + 2*reverse + nonzero envelope), step, contacts and BB steps.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
bash "$(dirname "$0")/mesh-flight.sh" "$build" "$out/reference" - --seam-friction
"$out/reference/mesh-flight" --seam-slide > "$out/reference/slide.csv"

cat > "$out/restart.hpp" <<'CPP'
#include <algorithm>
#include <fstream>
#include <sstream>

std::ofstream iterations;

// Match rust/src/math.rs for finite, near-unit input quaternions. A one-bit
// change in the normalized pose can change the stopping iterate of ChSolverBB.
double corrected_hypot(double x, double y) {
    double a = std::max(std::abs(x), std::abs(y));
    double b = std::min(std::abs(x), std::abs(y));
    if (b == 0 || b <= a * 0x1p-53)
        return a;
    const double scale = a < 0x1p-450 ? 0x1p600 : 1.;
    a *= scale;
    b *= scale;
    const double h = std::sqrt(a * a + b * b);
    double error;
    if (h <= 2 * b) {
        const double d = h - b;
        error = a * (2 * d - a) + (d - 2 * (a - b)) * d;
    } else {
        const double d = h - a;
        error = (4 * d - b) * b + d * d + 2 * d * (a - 2 * b);
    }
    return (h - error / (2 * h)) / scale;
}

void restore(ChBody& body, bool cylinder, bool reverse, double envelope, int step) {
    std::string line;
    std::getline(std::cin, line);
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream input(line);
    double r[17];
    for (double& x : r)
        if (!(input >> x) || !std::isfinite(x))
            throw std::runtime_error("Missing or invalid pre-step state");
    if (r[0] != cylinder || r[1] != reverse || r[2] != envelope || r[3] != step)
        throw std::runtime_error("Unexpected input scene or step");
    const double h = corrected_hypot(corrected_hypot(r[7], r[8]), corrected_hypot(r[9], r[10]));
    if (!(std::abs(h - 1) < 1e-9))
        throw std::runtime_error("Invalid orientation");
    body.SetPos({r[4], r[5], r[6]});
    body.SetRot(ChQuaterniond(r[7] / h, r[8] / h, r[9] / h, r[10] / h));
    body.SetPosDt({r[11], r[12], r[13]});
    // ChBody stores qdot. Reading back world spin can round the input again.
    body.SetAngVelParent({r[14], r[15], r[16]});
}

void begin_trace() {
    std::string header;
    if (!std::getline(std::cin, header) || std::count(header.begin(), header.end(), ',') != 52)
        throw std::runtime_error("Expected a seam trajectory");
    iterations.exceptions(std::ios::badbit | std::ios::failbit);
    iterations.open("iterations.csv");
    iterations << "scene,step,count,iterations\n";
}
CPP

# Move the step loop around world construction. Preserve the fixture's model,
# integration, contact reporting order, momentum and friction-cone checks.
awk '
    /^void run\(/ {
        print "#include \"restart.hpp\""
        print
        print "    int at_limit = 0;"
        print "    const int scene = 4 * cylinder + 2 * reverse + (envelope > 0);"
        print "    for (int step = 0; step < 256; ++step) {"
        runs++
        next
    }
    /\/\/ The initial gap/, /body->SetPosDt\(/ {
        if (/body->SetPosDt\(/) {
            print "    restore(*body, cylinder, reverse, envelope, step);"
            restored++
        }
        next
    }
    /int at_limit = 0;/ { limits++; next }
    /for \(int step = 0;/ { loops++; next }
    { print }
    /ReportAllContacts\(report\)/ {
        print "        iterations << scene << \",\" << step << \",\" << report->count << \",\" << solver->GetIterations() << \"\\n\";"
        reports++
    }
    /^int main\(/ { print "    begin_trace();"; mains++ }
    END {
        if (runs != 1 || restored != 1 || limits != 1 || loops != 1 || reports != 1 || mains != 1)
            exit 1
    }
' "$out/reference/mesh-flight.cpp" > "$out/mesh-restart.cpp"

setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    for inc in /usr/include/eigen3 /usr/local/include/eigen3; do
        if [[ -r "$inc/Eigen/Core" ]]; then eigen=$inc; break; fi
    done
fi
"${CXX:-$compiler}" -O0 -g0 -ffp-contract=off -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-restart.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-restart"

cd "$out"
mkdir -p friction slide
(cd friction && ../mesh-restart --seam-friction < ../reference/flight.csv > flight.csv)
(cd slide && ../mesh-restart --seam-slide < ../reference/slide.csv > flight.csv)
