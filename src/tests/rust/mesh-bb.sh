#!/usr/bin/env bash
# Capture the active Barzilai-Borwein solves from the two frictional seam runs.
#   bash src/tests/rust/mesh-bb.sh /path/to/shared/chrono-build /path/to/output
#
# bb.csv has no header. Each row contains:
#   mu, scene, step, contact count, iterations, free velocity (6),
#   [bias, Jacobian (6), multiplier] for each of 3 rows per contact,
#   solved velocity (6).
# Velocities use world translation and local angular coordinates. Constraints
# follow Chrono's order. The bias is b in the Schur RHS -Cq * Mif - b.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
fixture=$(dirname "$0")/mesh-flight.sh

# Generate the original C++ fixture once and record both unobserved trajectories.
bash "$fixture" "$build" "$out/reference" - --seam-friction
"$out/reference/mesh-flight" --seam-slide > "$out/reference/slide.csv"

cat > "$out/observe.hpp" <<'CPP'
#include "chrono/solver/ChSolverBB.h"
#include <fstream>
#include <limits>

class ObservedBB final : public ChSolverBB {
  public:
    int step = 0;
    int contacts = 0;

    ObservedBB(double friction, int scene) : friction(friction), scene(scene) {
        rows.exceptions(std::ios::badbit | std::ios::failbit);
        rows.open("bb.csv", scene == 0 ? std::ios::trunc : std::ios::app);
        rows << std::setprecision(std::numeric_limits<double>::max_digits10);
    }

    double Solve(ChSystemDescriptor& sysd) override {
        const int n = sysd.CountActiveConstraints();
        if (!n)
            return ChSolverBB::Solve(sysd);
        if ((n != 3 && n != 6) || sysd.CountActiveVariables() != 6 || contacts)
            throw std::runtime_error("Expected one active solve for a single moving body");
        contacts = n / 3;

        // SchurComplementRHS writes Mif into the active variables. Restore
        // them before handing the descriptor to the original solver.
        ChVectorDynamic<> before, free_velocity, bias, rhs(n);
        sysd.FromVariablesToVector(before, true);
        sysd.SchurComplementRHS(rhs, &free_velocity);
        sysd.FromVectorToVariables(before);
        sysd.BuildBiVector(bias);
        ChSparseMatrix jac(n, 6);
        jac.setZero();
        sysd.PasteConstraintsJacobianMatrixInto(jac);

        const double result = ChSolverBB::Solve(sysd);
        ChVectorDynamic<> lambda, solved;
        sysd.FromConstraintsToVector(lambda, true);
        sysd.FromVariablesToVector(solved, true);
        rows << friction << ',' << scene << ',' << step << ',' << contacts << ',' << GetIterations();
        for (int j = 0; j < 6; ++j)
            rows << ',' << free_velocity(j);
        for (int i = 0; i < n; ++i) {
            rows << ',' << bias(i);
            for (int j = 0; j < 6; ++j)
                rows << ',' << jac.coeff(i, j);
            rows << ',' << lambda(i);
        }
        for (int j = 0; j < 6; ++j)
            rows << ',' << solved(j);
        rows << '\n';
        return result;
    }

  private:
    double friction;
    int scene;
    std::ofstream rows;
};
CPP

# Keep the model, simulation loop and reporting code identical. Fail if the
# expected insertion sites in the generated fixture change.
awk '
    /^void run\(/ {
        print "#include \"observe.hpp\""
        includes++
    }
    /sys.SetSolverType\(/ {
        print "    const int scene = 4 * cylinder + 2 * reverse + (envelope > 0);"
        print "    auto observer = std::make_shared<ObservedBB>(friction, scene);"
        print "    sys.SetSolver(observer);"
        constructors++
        next
    }
    /if \(!sys.DoStepDynamics\(dt\)\)/ {
        print "        observer->step = step;"
        print "        observer->contacts = 0;"
        starts++
    }
    { print }
    /ReportAllContacts\(report\)/ {
        print "        if (observer->contacts != report->count)"
        print "            throw std::runtime_error(\"Solver and contact counts differ\");"
        reports++
    }
    END { if (includes != 1 || constructors != 1 || starts != 1 || reports != 1) exit 1 }
' "$out/reference/mesh-flight.cpp" > "$out/mesh-bb.cpp"

setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    for inc in /usr/include/eigen3 /usr/local/include/eigen3; do
        if [[ -r "$inc/Eigen/Core" ]]; then eigen=$inc; break; fi
    done
fi
"${CXX:-$compiler}" -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-bb.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-bb"

cd "$out"
mkdir -p friction slide
(cd friction && ../mesh-bb --seam-friction) | cmp - reference/flight.csv
(cd slide && ../mesh-bb --seam-slide) | cmp - reference/slide.csv
cat friction/bb.csv slide/bb.csv > bb.csv
wc -l bb.csv
