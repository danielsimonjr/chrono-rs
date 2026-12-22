#!/usr/bin/env bash
# Usage: modal-rigid.sh BUILD OUT. Rows: id, system (n, m, M, R, K, Cq), then ChModalProblem scales and solves at a
# negative shift, then ChRigidBodyModes: count, rounding error, frequencies, scaled and original modes by columns.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/main.cpp" <<'CPP'
#include "modal-problems.h"
#include "chrono/solver/ChModalProblem.h"
#include "chrono/solver/ChRigidBodyModes.h"
using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id <= 12; id++) {
        const ModalSystem s = modal_system(id);
        std::cout << id;
        emit_system(s);
        ChModalProblem problem(s.M, s.K, s.Cq, true);
        const int n = problem.GetNumCoordinates();
        std::cout << ',' << problem.GetNumMasses() << ',' << problem.GetMeanStiffness();
        emit_vector(problem.GetCoordinateScales());
        emit_vector(problem.GetConstraintScales());
        problem.Factorize(-0.1 * problem.GetMeanStiffness());
        ChVectorDynamic<> f(n);
        for (int i = 0; i < n; i++)
            f(i) = std::sin(i + 1.0);
        emit_vector(problem.Solve(f).eval());
        emit_vector(problem.GetMultipliers(0.3 * problem.GetMeanStiffness(), f));
        ChRigidBodyModes rigid;
        rigid.Find(s.M, s.K, s.Cq);
        std::cout << ',' << rigid.GetNumModes() << ',' << rigid.GetRoundingError();
        emit_vector(Eigen::Map<const Eigen::VectorXd>(rigid.GetFrequencies().data(), rigid.GetFrequencies().size()));
        for (int c = 0; c < rigid.GetNumModes(); c++)
            emit_vector(rigid.GetScaledModes().col(c));
        for (int c = 0; c < rigid.GetNumModes(); c++)
            emit_vector(rigid.GetModes().col(c));
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$here" -I"$root/src" -I"$build" -isystem "$eigen" "$out/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/modal-rigid"
"$out/modal-rigid" > "$out/cpp.csv"
