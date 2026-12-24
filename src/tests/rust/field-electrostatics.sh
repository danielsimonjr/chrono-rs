#!/usr/bin/env bash
# Usage: bash field-electrostatics.sh BUILD OUT [chrono_rs.wasm]
# Reproduce demo_FEA_electrostatics.cpp without the visualization loop.
# OUT/field-electrostatics.csv, in compact source order:
#   nodes, elements, IMPV1 charge, IMPV2 charge, energy, min V, max V
#   one row per active node: electrode (0 free, 1 IMPV1, 2 IMPV2), V, K*V
#   one row per tetrahedron: four zero-based corner IDs, plus E xyz every 257th cell from 0
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/field-electrostatics.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/fea/ChContinuumElectrostatics.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChMeshFileLoader.h"
#include "chrono/fea/ChNodeFEAxyzP.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace chrono;
using namespace chrono::fea;

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    ChSystemSMC sys;
    sys.SetNumThreads(1);
    sys.SetGravityY();
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    auto dielectric = chrono_types::make_shared<ChContinuumElectrostatics>();
    dielectric->SetPermittivity(1);
    std::map<std::string, std::vector<std::shared_ptr<ChNodeFEAbase>>> sets;
    ChMeshFileLoader::FromAbaqusFile(mesh, argv[1], dielectric, sets);
    const auto n = mesh->GetNumNodes();
    const auto m = mesh->GetNumElements();
    std::vector<int> electrode(n);
    for (int k = 1; k <= 2; ++k) {
        for (const auto& base : sets.at(k == 1 ? "IMPV1" : "IMPV2")) {
            auto node = std::dynamic_pointer_cast<ChNodeFEAxyzP>(base);
            if (!node || node->IsFixed()) throw std::runtime_error("unexpected electrode node");
            node->SetFixed(true);
            node->SetFieldVal(k == 1 ? 0 : 21);
            electrode.at(node->GetIndex() - 1) = k;
        }
    }
    sys.Add(mesh);
    auto solver = chrono_types::make_shared<ChSolverMINRES>();
    sys.SetSolver(solver);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-20);
    solver->EnableDiagonalPreconditioner(true);
    if (!sys.DoStaticLinear()) throw std::runtime_error("static solve failed");

    // Chrono returns -K*V as internal forces. Integrate epsilon |grad V|^2/2
    // independently of the charges, using the constant gradient of each cell.
    std::vector<double> reaction(n);
    std::vector<int> compact(n, -1);
    std::vector<std::array<unsigned, 4>> cells(m);
    double energy = 0;
    for (unsigned e = 0; e < m; ++e) {
        auto cell = std::dynamic_pointer_cast<ChElementTetraCorot_4_P>(mesh->GetElement(e));
        if (!cell) throw std::runtime_error("expected a linear Poisson tetrahedron");
        ChVectorDynamic<> internal(4);
        cell->ComputeInternalForces(internal);
        for (int j = 0; j < 4; ++j) {
            unsigned i = cell->GetNode(j)->GetIndex() - 1;
            cells[e][j] = i;
            compact.at(i) = 0;
            reaction.at(i) -= internal[j];
        }
        energy += 0.5 * dielectric->GetPermittivity() * cell->GetVolume() * cell->GetPgradient().squaredNorm();
    }

    // The C++ loader retains unused prescribed midside nodes. They have
    // no contribution. Compare only the corners used by both importers.
    int count = 0;
    std::array<int, 3> size{};
    std::array<double, 3> charge{};
    double minimum = std::numeric_limits<double>::infinity();
    double maximum = -minimum;
    double residual = 0;
    auto potential = [&](unsigned i) {
        return std::dynamic_pointer_cast<ChNodeFEAxyzP>(mesh->GetNode(i))->GetFieldVal();
    };
    for (unsigned i = 0; i < n; ++i) {
        if (compact[i] < 0) {
            if (!electrode[i] || reaction[i] != 0) throw std::runtime_error("unconnected active node");
            continue;
        }
        compact[i] = count++;
        if (!std::isfinite(potential(i)) || !std::isfinite(reaction[i]))
            throw std::runtime_error("nonfinite solution");
        ++size[electrode[i]];
        charge[electrode[i]] += reaction[i];
        if (!electrode[i]) residual = std::max(residual, std::abs(reaction[i]));
        minimum = std::min(minimum, potential(i));
        maximum = std::max(maximum, potential(i));
    }
    std::cout << std::setprecision(17) << count << " of " << n << " nodes, " << m
              << " cells, " << size[1] << "/" << size[2] << " electrode nodes, charges " << charge[1] << ", " << charge[2]
              << " C, energy " << energy << " J, max free residual " << residual << " C\n";
    if (count != 4572 || m != 23745 || size[1] != 669 || size[2] != 148 ||
        !(charge[1] < 0 && charge[2] > 0 && energy > 0) ||
        residual > 1e-10 || std::abs(charge[1] + charge[2]) > 1e-8 ||
        std::abs(energy - 10.5 * charge[2]) > 1e-8)
        throw std::runtime_error("electrostatic balance failed");

    std::ofstream csv(argv[2]);
    csv << std::setprecision(17) << count << ',' << m << ',' << charge[1] << ',' << charge[2] << ','
        << energy << ',' << minimum << ',' << maximum << '\n';
    for (unsigned i = 0; i < n; ++i)
        if (compact[i] >= 0) csv << electrode[i] << ',' << potential(i) << ',' << reaction[i] << '\n';
    for (unsigned e = 0; e < m; ++e) {
        for (int j = 0; j < 4; ++j) csv << (j ? "," : "") << compact[cells[e][j]];
        if (e % 257 == 0) {
            auto cell = std::static_pointer_cast<ChElementTetraCorot_4_P>(mesh->GetElement(e));
            auto gradient = cell->GetPgradient();
            for (int j = 0; j < 3; ++j) csv << ',' << -gradient[j];
        }
        csv << '\n';
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
deck="$root/data/fea/electrostatics.INP"
# Match Windows text-mode input on every platform. On Unix,
# ChMeshFileLoader::FromAbaqusFile discards an entire NSET token if it
# ends in CR, losing the last electrode ID on each CRLF-terminated line.
# The Rust importer accepts both line endings directly.
LC_ALL=C sed $'s/\\r$//' "$deck" > "$tmp/electrostatics.INP"
"$tmp/reference" "$tmp/electrostatics.INP" "$out/field-electrostatics.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/field_electrostatics.mjs" "$3" "$out/field-electrostatics.csv" "$deck"
fi
