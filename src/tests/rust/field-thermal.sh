#!/usr/bin/env bash
# Usage: bash field-thermal.sh BUILD OUT [chrono_rs.wasm]
# Full beam and boundary conditions of demo_FEA_thermal.cpp. Assemble
# ChElementTetraCorot_4_P matrices, then use a direct backward Euler solve
# to isolate capacity behavior from the demo's iterative solver tolerance.
# OUT/field-thermal.csv: step, time, stored heat, 1/2 T'KT, heat rates at
# base and tip, node 180 temperature, min and max temperature. At steps
# 1, 501 and multiples of 50 append all 208 temperatures then 208 reactions.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/field-thermal.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/fea/ChContinuumThermal.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChMeshFileLoader.h"
#include "chrono/fea/ChNodeFEAxyzP.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace chrono;
using namespace chrono::fea;

int main(int argc, char** argv) {
    if (argc != 4) return 1;
    ChSystemSMC sys;
    sys.SetNumThreads(1);
    sys.SetGravityY();
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChContinuumThermal>();
    material->SetSpecificHeatCapacity(2);
    material->SetThermalConductivity(200);
    ChMeshFileLoader::FromTetGenFile(mesh, argv[1], argv[2], material);
    const int n = mesh->GetNumNodes();
    if (n != 208 || mesh->GetNumElements() != 450 || material->Get_DtMultiplier() != 2000)
        throw std::runtime_error("unexpected beam or material");

    std::vector<std::shared_ptr<ChNodeFEAxyzP>> nodes;
    Eigen::VectorXd T(n), Q(n);
    for (int i = 0; i < n; ++i) {
        auto node = std::dynamic_pointer_cast<ChNodeFEAxyzP>(mesh->GetNode(i));
        node->SetPos(node->GetPos() * ChVector3d(3, 1, 3));
        if (i == 180) node->SetLoad(20);
        if (i >= n - 2 || node->GetPos().y() < 0.01) {
            node->SetFixed(true);
            node->SetFieldVal(i >= n - 2 ? 0.5 : 10);
        }
        T[i] = node->GetFieldVal();
        Q[i] = node->GetLoad();
        nodes.push_back(node);
    }
    sys.Add(mesh);
    auto solver = chrono_types::make_shared<ChSolverMINRES>();
    sys.SetSolver(solver);
    solver->SetMaxIterations(150);
    solver->SetTolerance(1e-6);
    solver->EnableDiagonalPreconditioner(true);
    solver->EnableWarmStart(true);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.Setup();

    Eigen::MatrixXd K = Eigen::MatrixXd::Zero(n, n);
    Eigen::MatrixXd C = Eigen::MatrixXd::Zero(n, n);
    for (unsigned e = 0; e < mesh->GetNumElements(); ++e) {
        auto cell = std::dynamic_pointer_cast<ChElementTetraCorot_4_P>(mesh->GetElement(e));
        if (!cell || !(cell->GetVolume() > 0)) throw std::runtime_error("uninitialized cell");
        ChMatrixDynamic<> k(4, 4), c(4, 4);
        cell->ComputeKRMmatricesGlobal(k, 1, 0, 0);
        cell->ComputeKRMmatricesGlobal(c, 0, 1, 0);
        for (int i = 0; i < 4; ++i) {
            auto a = cell->GetNode(i)->GetIndex() - 1;
            for (int j = 0; j < 4; ++j) {
                auto b = cell->GetNode(j)->GetIndex() - 1;
                K(a, b) += k(i, j);
                C(a, b) += c(i, j);
            }
        }
    }
    if (!C.isDiagonal() || std::abs(C.sum() - 86.4) > 1e-10)
        throw std::runtime_error("unexpected lumped capacity");
    constexpr double dt = 0.01;
    Eigen::MatrixXd A = K + C / dt;
    for (int i = 0; i < n; ++i) {
        if (!nodes[i]->IsFixed()) continue;
        A.row(i).setZero();
        A.col(i).setZero();
        A(i, i) = 1;
    }
    Eigen::LLT<Eigen::MatrixXd> factor(A);
    if (factor.info() != Eigen::Success) throw std::runtime_error("factorization failed");

    std::ofstream csv(argv[3]);
    csv << std::setprecision(17);
    double time = 0;
    double error = 0;
    // The original loop stops after the first time strictly greater than 5 s.
    for (int step = 1; time <= 5; ++step) {
        Eigen::VectorXd rhs = Q - K * T;
        for (int i = 0; i < n; ++i)
            if (nodes[i]->IsFixed()) rhs[i] = 0;
        double old = (C * T).sum();
        Eigen::VectorXd change = factor.solve(rhs);
        T += change;
        time += dt;
        Eigen::VectorXd reactions = K * T + C * change / dt - Q;
        double heat = (C * T).sum();
        double base = 0, tip = 0;
        for (int i = 0; i < n; ++i) {
            if (i >= n - 2) tip += reactions[i];
            else if (nodes[i]->IsFixed()) base += reactions[i];
            else if (std::abs(reactions[i]) > 1e-10) throw std::runtime_error("large residual");
        }
        if (!T.allFinite() || std::abs(heat - old - dt * (base + tip + 20)) > 1e-10)
            throw std::runtime_error("heat balance failed");
        // Independently cross-check the first steps with the live demo solver.
        if (step <= 10) {
            if (!sys.DoStepDynamics(dt)) throw std::runtime_error("step failed");
            for (int i = 0; i < n; ++i)
                if (const double delta = std::abs(T[i] - nodes[i]->GetFieldVal()); delta <= 1e-5)
                    error = std::max(error, delta);
                else
                    throw std::runtime_error("demo MINRES disagrees with assembled solve");
        }
        csv << step << ',' << time << ',' << heat << ',' << 0.5 * T.dot(K * T)
            << ',' << base << ',' << tip << ',' << T[180] << ',' << T.minCoeff() << ',' << T.maxCoeff();
        if (step == 1 || step == 501 || step % 50 == 0) {
            for (int i = 0; i < n; ++i) csv << ',' << T[i];
            for (int i = 0; i < n; ++i) csv << ',' << reactions[i];
        }
        csv << '\n';
    }
    std::cout << "First 10 steps vs demo MINRES, max temperature difference " << error << " K\n";
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
beam="$root/data/fea/beam"
"$tmp/reference" "$beam.node" "$beam.ele" "$out/field-thermal.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/field_thermal.mjs" "$3" "$out/field-thermal.csv" "$beam"
fi
