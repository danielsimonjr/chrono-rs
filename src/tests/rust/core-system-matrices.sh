#!/usr/bin/env bash
# bash core-system-matrices.sh BUILD OUT. ChSystem::GetMassMatrix, GetStiffnessMatrix, GetDampingMatrix,
# GetConstraintJacobianMatrix and WriteSystemMatrices on a ChSystemNSC: a fixed ground, body A (2 kg, inertia
# 0.4, 0.7, 1.1 kg m2, turned by 0.3 rad about (1, 2, 3)), body B (1.5 kg, inertia 0.2, 0.3, 0.4 kg m2) and body C
# (1 kg) asleep, a ChLinkDistance from the ground to A, a ChLinkDistance from A to B and a ChLinkTSDA (50 N/m,
# 0.5 N s/m) from the ground to B. Scene 0 is the initial state; in scene 1 A moves to (1.1, 0.4, 0.1) turned by
# 0.5 rad about (0, 1, 1) and B to (2.2, -0.1, 0.6) after the links are made. Each row: scene, matrix (0 M, 1 K, 2 R, 3 Cq from the getters with 17 digits; 4 to 7 the same
# matrices as WriteSystemMatrices writes them, one-indexed, with 12 digits), row, column, value, for each nonzero entry
# in the order of the row-major matrix; the files also hold the extent record of StreamOut. Then the row: scene, -1,
# number of active variables, number of constraints, 0.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-system-matrices.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

static void print(int scene, int kind, ChSparseMatrix& m) {
    for (int k = 0; k < m.outerSize(); ++k)
        for (ChSparseMatrix::InnerIterator it(m, k); it; ++it)
            if (it.value() != 0)
                std::cout << scene << ',' << kind << ',' << it.row() << ',' << it.col() << ',' << it.value() << '\n';
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const std::string dir = argv[1];
    for (int scene : {0, 1}) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration({0, -9.81, 0});
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        sys.SetSleepingAllowed(true);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        auto a = chrono_types::make_shared<ChBody>();
        a->SetMass(2);
        a->SetInertiaXX(ChVector3d(0.4, 0.7, 1.1));
        a->SetPos({1, 0.5, 0});
        a->SetRot(QuatFromAngleAxis(0.3, ChVector3d(1, 2, 3).GetNormalized()));
        sys.AddBody(a);
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(1.5);
        b->SetInertiaXX(ChVector3d(0.2, 0.3, 0.4));
        b->SetPos({2, 0, 0.5});
        b->SetPosDt({0, 0, 0.5});
        sys.AddBody(b);
        auto c = chrono_types::make_shared<ChBody>();
        c->SetPos({5, 0, 0});
        sys.AddBody(c);
        auto rod1 = chrono_types::make_shared<ChLinkDistance>();
        rod1->Initialize(ground, a, false, ChVector3d(0, 1, 0), a->TransformPointLocalToParent({-0.2, 0.1, 0}));
        sys.AddLink(rod1);
        auto rod2 = chrono_types::make_shared<ChLinkDistance>();
        rod2->Initialize(a, b, false, a->TransformPointLocalToParent({0.1, 0, 0.05}), ChVector3d(2, 0, 0.5));
        sys.AddLink(rod2);
        auto spring = chrono_types::make_shared<ChLinkTSDA>();
        spring->Initialize(ground, b, true, ChVector3d(2, 1, 0), ChVector3d(0, 0, 0));
        spring->SetSpringCoefficient(50);
        spring->SetDampingCoefficient(0.5);
        sys.AddLink(spring);
        c->SetSleeping(true);
        if (scene == 1) {
            a->SetPos({1.1, 0.4, 0.1});
            a->SetRot(QuatFromAngleAxis(0.5, ChVector3d(0, 1, 1).GetNormalized()));
            b->SetPos({2.2, -0.1, 0.6});
        }
        sys.Setup();
        sys.Update();
        sys.DescriptorPrepareInject();
        ChSparseMatrix m, k, r, cq;
        sys.GetMassMatrix(m);
        sys.GetStiffnessMatrix(k);
        sys.GetDampingMatrix(r);
        sys.GetConstraintJacobianMatrix(cq);
        print(scene, 0, m);
        print(scene, 1, k);
        print(scene, 2, r);
        print(scene, 3, cq);
        const std::string path = dir + "/scene" + std::to_string(scene);
        sys.WriteSystemMatrices(true, true, true, true, path, true);
        int kind = 4;
        for (const char* name : {"_M.dat", "_K.dat", "_R.dat", "_Cq.dat"}) {
            std::ifstream file(path + name);
            std::string row, col, value;
            while (file >> row >> col >> value)
                std::cout << scene << ',' << kind << ',' << row << ',' << col << ',' << value << '\n';
            ++kind;
        }
        std::cout << scene << ",-1," << m.rows() << ',' << cq.rows() << ",0\n";
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" > "$out/core-system-matrices.csv"
