#!/usr/bin/env bash
# Usage: bash system-solver-matrices.sh BUILD OUT (shared Chrono_core)
# The files that ChSystem::EnableSolverMatrixWrite writes, in system-solver-matrices.txt: a line "scene S step K file NAME"
# before the text of each file, the files in the order of their names. Scene 0 has a PSOR solver (100000 iterations,
# tolerance 1e-14), scene 1 a ChSolverSparseLU, scene 2 is scene 0 without a link. Two steps of 0.01 s with files, then one
# after EnableSolverMatrixWrite(false), which writes none. The line "scene S enabled A B C" gives IsSolverMatrixWriteEnabled
# of a new system and after both calls. The system: gravity (0.5, 0, -9.81), a fixed body, a body of 2 kg and moments
# (0.2, 0.3, 0.4) at (1, 0.1, 0) turned by 0.3 rad about (1, 2, 3), with velocity (0.1, -0.2, 0.3) and local angular
# velocity (0.4, 0.5, -0.6), a body of 3 kg and moments (0.5, 0.6, 0.7) at (2, 0, 0.2), a ChLinkLockSpherical at the origin
# between the first two (violated by 0.1 m), a ChLinkDistance of 1.05 m between the centres of the last two and a
# ChLinkTSDA (100 N/m, 5 N s/m, rest length 1.5 m) from the fixed body to the last one, centre to centre.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-solver-matrices.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChIterativeSolverVI.h"
using namespace chrono;
namespace fs = std::filesystem;

int main(int, char** argv) {
    for (int scene = 0; scene < 3; scene++) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0.5, 0, -9.81));
        if (scene == 1) {
            sys.SetSolverType(ChSolver::Type::SPARSE_LU);
        } else {
            sys.SetSolverType(ChSolver::Type::PSOR);
            auto solver = sys.GetSolver()->AsIterative();
            solver->SetMaxIterations(100000);
            solver->SetTolerance(1e-14);
        }
        auto body = [&](double mass, ChVector3d moments, ChVector3d pos) {
            auto b = chrono_types::make_shared<ChBody>();
            b->SetMass(mass);
            b->SetInertiaXX(moments);
            b->SetPos(pos);
            sys.AddBody(b);
            return b;
        };
        auto ground = body(1, ChVector3d(1, 1, 1), ChVector3d(0, 0, 0));
        ground->SetFixed(true);
        auto a = body(2, ChVector3d(0.2, 0.3, 0.4), ChVector3d(1, 0.1, 0));
        a->SetRot(QuatFromAngleAxis(0.3, ChVector3d(1, 2, 3).GetNormalized()));
        a->SetPosDt(ChVector3d(0.1, -0.2, 0.3));
        a->SetAngVelLocal(ChVector3d(0.4, 0.5, -0.6));
        auto b = body(3, ChVector3d(0.5, 0.6, 0.7), ChVector3d(2, 0, 0.2));
        if (scene != 2) {
            auto ball = chrono_types::make_shared<ChLinkLockSpherical>();
            ball->Initialize(a, ground, false, ChFrame<>(ChVector3d(0, 0.1, 0)), ChFrame<>(ChVector3d(0, 0, 0)));
            sys.AddLink(ball);
            auto rod = chrono_types::make_shared<ChLinkDistance>();
            rod->Initialize(a, b, false, a->GetPos(), b->GetPos(), false, 1.05);
            sys.AddLink(rod);
        }
        auto spring = chrono_types::make_shared<ChLinkTSDA>();
        spring->Initialize(ground, b, false, ground->GetPos(), b->GetPos());
        spring->SetRestLength(1.5);
        spring->SetSpringCoefficient(100);
        spring->SetDampingCoefficient(5);
        sys.AddLink(spring);
        const fs::path dir = fs::path(argv[1]) / std::to_string(scene);
        fs::create_directories(dir);
        const bool first = sys.IsSolverMatrixWriteEnabled();
        sys.EnableSolverMatrixWrite(true, dir.string());
        const bool on = sys.IsSolverMatrixWriteEnabled();
        for (int k = 1; k <= 3; k++) {
            if (k == 3)
                sys.EnableSolverMatrixWrite(false);
            sys.DoStepDynamics(0.01);
            std::set<fs::path> files;
            for (const auto& f : fs::directory_iterator(dir))
                files.insert(f.path());
            for (const auto& f : files) {
                std::cout << "scene " << scene << " step " << k << " file " << f.filename().string() << '\n';
                std::ifstream in(f);
                // An empty file has no buffer to insert.
                if (in.peek() != std::ifstream::traits_type::eof())
                    std::cout << in.rdbuf();
                fs::remove(f);
            }
        }
        std::cout << "scene " << scene << " enabled " << first << ' ' << on << ' ' << sys.IsSolverMatrixWriteEnabled() << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" \
    -isystem "$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/files" > "$out/system-solver-matrices.txt"
