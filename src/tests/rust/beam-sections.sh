#!/usr/bin/env bash
# Usage: bash beam-sections.sh BUILD OUT [chrono_rs.wasm]
# Each row contains case, element count, EA GJ EIy EIz, Cy Cz Sy Sz alpha,
# tip force and moment, clamp force and moment, then all nodes' translations
# and rotation vectors. Vectors use world xyz coordinates.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/beam-sections.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#define main original_regression
#include "tests/unit_tests/fea/utest_FEA_beams_static.cpp"
#undef main

// Additional uncompensated load to exercise twist and section rotation.
double rotated(ChSystem& sys, double load, int n) {
    sys.Clear();
    sys.SetChTime(0);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    sys.Add(mesh);
    double A = beam_wy * beam_wz;
    double Iy = A * beam_wz * beam_wz / 12;
    double Iz = A * beam_wy * beam_wy / 12;
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>(
        E_mod * A, E_mod * nu_rat * (Iy + Iz), E_mod * Iy, E_mod * Iz,
        0.35, -0.02, 0.035, 0.03, -0.04, density * A, density * (Iy + Iz));
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, n, VNULL, ChVector3d(beamL, 0, 0), VECT_Y);
    builder.GetLastBeamNodes().front()->SetFixed(true);
    auto tip = builder.GetLastBeamNodes().back();
    tip->SetForce(ChVector3d(35, load, 4));
    tip->SetTorque(ChVector3d(0.125, -0.25, 0.025));
    sys.DoStaticLinear();
    return tip->GetPos().y();
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetGravityY();
    auto solver = chrono_types::make_shared<ChSolverMINRES>();
    sys.SetSolver(solver);
    solver->SetMaxIterations(500);
    solver->SetTolerance(1e-14);
    solver->EnableDiagonalPreconditioner(true);
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    for (int i = 1; i <= num_tests; ++i) {
        const int n = i + 2;
        const double load = i * beam_tip_init_load;
        for (int kind = 0; kind < 3; ++kind) {
            const double deflection = kind == 0 ? EULER_test(sys, load, n) :
                                      kind == 1 ? EULER_test_offset(sys, load, n) :
                                                  rotated(sys, load, n);
            const auto mesh = sys.GetMeshes().at(0);
            const auto first = std::dynamic_pointer_cast<ChElementBeamEuler>(mesh->GetElement(0));
            const auto tip = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(mesh->GetNode(n));
            const auto s = first->GetSection();
            if (kind != 2 && std::abs(deflection - load * std::pow(beamL, 3) /
                                           (3 * s->GetBendingRigidityZ())) > 1e-9)
                throw std::runtime_error("unexpected Euler deflection");

            // Fixed DOFs are eliminated by DoStaticLinear. Recover the clamp
            // reaction with the first element's *undeformed* global stiffness.
            ChVectorDynamic<> u(6 * (n + 1));
            for (int j = 0; j <= n; ++j) {
                auto node = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(mesh->GetNode(j));
                u.segment<3>(6 * j) = (node->GetPos() - node->GetX0().GetPos()).eigen();
                u.segment<3>(6 * j + 3) = node->GetRot().GetRotVec().eigen();
            }
            auto b = first->GetNodeB();
            b->SetPos(b->GetX0().GetPos());
            b->SetRot(b->GetX0().GetRot());
            first->Update();
            ChMatrixDynamic<> K(12, 12);
            first->ComputeKRMmatricesGlobal(K, 1);
            const ChVectorDynamic<> reaction = K.topRows(6) * u.head(12);

            csv << kind << ',' << n << ',' << s->GetAxialRigidity() << ',' << s->GetTorsionRigidityX()
                << ',' << s->GetBendingRigidityY() << ',' << s->GetBendingRigidityZ()
                << ',' << s->GetCentroidY() << ',' << s->GetCentroidZ() << ',' << s->GetShearCenterY()
                << ',' << s->GetShearCenterZ() << ',' << s->GetSectionRotation();
            for (auto v : {tip->GetForce(), tip->GetTorque()})
                csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
            for (int k = 0; k < reaction.size(); ++k) csv << ',' << reaction[k];
            for (int k = 0; k < u.size(); ++k) csv << ',' << u[k];
            csv << '\n';
        }
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/beam-sections.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/beam_sections.mjs" "$3" "$out/beam-sections.csv"
fi
