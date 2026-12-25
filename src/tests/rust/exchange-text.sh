#!/usr/bin/env bash
# Usage: bash exchange-text.sh BUILD OUT
# Text written by the real C++ classes, one file per case, for exact comparison:
#   writer-csv.txt          ChWriterCSV with default, 17-digit, fixed and scientific streams
#   writer-csv-delimiter.txt   ChWriterCSV::SetDelimiter in the middle of a row, and GetDelimiter
#   mesh.inc, smooth.inc    utils::WriteMeshPovray without and with normals
#   path.inc                utils::WriteCurvePovray
#   checkpoint-nsc.txt, checkpoint-smc.txt   utils::WriteBodyShapesCheckpoint
#   checkpoint-nsc-reread.txt   the NSC checkpoint written again after ReadBodyShapesCheckpoint
#                           (the cylinder, cone and capsule dimensions change: reader defect)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/exchange-text.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/core/ChBezierCurve.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/input_output/ChUtilsInputOutput.h"
#include "chrono/input_output/ChWriterCSV.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChUtilsCreators.h"

using namespace chrono;

ChTriangleMeshConnected MakeMesh() {
    ChTriangleMeshConnected mesh;
    mesh.m_vertices = {ChVector3d(1, 2, 3), ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0.5, -1, 0.25)};
    mesh.m_normals = {ChVector3d(0, 0, 1), ChVector3d(0, 1, 0), ChVector3d(1, 0, 0), ChVector3d(0, 0, -1)};
    mesh.m_face_v_indices = {ChVector3i(0, 1, 2), ChVector3i(1, 3, 2)};
    return mesh;
}

void Fill(ChSystem& sys, bool nsc) {
    auto nscmat = chrono_types::make_shared<ChContactMaterialNSC>();
    nscmat->SetFriction(0.5f);
    nscmat->SetRestitution(0.125f);
    auto smcmat = chrono_types::make_shared<ChContactMaterialSMC>();
    smcmat->SetYoungModulus(2e7f);
    smcmat->SetPoissonRatio(0.3f);
    smcmat->SetFriction(0.4f);
    std::shared_ptr<ChContactMaterial> mat = nsc ? std::shared_ptr<ChContactMaterial>(nscmat) : smcmat;
    const ChQuaterniond identity(1, 0, 0, 0);
    for (int i = 0; i < 4; ++i) {
        auto body = chrono_types::make_shared<ChBody>();
        sys.AddBody(body);
        body->SetPos(ChVector3d(0.5 * i, -1, 4));
        body->SetRot(ChQuaterniond(0.5, 0.5, 0.5, 0.5));
        body->SetPosDt(ChVector3d(0, 0, -9.5 * i));
        body->SetRotDt(ChQuaterniond(0, 0.25, 0, 0));
        body->SetTag(7 + i);
        body->SetFixed(i == 3);
        body->EnableCollision(true);
        body->SetMass(2.5 + i);
        body->SetInertiaXX(ChVector3d(1, 2, 3));
        const ChVector3d p(0.125, 0, 0.5 * i);
        if (i == 0) {
            utils::AddSphereGeometry(body.get(), mat, 0.1, p, identity);
            utils::AddBoxGeometry(body.get(), mat, ChVector3d(0.5, 0.25, 0.125), p, identity);
        } else if (i == 1) {
            utils::AddEllipsoidGeometry(body.get(), mat, ChVector3d(1, 2, 3), p, identity);
            utils::AddRoundedBoxGeometry(body.get(), mat, ChVector3d(1, 1, 1), 0.05, p, identity);
        } else if (i == 2) {
            utils::AddCylinderGeometry(body.get(), mat, 0.5, 2.0, p, identity);
            utils::AddCapsuleGeometry(body.get(), mat, 0.5, 2.0, p, identity);
        } else {
            utils::AddConeGeometry(body.get(), mat, 0.5, 2.0, p, identity);
            utils::AddRoundedCylinderGeometry(body.get(), mat, 0.5, 2.0, 0.1, p, identity);
        }
        body->GetCollisionModel()->SetFamilyGroup(1);
        body->GetCollisionModel()->SetFamilyMask(-1);
    }
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    const std::string dir = argv[1];
    {
        ChWriterCSV csv(",");
        csv << 3 << true << ChVector3d(0.5, 1e-5, 1234567.) << ChQuaterniond(1, 0, 0.5, -0.25)
            << ChColor(0.5f, 0.25f, 1.f) << std::endl;
        csv << "text" << 0.1 << 1.0 / 3.0 << std::vector<double>{1., 2.5, 1e100} << std::endl;
        csv.Stream() << std::setprecision(17);
        csv << 0.1 << std::endl;
        csv.Stream() << std::fixed << std::setprecision(3);
        csv << 2.5 << -0.0005 << std::endl;
        csv.Stream() << std::scientific << std::setprecision(2);
        csv << 12345. << 0.0 << std::endl;
        csv.WriteToFile(dir + "/writer-csv.txt", "a,b,c");
    }
    {
        ChWriterCSV csv(",");
        csv << 1 << 2.5;
        csv.SetDelimiter(" ; ");
        csv << 3 << csv.GetDelimiter() << std::endl;
        csv.SetDelimiter("|");
        csv << 4 << "x" << std::endl;
        csv.WriteToFile(dir + "/writer-csv-delimiter.txt", "h");
    }
    const ChQuaterniond rot(0.5, 0.5, 0.5, 0.5);
    {
        auto mesh = MakeMesh();
        utils::WriteMeshPovray(mesh, "mesh", dir, ChColor(0.5f, 0.25f, 1.f), ChVector3d(10, -2, 0.5), rot, false);
        auto smooth = MakeMesh();
        utils::WriteMeshPovray(smooth, "smooth", dir, ChColor(0.5f, 0.25f, 1.f), ChVector3d(10, -2, 0.5), rot, true);
    }
    {
        // The first point has x != y, which shows the first-point defect of WriteCurvePovray.
        ChBezierCurve curve({ChVector3d(0.5, 1.5, 0.25), ChVector3d(1, 2, 0.5), ChVector3d(3, 2, 1)}, false);
        utils::WriteCurvePovray(curve, "path", dir, 0.05, ChColor(0.8f, 0.8f, 0.2f));
        // The 17-digit samples that WriteCurvePovray prints with six digits: segment, step, x, y, z.
        std::ofstream samples(dir + "/path-samples.csv");
        samples << std::setprecision(17);
        for (size_t segment = 0; segment + 1 < curve.GetNumPoints(); ++segment) {
            for (int step = 0; step <= 20; ++step) {
                const ChVector3d v = curve.Eval(segment, step * (1.0 / 20));
                samples << segment << ',' << step << ',' << v.x() << ',' << v.y() << ',' << v.z() << '\n';
            }
        }
    }
    {
        ChSystemNSC nsc;
        Fill(nsc, true);
        if (!utils::WriteBodyShapesCheckpoint(&nsc, dir + "/checkpoint-nsc.txt")) return 2;
        ChSystemNSC again;
        utils::ReadBodyShapesCheckpoint(&again, dir + "/checkpoint-nsc.txt");
        if (!utils::WriteBodyShapesCheckpoint(&again, dir + "/checkpoint-nsc-reread.txt")) return 3;
        ChSystemSMC smc;
        Fill(smc, false);
        if (!utils::WriteBodyShapesCheckpoint(&smc, dir + "/checkpoint-smc.txt")) return 4;
    }
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
for f in writer-csv.txt writer-csv-delimiter.txt mesh.inc smooth.inc path.inc checkpoint-nsc.txt checkpoint-smc.txt checkpoint-nsc-reread.txt; do
    sed -i 's/\r$//' "$out/$f"
done
