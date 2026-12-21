#!/usr/bin/env bash
# Usage: bash coupling-buoyancy.sh BUILD OUT [chrono_rs.wasm]
# Run the demo's unmodified ParticipantCFD force calculation in process.
# Replace serial-explicit preCICE transport with direct one-vertex copies,
# keeping the Solid participant's Chrono_core HHT/GMRES integration.
# OUT/coupling-buoyancy.csv: case, window (1-based), solid substeps, t0, t1,
# z0, v0, a0, signed depth, force, solid interface impulse, z1, v1, a1.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
demo="$root/src/demos/precice/demo_PRECICE_sphere_drop.cpp"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/coupling-buoyancy.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/utils/ChConstants.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace chrono;
using std::cout;
using std::endl;

// Only the fields used by the two extracted demo methods, without preCICE.
struct ParticipantCFD {
    std::vector<double> position{0, 0, 0};
    std::vector<double> velocity{0, 0, 0};
    std::vector<double> force{0, 0, 0};
    bool m_verbose = false;
    bool m_output = true;
    std::string m_prefix2, m_output_dir;
    std::ofstream file;
    double GetSolverTimeStep(double max_time_step) const;
    void AdvanceParticipant(double time, double time_step);
CPP
sed -n '/^    double radius =/,/^    double g =/p' "$demo" >> "$tmp/reference.cpp"
echo '};' >> "$tmp/reference.cpp"
sed -n '/^double ParticipantCFD::GetSolverTimeStep/,/^}/p; /^void ParticipantCFD::AdvanceParticipant/,/^}/p' \
    "$demo" >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'

void run(int id, const std::string& log, std::ostream& csv) {
    // Case 0 follows data/precice/sphere_drop, including the difference
    // between the solid gravity magnitude 9.8 and the fluid's 9.81.
    // Case 1 starts fully submerged and rising, with a shortened final
    // solid substep per window to exercise WINDOW_END force sampling.
    const int windows = id == 0 ? 1000 : 80;
    const double width = id == 0 ? 0.001 : 0.0025;
    const double dt = 0.001;
    ChSystemSMC sys;
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.8});
    auto ball = chrono_types::make_shared<ChBody>();
    ball->SetMass(3.522);
    ball->SetInertiaXX({0.021, 0.021, 0.021});
    ball->SetPos({0, 0, id == 0 ? 0.18 : -0.2});
    ball->SetPosDt({0, 0, id == 0 ? 0. : 0.4});
    sys.AddBody(ball);
    auto accumulator = ball->AddAccumulator();

    sys.SetTimestepperType(ChTimestepper::Type::HHT);
    auto hht = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetAlpha(-0.2);
    hht->SetMaxIters(50);
    hht->SetRelTolerance(1e-4);
    hht->SetAbsTolerances(1e-4, 1e2);
    hht->SetStepControl(false);
    hht->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
    auto solver = chrono_types::make_shared<ChSolverGMRES>();
    solver->SetMaxIterations(100);
    solver->SetTolerance(1e-8);
    solver->EnableDiagonalPreconditioner(true);
    sys.SetSolver(solver);

    ParticipantCFD fluid;
    fluid.file.open(log);
    fluid.file << std::setprecision(17);
    std::ifstream samples(log);
    double time = 0;
    for (int window = 1; window <= windows; ++window) {
        const double z = ball->GetPos().z();
        const double v = ball->GetPosDt().z();
        const double a = ball->GetPosDt2().z();
        fluid.position[2] = z;
        fluid.velocity[2] = v;
        const double h = fluid.GetSolverTimeStep(width);
        if (h != width) throw std::runtime_error("unexpected fluid subcycling");
        fluid.AdvanceParticipant(time, h);
        double stamp, depth, speed, force;
        if (!(samples >> stamp >> depth >> speed >> force) || stamp != time ||
            speed != v || force != fluid.force[2])
            throw std::runtime_error("inconsistent fluid sample");

        int steps = 0;
        double left = width;
        while (left > 0) {
            // ChPreciceAdapterMbs::OnReadData / ReadBodyRefData.
            ball->EmptyAccumulator(accumulator);
            ball->AccumulateForce(accumulator, {0, 0, force}, ball->GetPos(), false);
            const double step = std::min(dt, left);
            if (!sys.DoStepDynamics(step)) throw std::runtime_error("MBS step failed");
            left -= step;
            ++steps;
        }
        time += h;
        if (std::abs(sys.GetChTime() - time) > 1e-12 || !std::isfinite(ball->GetPos().z()))
            throw std::runtime_error("participants diverged");
        csv << id << ',' << window << ',' << steps << ',' << stamp << ',' << time << ','
            << z << ',' << v << ',' << a << ',' << depth << ',' << force << ',' << force * h << ','
            << ball->GetPos().z() << ',' << ball->GetPosDt().z() << ',' << ball->GetPosDt2().z() << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    for (int i : {0, 1}) run(i, argv[1], csv);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/fluid.txt" "$out/coupling-buoyancy.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/coupling_buoyancy.mjs" "$3" "$out/coupling-buoyancy.csv"
fi
