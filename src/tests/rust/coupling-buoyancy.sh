#!/usr/bin/env bash
# Usage: bash coupling-buoyancy.sh BUILD OUT [chrono_rs.wasm]
# Run the demo's unmodified ParticipantCFD force calculation in process.
# Replace preCICE transport with direct one-vertex copies,
# keeping the Solid participant's Chrono_core HHT/GMRES integration.
# OUT/coupling-buoyancy.csv: case, window (1-based), solid substeps, t0, t1,
# z0, v0, a0, signed depth, force, solid interface impulse, z1, v1, a1.
# OUT/coupling-implicit.csv: case, window, attempt, accepted, solid steps,
# last solid dt, fluid steps, last fluid dt, start, both end clocks, z0, v0,
# a0, trial force, z1, v1, a1, returned force and signed force residual.
# OUT/coupling-map.csv: pose ID, center xyz, 4 solid points (position,
# velocity), 6 fluid points (mapped position and velocity, applied force),
# total world force and moment about center.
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
#include "chrono/physics/ChBodyAuxRef.h"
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

// Exercise the same ChSystem state and force callbacks as ChPreciceAdapterMbs.
// This driver chooses the serial fixed-point rule, clocks, and force tolerance.
// No preCICE library or sockets are involved.
void implicit_windows(int id, ChSystemSMC& sys, ChBody& ball, int slot,
                      ParticipantCFD& fluid, std::ostream& csv) {
    const double width = id == 0 ? 1./256 : 7./1024;
    const double solid_dt = id == 0 ? 3./2048 : 5./1024;
    const double fluid_dt = id == 0 ? 5./2048 : 1./512;
    const double relaxation = id == 0 ? 1. : 0.75;
    fluid.m_output = false;
    sys.Setup();
    ChState x;
    ChStateDelta v, a;
    x.setZero(sys.GetNumCoordsPosLevel(), &sys);
    v.setZero(sys.GetNumCoordsVelLevel(), &sys);
    a.setZero(sys.GetNumCoordsVelLevel(), &sys);
    for (int window = 1; window <= 16; ++window) {
        double start;
        sys.StateGather(x, v, start);
        // OnWriteCheckpoint only stores x and v. HHT also needs the
        // accepted acceleration for a reproducible trial after rollback.
        sys.StateGatherAcceleration(a);
        const double height = ball.GetPos().z();
        const double speed = ball.GetPosDt().z();
        const double accel = ball.GetPosDt2().z();
        fluid.position[2] = height;
        fluid.velocity[2] = speed;
        fluid.AdvanceParticipant(start, 0);
        double force = fluid.force[2];
        for (int attempt = 1; ; ++attempt) {
            if (attempt > 50) throw std::runtime_error("iteration limit");
            if (attempt > 1) {
                sys.StateScatter(x, v, start, UpdateFlags::UPDATE_ALL);
                sys.StateScatterAcceleration(a);
                if (ball.GetPos().z()!=height || ball.GetPosDt().z()!=speed ||
                    ball.GetPosDt2().z()!=accel || sys.GetChTime()!=start)
                    throw std::runtime_error("HHT checkpoint mismatch");
            }
            int solid_steps=0, fluid_steps=0;
            double ts=start, tf=start, hs=0, hf=0;
            const double end=start+width;
            while (ts < end) {
                hs=std::min(solid_dt,end-ts);
                ball.EmptyAccumulator(slot);
                ball.AccumulateForce(slot, {0,0,force}, ball.GetPos(), false);
                if (!sys.DoStepDynamics(hs)) throw std::runtime_error("HHT failed");
                ++solid_steps;
                ts+=hs;
            }
            // WINDOW_END on the second participant samples the solid's
            // outgoing state at every fluid substep.
            fluid.position[2]=ball.GetPos().z();
            fluid.velocity[2]=ball.GetPosDt().z();
            while (tf < end) {
                hf=std::min(fluid_dt, fluid.GetSolverTimeStep(end-tf));
                fluid.AdvanceParticipant(tf, hf);
                ++fluid_steps;
                tf+=hf;
            }
            if (tf!=ts || ts!=sys.GetChTime()) throw std::runtime_error("clock mismatch");
            const double residual=fluid.force[2]-force;
            const bool accepted=std::abs(residual)<=1e-7;
            csv << id << ',' << window << ',' << attempt << ',' << accepted << ','
                << solid_steps << ',' << hs << ',' << fluid_steps << ',' << hf << ','
                << start << ',' << ts << ',' << tf << ',' << height << ',' << speed << ','
                << accel << ',' << force << ',' << ball.GetPos().z() << ',' << ball.GetPosDt().z()
                << ',' << ball.GetPosDt2().z() << ',' << fluid.force[2] << ',' << residual << '\n';
            if (accepted) break;
            force+=relaxation*residual;
        }
    }
}

void run(int id, const std::string& log, std::ostream& csv, bool implicit) {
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
    if (implicit) {
        ball->SetPos({0,0,id==0 ? 0.124 : 0.025});
        ball->SetPosDt({0,0,id==0 ? -0.75 : 1.5});
        implicit_windows(id, sys, *ball, accumulator, fluid, csv);
        return;
    }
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

// Nonmatching meshes. The test driver implements the XML's point assignment.
// Chrono supplies the moving-point kinematics and the load accumulator used
// by ChPreciceAdapterMbs::WriteBodyMeshData and ReadBodyMeshData.
void mapped_points(std::ostream& csv) {
    const std::vector<ChVector3d> solid{VNULL, VECT_X, VECT_Y, VECT_Z};
    const std::vector<ChVector3d> fluid{{1.1,0,0}, {0,0,0.8}, {0,-0.1,0},
                                         {1,0.1,0}, {0,1.1,0}, {0.1,0,1}};
    ChBodyAuxRef body;
    const auto slot = body.AddAccumulator();
    auto emit = [&](const ChVector3d& p) { csv << ',' << p.x() << ',' << p.y() << ',' << p.z(); };
    auto position = [&](ChVector3d p) { return body.GetFrameRefToAbs().TransformPointLocalToParent(p); };
    auto velocity = [&](ChVector3d p) {
        return body.PointSpeedLocalToParent(body.GetFrameRefToCOM().TransformPointLocalToParent(p));
    };
    for (int i = 0; i < 4; ++i) {
        body.SetFrameRefToAbs(ChFramed({2.,-1.,3.+i},
            QuatFromAngleZ(i * 0.4) * QuatFromAngleY(i * -0.25)));
        body.SetPosDt({0.125,-1.,2.});
        body.SetAngVelParent({1.,0.5,-2.});
        body.EmptyAccumulator(slot);
        csv << i;
        emit(body.GetPos());
        for (auto point : solid) {
            emit(position(point));
            emit(velocity(point));
        }
        double power=0;
        for (size_t j = 0; j < fluid.size(); ++j) {
            const auto point = *std::min_element(solid.begin(), solid.end(), [&](auto a, auto b) {
                return (a-fluid[j]).Length2() < (b-fluid[j]).Length2();
            });
            ChVector3d force(2.-j, 0.5*j, -1.+i);
            emit(position(point));
            emit(velocity(point));
            emit(force);
            power+=Vdot(force, velocity(point));
            body.AccumulateForce(slot, force, position(point), false);
        }
        emit(body.GetAccumulatedForce(slot));
        const auto moment=body.TransformDirectionLocalToParent(body.GetAccumulatedTorque(slot));
        emit(moment);
        const auto work_rate=Vdot(body.GetAccumulatedForce(slot),body.GetPosDt())+
                             Vdot(moment,body.GetAngVelParent());
        if (std::abs(power-work_rate)>1e-12) throw std::runtime_error("power mismatch");
        csv << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc != 5) return 1;
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    std::ofstream implicit_csv(argv[3]);
    implicit_csv << std::setprecision(17);
    for (int i : {0, 1}) {
        run(i, argv[1], csv, false);
        run(i, argv[1], implicit_csv, true);
    }
    implicit_csv.close();
    csv.close();
    std::ofstream mapping(argv[4]);
    mapping << std::setprecision(17);
    mapped_points(mapping);
    mapping.close();
    return csv && implicit_csv && mapping ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/fluid.txt" "$out/coupling-buoyancy.csv" "$out/coupling-implicit.csv" "$out/coupling-map.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/coupling_implicit.mjs" "$3" "$out/coupling-implicit.csv" "$out/coupling-map.csv"
    node "$(dirname "$0")/../../../rust/tests/coupling_buoyancy.mjs" "$3" "$out/coupling-buoyancy.csv"
fi
