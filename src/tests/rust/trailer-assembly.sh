#!/usr/bin/env bash
# Usage: bash trailer-assembly.sh BUILD OUT [FAMILY]   (FAMILY: hitch fifth; default all)
# Real chrono_vehicle WheeledTrailer (ChWheeledTrailer with its rear chassis, chassis connector and axles) read from its data
# file and attached to a front chassis that is fixed in a tilted pose (the trailer axles start at rest). "fifth" replaces
# the connector of the data file by a ChChassisConnectorFifthWheel. Output: OUT/trailer-FAMILY.csv. Every row starts with the
# case index (the position of the trailer data file in the FILES list below) and a kind:
#  0 case summary: bodies, joints, TSDA, RSDA and lock springs, total mass, track, inertia of the left and right axle shaft
#  1 body (not fixed): mass, COM xyz, quaternion wxyz, Ixx Iyy Izz Ixy Ixz Iyz
#  2 joint: code (0 revolute, 1 spherical, 2 universal, 3 distance, 4 cylindrical, 5 prismatic, 6 planar, 7 lock, 12 revolute-spherical,
#           9 other), frame position xyz, frame z axis xyz
#  3 TSDA at assembly: end 1 xyz, end 2 xyz, rest length, spring coefficient, damping coefficient, preload
#  5 sample: step, time, load per spindle, both spindles (13 values each), lateral spacing, toe and camber of both, TSDA count and (length, velocity, force) per TSDA, then the 13 values of the trailer chassis
# The trailer loader prints "Loaded JSON ..." on the standard output, so only the lines that start with a case index are kept.
# Phases of 40 steps of 1 ms apply a vertical force at each spindle center: 0, 2000, -1000 and 3500 N.
set -euo pipefail
families=${3:-all}
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
declare -A FILES
FILES[hitch]="ultra_tow/UT_Trailer.json utv_trailer/UTV_Trailer.json"
FILES[fifth]="ultra_tow/UT_Trailer.json utv_trailer/UTV_Trailer.json"
[[ $families == all ]] && families="${!FILES[*]}"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/trailer-assembly.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/chassis/ChChassisConnectorFifthWheel.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledTrailer.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

// The fifth wheel replaces the connector that the data file names.
struct Trailer : public WheeledTrailer {
    Trailer(ChSystem* system, const std::string& file, bool fifth) : WheeledTrailer(system, file, false) {
        if (fifth) m_connector = chrono_types::make_shared<ChChassisConnectorFifthWheel>("fifth wheel");
    }
};

static void v3(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void q4(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
static void state(const ChBody& b) {
    v3(b.GetPos());
    q4(b.GetRot());
    v3(b.GetPosDt());
    v3(b.GetAngVelParent());
}

static void abs_frame(const ChLink& link, ChVector3d& pos, ChVector3d& z) {
    const ChFramed f = link.GetFrame2Rel();
    const auto* body = link.GetBody2();
    pos = body->TransformPointLocalToParent(f.GetPos());
    z = body->GetRot().Rotate(f.GetRot().Rotate(ChVector3d(0, 0, 1)));
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17) << std::unitbuf;
    const ChCoordsys<> pose(ChVector3d(0.7, -0.4, 0.3), QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05));
    const double loads[4] = {0, 2000, -1000, 3500};
    const bool fifth = std::string(argv[1]) == "fifth";
    // The files that a trailer file names are relative to the vehicle data directory, the parent of the front chassis folder.
    {
        const std::string front_file = argv[2];
        SetVehicleDataPath(front_file.substr(0, front_file.find("hmmwv/chassis")));
    }
    for (int c = 3; c < argc; ++c) {
        std::cerr << "case " << c - 3 << " " << argv[c] << std::endl;
        // Systems are leaked on purpose: destroying a suspension assembly can crash inside the library.
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto& bench = *new Bench(&sys);
        auto chassis = ReadChassisJSON(argv[2]);
        chassis->Initialize(&bench, pose, 0.0);
        chassis->SetFixed(true);
        auto& trailer = *new Trailer(&sys, argv[c], fifth);
        new std::shared_ptr<ChChassis>(chassis);
        trailer.Initialize(chassis);
        sys.Update();
        const int id = c - 3;

        auto susp = trailer.GetAxle(0)->m_suspension;
        std::vector<std::shared_ptr<ChBody>> bodies;
        for (auto& b : sys.GetBodies())
            if (!b->IsFixed()) bodies.push_back(b);
        std::vector<std::shared_ptr<ChLinkTSDA>> tsdas;
        std::vector<std::shared_ptr<ChLinkRSDA>> rsdas;
        int lock_springs = 0;
        std::vector<std::shared_ptr<ChLink>> joints;
        for (auto& l : sys.GetLinks()) {
            if (auto t = std::dynamic_pointer_cast<ChLinkTSDA>(l)) tsdas.push_back(t);
            else if (auto r = std::dynamic_pointer_cast<ChLinkRSDA>(l)) rsdas.push_back(r);
            else if (auto k = std::dynamic_pointer_cast<ChLinkLock>(l); k && k->ForceRz().IsActive()) { ++lock_springs; joints.push_back(k); }
            else if (auto j = std::dynamic_pointer_cast<ChLink>(l)) joints.push_back(j);
        }
        double total = 0;
        for (auto& b : bodies) total += b->GetMass();
        std::cout << id << ",0," << bodies.size() << ',' << joints.size() << ',' << tsdas.size() << ',' << rsdas.size() + lock_springs << ','
                  << total << ',' << susp->GetTrack() << ',' << susp->GetAxle(LEFT)->GetInertia() << ','
                  << susp->GetAxle(RIGHT)->GetInertia() << '\n';
        for (auto& b : bodies) {
            std::cout << id << ",1," << b->GetMass();
            v3(b->GetPos());
            q4(b->GetRot());
            const auto xx = b->GetInertiaXX(), xy = b->GetInertiaXY();
            std::cout << ',' << xx.x() << ',' << xx.y() << ',' << xx.z() << ',' << xy.x() << ',' << xy.y() << ',' << xy.z() << '\n';
        }
        for (auto& j : joints) {
            int code = 9;
            if (std::dynamic_pointer_cast<ChLinkLockRevolute>(j)) code = 0;
            else if (std::dynamic_pointer_cast<ChLinkLockSpherical>(j)) code = 1;
            else if (std::dynamic_pointer_cast<ChLinkUniversal>(j)) code = 2;
            else if (std::dynamic_pointer_cast<ChLinkDistance>(j)) code = 3;
            else if (std::dynamic_pointer_cast<ChLinkLockCylindrical>(j)) code = 4;
            else if (std::dynamic_pointer_cast<ChLinkLockPrismatic>(j)) code = 5;
            else if (std::dynamic_pointer_cast<ChLinkLockPlanar>(j)) code = 6;
            else if (std::dynamic_pointer_cast<ChLinkLockLock>(j)) code = 7;
            else if (std::dynamic_pointer_cast<ChLinkLockRevolutePrismatic>(j)) code = 8;
            else if (std::dynamic_pointer_cast<ChLinkLockPointPlane>(j)) code = 10;
            else if (std::dynamic_pointer_cast<ChLinkLockPointLine>(j)) code = 11;
            else if (std::dynamic_pointer_cast<ChLinkRevoluteSpherical>(j)) code = 12;
            std::cout << id << ",2," << code;
            if (auto d = std::dynamic_pointer_cast<ChLinkDistance>(j)) {
                v3(d->GetEndPoint1Abs());
                v3(ChVector3d(0, 0, 0));
                v3(d->GetEndPoint2Abs());
                std::cout << ',' << d->GetImposedDistance();
            } else {
                ChVector3d p, z;
                abs_frame(*j, p, z);
                v3(p);
                v3(z);
            }
            std::cout << '\n';
        }
        for (auto& t : tsdas) {
            std::cout << id << ",3";
            v3(t->GetPoint1Abs());
            v3(t->GetPoint2Abs());
            std::cout << ',' << t->GetRestLength() << ',' << t->GetSpringCoefficient() << ',' << t->GetDampingCoefficient() << ','
                      << t->GetActuatorForce() << '\n';
        }

        auto container = std::make_shared<ChLoadContainer>();
        sys.Add(container);
        std::shared_ptr<ChLoadBodyForce> push[2];
        std::shared_ptr<ChSpindle> spindle[2] = {susp->GetSpindle(LEFT), susp->GetSpindle(RIGHT)};
        for (int s = 0; s < 2; ++s) {
            push[s] = std::make_shared<ChLoadBodyForce>(spindle[s], VNULL, false, VNULL, false);
            container->Add(push[s]);
        }
        auto rear = trailer.GetChassis()->GetBody();
        const ChMatrix33<> chassis_rot(pose.rot);
        auto sample = [&](int step, double load) {
            std::cout << id << ",5," << step << ',' << sys.GetChTime() << ',' << load;
            double lateral[2];
            double toe[2], camber[2];
            for (int s = 0; s < 2; ++s) {
                const auto& b = spindle[s];
                v3(b->GetPos());
                q4(b->GetRot());
                v3(b->GetPosDt());
                v3(b->GetAngVelParent());
                const ChVector3d axis = pose.rot.RotateBack(b->GetRot().Rotate(ChVector3d(0, 1, 0)));
                toe[s] = std::atan2(-axis.x(), axis.y());
                camber[s] = std::asin(axis.z());
                lateral[s] = pose.rot.RotateBack(b->GetPos() - pose.pos).y();
            }
            std::cout << ',' << lateral[0] - lateral[1] << ',' << toe[0] << ',' << camber[0] << ',' << toe[1] << ',' << camber[1]
                      << ',' << tsdas.size();
            for (auto& t : tsdas) std::cout << ',' << t->GetLength() << ',' << t->GetVelocity() << ',' << t->GetForce();
            state(*rear);
            std::cout << '\n';
        };
        sample(0, 0);
        int step = 0;
        for (double load : loads) {
            for (int k = 1; k <= 40; ++k) {
                for (int s = 0; s < 2; ++s) {
                    push[s]->SetForce(ChVector3d(0, 0, load), false);
                    push[s]->SetApplicationPoint(spindle[s]->GetPos(), false);
                }
                sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
                sys.DoStepDynamics(1e-3);
                ++step;
                if (k == 1 || k == 10 || k == 40) sample(step, load);
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -Wl,-rpath,"$build/lib" -o "$tmp/reference"
for family in $families; do
    [[ -n ${FILES[$family]:-} ]] || { echo "unknown family: $family" >&2; exit 2; }
    files=()
    for f in ${FILES[$family]}; do files+=("$data/$f"); done
    "$tmp/reference" "$family" "$data/hmmwv/chassis/HMMWV_Chassis.json" "${files[@]}" | grep -E "^[0-9]+," > "$out/trailer-$family.csv" || echo "family $family stopped" >&2
done
