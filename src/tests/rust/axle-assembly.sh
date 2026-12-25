#!/usr/bin/env bash
# Usage: bash axle-assembly.sh BUILD OUT [FAMILY]   (FAMILY: rigid leaf sae guided truck solid generic double arb strut multilink three semi single unsolved restart; default all)
# Real chrono_vehicle suspensions read with ReadSuspensionJSON, mounted without a steering subsystem on a fixed rigid
# chassis (tilted pose), with initial wheel spins 4 and -6 rad/s. Output: OUT/axle-FAMILY.csv.
# Every row starts with the case index (the position of the data file in the FILES list below) and a kind:
#  0 case summary: bodies, links, TSDA, torsion springs (RSDA and active ForceRz of lock joints), total mass of the bodies, track, left and right axle inertia
#  1 body (not fixed): mass, COM xyz, quaternion wxyz, Ixx Iyy Izz Ixy Ixz Iyz
#  2 joint: code (0 revolute, 1 spherical, 2 universal, 3 distance, 4 cylindrical, 5 prismatic, 6 planar, 7 lock,
#           8 revolute-prismatic, 10 point-plane, 11 point-line, 12 revolute-spherical, 9 other),
#           frame position xyz, frame z axis xyz, distance only: second end xyz and imposed length
#  3 TSDA at assembly: end 1 xyz, end 2 xyz, rest length, spring coefficient, damping coefficient, preload
#  5 sample: step, time, wheel load (N per spindle), then left and right spindle position, quaternion, velocity, angular
#           velocity (13 values each), track, left and right toe and camber in the chassis frame, TSDA count, then
#           (length, velocity, force) per TSDA in system order
#  6 state (family restart, in place of the samples), every 20 steps from step 0: step, time, wheel load of the next 20
#           steps, left and right axle shaft speed, then for each body of kind 1, in that order, COM position, quaternion,
#           velocity and angular velocity in world axes (13 values)
# A fourth argument "all-steps" samples every step instead of steps 1, 10 and 40 of each phase (diagnosis only).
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
FILES[rigid]="generic/suspension/RigidSuspension.json generic/suspension/RigidPinnedAxle.json articulated_chassis/ACV_RigidSuspension.json gator/json/Gator_RigidSuspensionRear.json"
FILES[leaf]="citybus/suspension/CityBus_LeafspringAxle.json uaz/suspension/UAZBUS_RearLeafspringAxle.json ultra_tow/UT_LeafspringAxle.json utv_trailer/UTV_LeafspringAxle.json citybus/suspension/CityBus_ToeLeafspringAxle.json mtv/suspension/FMTV_ToeBarLeafSpringAxle.json uaz/suspension/UAZ469_FrontLeafspringAxle.json uaz/suspension/UAZBUS_FrontLeafspringAxle.json"
FILES[sae]="uaz/suspension/UAZBUS_RearSAELeafspringAxle.json uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json"
FILES[guided]="generic/suspension/DeDionAxle.json generic/suspension/ToeBarDeDionAxle.json duro/suspension/duro_dedion_axle.json duro/suspension/duro_toebar_dedion.json uaz/suspension/UAZBUS_RearPushPipeAxle.json uaz/suspension/UAZBUS_FrontPushPipeAxle.json gclass/suspension/G500_RearAxle.json gclass/suspension/G500_FrontAxle.json"
FILES[truck]="MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json MAN/suspension/MAN_7t_RearSolidThreeLinkAxle.json truck/json/truck_RearSolidThreeLinkAxle.json MAN/suspension/MAN_10t_Front1SolidThreeLinkAxle.json MAN/suspension/MAN_10t_Front2SolidThreeLinkAxle.json MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json truck/json/truck_FrontSolidThreeLinkAxle.json"
FILES[solid]="generic/suspension/SolidAxle.json"
FILES[generic]="generic/suspension/HendricksonPRIMAXX.json variant:primaxx-tierod-body variant:primaxx-bushings"
FILES[double]="generic/suspension/DoubleWishbone.json generic/suspension/DoubleWishboneCurve.json hmmwv/suspension/HMMWV_DoubleWishboneFront.json hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock.json hmmwv/suspension/HMMWV_DoubleWishboneRear.json hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json variant:wishbone-products variant:vehicle-frame"
FILES[strut]="generic/suspension/MacPhersonStrut.json variant:strut-tierod-body variant:strut-bushings"
FILES[multilink]="generic/suspension/MultiLink.json audi/json/audi_MultiLink.json variant:univ-unit variant:multilink-tierod-body variant:multilink-bushings"
FILES[three]="generic/suspension/ThreeLinkIRS.json hmmwv/suspension/HMMWV_ThreeLinkIRS.json Polaris/Polaris_Rear_TrailingArm.json variant:three-bushings"
FILES[semi]="generic/suspension/SemiTrailingArm.json variant:semi-bushing"
FILES[arb]="generic/suspension/DoubleWishbone.json+generic/antirollbar/AntirollBarRSD.json hmmwv/suspension/HMMWV_DoubleWishboneFront.json+generic/antirollbar/AntirollBarRSD.json hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json+generic/antirollbar/AntirollBarRSD.json"
FILES[single]="gator/json/Gator_SingleWishboneFront.json variant:arm-level variant:single-tierod-body variant:single-bushings"
FILES[restart]="variant:tierod-bushing variant:semi-bushing variant:strut-bushings variant:multilink-bushings variant:single-bushings variant:primaxx-bushings variant:three-bushings variant:sae-bushings variant:sae-toebar-bushings"
FILES[unsolved]="hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json VW_microbus/json/van_SemiTrailingArm.json variant:tierod-bushing"
# "variant:NAME" is a data file with one text replacement (source file | old text | new text). The Rust tests carry the same table.
# arm-level: ChSingleWishbone builds the arm rotation from the axes v, u = v x up and w = u x v of a slanted arm, which are not unit
#   vectors, and stores a quaternion of length below one: Chrono then holds an arm frame that is not a rotation. A horizontal arm
#   gives unit axes.
# univ-unit: ChMultiLink builds the frame of a universal joint from u, v and w = u x v; the chassis axis (-0.272, 0.962, 0) is
#   not a unit vector, which has the same effect. (-0.28, 0.96, 0) is one.
# wishbone-products: the same products of inertia on the upright and both arms of the HMMWV front double wishbone, in each
#   body frame (SetInertiaXY).
# vehicle-frame: the HMMWV front double wishbone with its moments in the chassis frame (ChPart::TransformInertiaMatrix gives
#   the arms a full tensor in their own frames).
# semi-bushing: the generic semi-trailing arm with bushing data on its chassis pivot (SemiTrailingArm::getCABushingData), so
#   that ChJoint builds a ChLoadBodyBodyBushingGeneric with a free rotational stiffness and damping about the pivot axis.
#   Its shock damping is 1.5 kN s/m: the explicit 20 kN s/m shock of the file on the arm, which the bushing lets translate
#   (about 3 kg), has c dt / m near 7 and makes both codes diverge within 40 steps.
# tierod-bushing: the bushed HMMWV front double wishbone with bushing data on its tie rod bodies as well
#   (DoubleWishbone::getTierodBushingData): both tie rod joints become bushings.
# strut-tierod-body: the generic MacPherson strut with tie rod bodies (MacPhersonStrut::UseTierodBodies), joined by a
#   ChLinkLockSpherical and a ChLinkUniversal. strut-bushings: the same with bushing data on the tie rod bodies and on
#   the control arm pivot.
# multilink-tierod-body: univ-unit with tie rod bodies (MultiLink::UseTierodBodies), joined to the upright by a
#   ChLinkLockSpherical and to the chassis by a ChLinkUniversal. multilink-bushings: the same with bushing data on both.
# single-tierod-body: arm-level with tie rod bodies (SingleWishbone::UseTierodBodies). single-bushings: arm-level with
#   bushed tie rod bodies, a bushed control arm pivot and products of inertia of the upright and arm.
# primaxx-tierod-body: the PRIMAXX with tie rod bodies (HendricksonPRIMAXX::UseTierodBodies). primaxx-bushings: the
#   same with tie rod bushing data.
# three-bushings: the generic ThreeLinkIRS with bushing data on all five joints of each side (ThreeLinkIRS.cpp:104-137).
# sae-bushings, sae-toebar-bushings: the UAZBUS SAE leaf spring axles with shackle, clamp and leaf spring bushing data, which
#   the readers store as they do (the leaf spring data in the shackle bushings). The clamps and shackles have inertias of
#   1 kg m^2 and the lateral stiffness is 1e5 N/m: the torsion springs are explicit, and once a bushing frees a clamp of
#   5e-4 kg m^2 from the axle tube, their damping (1000 N m s/rad) has c dt / I near 2000 and both codes diverge.
# A VARIANT is source|old|new, with more old|new pairs after it; each pair replaces every occurrence, in order.
declare -A VARIANT
VARIANT[arm-level]='gator/json/Gator_SingleWishboneFront.json|"Location Upright": [ 0, 0.48, -0.02 ]|"Location Upright": [ 0, 0.48, 0 ]'
VARIANT[univ-unit]='generic/suspension/MultiLink.json|"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]|"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]'
VARIANT[wishbone-products]='hmmwv/suspension/HMMWV_DoubleWishboneFront.json|"Products of Inertia": [ 0, 0, 0 ]|"Products of Inertia": [ 0.005, -0.004, 0.003 ]'
VARIANT[semi-bushing]='generic/suspension/SemiTrailingArm.json|"Location Spindle":         [0.0, 0.9, 0.0]|"Location Spindle": [0.0, 0.9, 0.0], "Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 800, "Damping Rotational": 40 } }|"Damping Coefficient":      20000.000|"Damping Coefficient":      1500.000'
VARIANT[tierod-bushing]='hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json|"Inertia": [ 0.05, 0.05, 0.5 ],|"Inertia": [ 0.05, 0.05, 0.5 ], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } },'
VARIANT[strut-tierod-body]='generic/suspension/MacPhersonStrut.json|"Location Chassis":         [-0.300, 0.520, -0.059],|"Mass": 2.5, "Radius": 0.015, "Inertia": [0.04, 0.04, 0.002], "Location Chassis": [-0.300, 0.520, -0.059],'
VARIANT[strut-bushings]='generic/suspension/MacPhersonStrut.json|"Location Chassis":         [-0.300, 0.520, -0.059],|"Mass": 2.5, "Radius": 0.015, "Inertia": [0.04, 0.04, 0.002], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Location Chassis": [-0.300, 0.520, -0.059],|"Location Chassis Front":   [0.220, 0.520, -0.156],|"Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Location Chassis Front": [0.220, 0.520, -0.156],'
VARIANT[multilink-tierod-body]='generic/suspension/MultiLink.json|"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]|"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]|"Location Chassis":             [-0.257, 0.320, -0.116],|"Mass": 2.2, "Radius": 0.014, "Inertia": [0.035, 0.035, 0.0018], "Location Chassis": [-0.257, 0.320, -0.116],'
VARIANT[multilink-bushings]='generic/suspension/MultiLink.json|"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]|"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]|"Location Chassis":             [-0.257, 0.320, -0.116],|"Mass": 2.2, "Radius": 0.014, "Inertia": [0.035, 0.035, 0.0018], "Bushing Data": { "Stiffness Linear": 6e7, "Damping Linear": 3e4, "Stiffness Rotational": 9e4, "Damping Rotational": 450, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 600, "Damping Rotational": 35 } }, "Location Chassis": [-0.257, 0.320, -0.116],'
VARIANT[single-tierod-body]='gator/json/Gator_SingleWishboneFront.json|"Location Upright": [ 0, 0.48, -0.02 ]|"Location Upright": [ 0, 0.48, 0 ]|"Location Chassis": [ -0.05, 0.21, 0.08 ],|"Mass": 1.4, "Radius": 0.012, "Inertia": [0.012, 0.012, 0.0009], "Location Chassis": [ -0.05, 0.21, 0.08 ],'
VARIANT[single-bushings]='gator/json/Gator_SingleWishboneFront.json|"Location Upright": [ 0, 0.48, -0.02 ]|"Location Upright": [ 0, 0.48, 0 ]|"Location Chassis": [ -0.05, 0.21, 0.08 ],|"Mass": 1.4, "Radius": 0.012, "Inertia": [0.012, 0.012, 0.0009], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Location Chassis": [ -0.05, 0.21, 0.08 ],|"Products of Inertia": [ 0, 0, 0 ]|"Products of Inertia": [ 0.0012, -0.0008, 0.0005 ]|"Location Chassis": [ 0, 0.06, 0 ],|"Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Location Chassis": [ 0, 0.06, 0 ],'
VARIANT[primaxx-tierod-body]='generic/suspension/HendricksonPRIMAXX.json|"Location Chassis": [ -0.091, 0.400, -0.079 ],|"Mass": 3.1, "Radius": 0.018, "Inertia": [0.07, 0.07, 0.003], "Location Chassis": [ -0.091, 0.400, -0.079 ],'
VARIANT[primaxx-bushings]='generic/suspension/HendricksonPRIMAXX.json|"Location Chassis": [ -0.091, 0.400, -0.079 ],|"Mass": 3.1, "Radius": 0.018, "Inertia": [0.07, 0.07, 0.003], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Location Chassis": [ -0.091, 0.400, -0.079 ],'
VARIANT[three-bushings]='generic/suspension/ThreeLinkIRS.json|"Location Spindle":         [0.0, 0.9, 0.0]|"Bushing Data Chassis": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Location Spindle":         [0.0, 0.9, 0.0]|"Location Arm":             [-0.1, 0.9, 0.1],|"Bushing Data Arm": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Bushing Data Chassis": { "Stiffness Linear": 6e7, "Damping Linear": 3e4, "Stiffness Rotational": 9e4, "Damping Rotational": 450, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 600, "Damping Rotational": 35 } }, "Location Arm":             [-0.1, 0.9, 0.1],|"Location Arm":             [-0.1, 0.9, 0.0],|"Bushing Data Arm": { "Stiffness Linear": 5.5e7, "Damping Linear": 2.7e4, "Stiffness Rotational": 8.5e4, "Damping Rotational": 420, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 550, "Damping Rotational": 32 } }, "Bushing Data Chassis": { "Stiffness Linear": 6.5e7, "Damping Linear": 3.2e4, "Stiffness Rotational": 9.5e4, "Damping Rotational": 470, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 650, "Damping Rotational": 38 } }, "Location Arm":             [-0.1, 0.9, 0.0],'
VARIANT[sae-bushings]='uaz/suspension/UAZBUS_RearSAELeafspringAxle.json|"Stiffness Bias":                             1,|"Stiffness Bias": 1, "Shackle Bushing Data": { "Stiffness Linear": 3e7, "Damping Linear": 1.5e4, "Stiffness Rotational": 6e4, "Damping Rotational": 300, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 400, "Damping Rotational": 20 } }, "Clamp Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Leafspring Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } },|"Lateral Stiffness":           1026438.85771329|"Lateral Stiffness": 1e5|[0.000532413, 0.000655461, 0.0011722]|[1, 1, 1]'
VARIANT[sae-toebar-bushings]='uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json|"Stiffness Bias":                             1,|"Stiffness Bias": 1, "Shackle Bushing Data": { "Stiffness Linear": 3e7, "Damping Linear": 1.5e4, "Stiffness Rotational": 6e4, "Damping Rotational": 300, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 400, "Damping Rotational": 20 } }, "Clamp Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Leafspring Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } },|"Lateral Stiffness":           947482.0|"Lateral Stiffness": 1e5|[0.000532413, 0.000655461, 0.0011722]|[1, 1, 1]'
VARIANT[vehicle-frame]='hmmwv/suspension/HMMWV_DoubleWishboneFront.json|"Vehicle-Frame Inertia": false|"Vehicle-Frame Inertia": true'
[[ $families == all ]] && families="${!FILES[*]}"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/axle-assembly.XXXXXXXX")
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
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChSuspension.h"
#include "chrono_vehicle/wheeled_vehicle/ChAntirollBar.h"

using namespace chrono;
using namespace chrono::vehicle;

// ChVehicle supplies the system to the chassis. Nothing else of a vehicle is needed.
struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

static void v3(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void q4(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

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
    for (int c = 2; c < argc; ++c) {
        std::cerr << "case " << c - 2 << " " << argv[c] << std::endl;
        // Systems are leaked on purpose: destroying a ChSolidAxle assembly crashes inside the library.
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto& bench = *new Bench(&sys);
        auto chassis = ReadChassisJSON(argv[1]);
        chassis->Initialize(&bench, pose, 0.0);
        chassis->SetFixed(true);
        // "suspension.json+antirollbar.json" adds an anti-roll bar and loads the right spindle with -0.5 times the left load.
        std::string spec = argv[c], barFile;
        if (auto plus = spec.find('+'); plus != std::string::npos) {
            barFile = spec.substr(plus + 1);
            spec = spec.substr(0, plus);
        }
        const double rightScale = barFile.empty() ? 1.0 : -0.5;
        auto susp = ReadSuspensionJSON(spec);
        new std::shared_ptr<ChSuspension>(susp);
        new std::shared_ptr<ChChassis>(chassis);
        susp->Initialize(chassis, nullptr, nullptr, ChVector3d(1.3, 0, 0.05), 4.0, -6.0);
        if (!barFile.empty()) {
            auto bar = ReadAntirollbarJSON(barFile);
            new std::shared_ptr<ChAntirollBar>(bar);
            bar->Initialize(chassis, susp, ChVector3d(1.4, 0, -0.1));
        }
        sys.Update();
        const int id = c - 2;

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
            std::cout << '\n';
        };
        const bool states = std::getenv("AXLE_STATES") != nullptr;
        auto state = [&](int step, double load) {
            std::cout << id << ",6," << step << ',' << sys.GetChTime() << ',' << load << ',' << susp->GetAxle(LEFT)->GetPosDt() << ','
                      << susp->GetAxle(RIGHT)->GetPosDt();
            for (auto& b : bodies) {
                v3(b->GetPos());
                q4(b->GetRot());
                v3(b->GetPosDt());
                v3(b->GetAngVelParent());
            }
            std::cout << '\n';
        };
        if (!states) sample(0, 0);
        int step = 0;
        for (double load : loads) {
            for (int k = 1; k <= 40; ++k) {
                if (states && k % 20 == 1) state(step, load);
                for (int s = 0; s < 2; ++s) {
                    push[s]->SetForce(ChVector3d(0, 0, s == 1 ? load * rightScale : load), false);
                    push[s]->SetApplicationPoint(spindle[s]->GetPos(), false);
                }
                sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
                sys.DoStepDynamics(1e-3);
                ++step;
                if (states) continue;
                if (k == 1 || k == 10 || k == 40 || std::getenv("AXLE_ALL_STEPS")) sample(step, load);
            }
        }
        if (states) state(step, 0);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -lChrono_vehicle -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/reference"
[[ ${4:-} == all-steps ]] && export AXLE_ALL_STEPS=1
for family in $families; do
    [[ -n ${FILES[$family]:-} ]] || { echo "unknown family: $family" >&2; exit 2; }
    files=()
    for f in ${FILES[$family]}; do
        if [[ $f == variant:* ]]; then
            # source|old|new[|old|new...]: every pair replaces every occurrence of its old text, in order.
            IFS='|' read -r -a parts <<< "${VARIANT[${f#variant:}]}"
            text=$(<"$data/${parts[0]}")
            for ((k = 1; k < ${#parts[@]}; k += 2)); do
                [[ $text == *"${parts[k]}"* ]] || { echo "variant ${f#variant:}: text not found: ${parts[k]}" >&2; exit 1; }
                text=${text//"${parts[k]}"/"${parts[k + 1]}"}
            done
            printf '%s\n' "$text" > "$tmp/${f#variant:}.json"
            files+=("$tmp/${f#variant:}.json")
            continue
        fi
        if [[ $f == *+* ]]; then files+=("$data/${f%%+*}+$data/${f#*+}"); else files+=("$data/$f"); fi; done
    if [[ $family == restart ]]; then export AXLE_STATES=1; else unset AXLE_STATES; fi
    "$tmp/reference" "$data/generic/chassis/Chassis.json" "${files[@]}" > "$out/axle-$family.csv" || echo "family $family stopped" >&2
done
