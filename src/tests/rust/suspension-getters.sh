#!/usr/bin/env bash
# Usage: bash suspension-getters.sh BUILD OUT
# The public getters of every JSON suspension class (DeDionAxle.h to ToeBarRigidPanhardAxle.h, all but
# GenericWheeledSuspension), for the data files of suspension-queries.sh read with ReadSuspensionJSON. Output:
# OUT/suspension-getters.csv. Each row is: case index, getter name, then its value:
#  - a number (double), 0 or 1 (bool), or x, y, z (vector);
#  - a force functor: the force at the rest length L0 that the class reports for it (getSpringRestLength,
#    getShockRestLength, getShockAHRestLength, ...) and (length, velocity) = (L0 - 0.05, -0.5), (L0, 0), (L0 + 0.05, 0.7),
#    (L0 + 0.15, 1.5), (L0 - 0.2, -2), (L0 + 0.3, 3) and (L0 + 0.6, 0.2) in m and m/s, the last ones past the stops;
#  - a torque functor: the torque at (rest angle, angle, speed) = (0, -0.2, -1), (0, 0, 0), (0, 0.1, 0.5) and (0, 0.3, 2);
#  - bushing data: K_lin, K_rot, D_lin, D_rot, K_lin_dof, K_rot_dof, D_lin_dof, D_rot_dof;
#  - "none" for an empty functor or bushing pointer.
# The case order is that of suspension-queries.sh, without its variant data files, then the variants of
# rust/tests/suspension-getters-variants.tsv (cases 26 and up), which give nonzero values to the alignment angles, the
# axle tube and housing COM, the portal offset, the shock rest length, the products of inertia and the bushing data.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_vehicle shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
FILES="generic/suspension/RigidSuspension.json generic/suspension/RigidPinnedAxle.json
citybus/suspension/CityBus_LeafspringAxle.json uaz/suspension/UAZBUS_RearLeafspringAxle.json
citybus/suspension/CityBus_ToeLeafspringAxle.json mtv/suspension/FMTV_ToeBarLeafSpringAxle.json
uaz/suspension/UAZBUS_RearSAELeafspringAxle.json uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json
generic/suspension/DeDionAxle.json generic/suspension/ToeBarDeDionAxle.json uaz/suspension/UAZBUS_RearPushPipeAxle.json
uaz/suspension/UAZBUS_FrontPushPipeAxle.json gclass/suspension/G500_RearAxle.json gclass/suspension/G500_FrontAxle.json
MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json
generic/suspension/SolidAxle.json generic/suspension/HendricksonPRIMAXX.json generic/suspension/DoubleWishbone.json
hmmwv/suspension/HMMWV_DoubleWishboneFront.json hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json
generic/suspension/MacPhersonStrut.json generic/suspension/MultiLink.json generic/suspension/ThreeLinkIRS.json
generic/suspension/SemiTrailingArm.json gator/json/Gator_SingleWishboneFront.json"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/suspension-getters.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
// Some classes declare their getters protected or private.
#define protected public
#define private public
#include "chrono_vehicle/wheeled_vehicle/suspension/DeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/DoubleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/DoubleWishboneReduced.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/HendricksonPRIMAXX.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/LeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/MacPhersonStrut.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/MultiLink.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/PushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/RigidPanhardAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/RigidPinnedAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/RigidSuspension.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SAELeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SAEToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SemiTrailingArm.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SingleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SolidAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SolidBellcrankThreeLinkAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SolidThreeLinkAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ThreeLinkIRS.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarDeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarPushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarRigidPanhardAxle.h"
#undef private
#undef protected

using namespace chrono;
using namespace chrono::vehicle;

static ChLinkTSDA tsda;
static ChLinkRSDA rsda;

template <class P>
static void emit(int id, const char* name, double v, P*) { std::cout << id << ',' << name << ',' << v << '\n'; }
template <class P>
static void emit(int id, const char* name, bool v, P*) { std::cout << id << ',' << name << ',' << int(v) << '\n'; }
template <class P>
static void emit(int id, const char* name, const ChVector3d& v, P*) {
    std::cout << id << ',' << name << ',' << v.x() << ',' << v.y() << ',' << v.z() << '\n';
}
static void emitForce(int id, const char* name, std::shared_ptr<ChLinkTSDA::ForceFunctor> f, double rest) {
    std::cout << id << ',' << name;
    if (!f) {
        std::cout << ",none\n";
        return;
    }
    const double samples[7][2] = {{-0.05, -0.5}, {0, 0}, {0.05, 0.7}, {0.15, 1.5}, {-0.2, -2}, {0.3, 3}, {0.6, 0.2}};
    for (auto& s : samples) std::cout << ',' << f->evaluate(0, rest, rest + s[0], s[1], tsda);
    std::cout << '\n';
}
template <class P>
static void emit(int id, const char* name, std::shared_ptr<ChLinkRSDA::TorqueFunctor> f, P*) {
    std::cout << id << ',' << name;
    if (!f) {
        std::cout << ",none\n";
        return;
    }
    const double samples[4][2] = {{-0.2, -1}, {0, 0}, {0.1, 0.5}, {0.3, 2}};
    for (auto& s : samples) std::cout << ',' << f->evaluate(0, 0, s[0], s[1], rsda);
    std::cout << '\n';
}
template <class P>
static void emit(int id, const char* name, std::shared_ptr<ChJoint::BushingData> b, P*) {
    std::cout << id << ',' << name;
    if (!b) {
        std::cout << ",none\n";
        return;
    }
    std::cout << ',' << b->K_lin << ',' << b->K_rot << ',' << b->D_lin << ',' << b->D_rot << ',' << b->K_lin_dof << ','
              << b->K_rot_dof << ',' << b->D_lin_dof << ',' << b->D_rot_dof << '\n';
}

static void getters(ChSuspension* s, int id) {
    if (auto p = dynamic_cast<DeDionAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getWattCenterMass", p->getWattCenterMass(), p);
        emit(id, "getWattSideMass", p->getWattSideMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getWattLinkRadius", p->getWattLinkRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getWattCenterInertia", p->getWattCenterInertia(), p);
        emit(id, "getWattSideInertia", p->getWattSideInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<DoubleWishbone*>(s)) {
        emit(id, "UseTierodBodies", p->UseTierodBodies(), p);
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getUCAMass", p->getUCAMass(), p);
        emit(id, "getLCAMass", p->getLCAMass(), p);
        emit(id, "getUprightMass", p->getUprightMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getUCARadius", p->getUCARadius(), p);
        emit(id, "getLCARadius", p->getLCARadius(), p);
        emit(id, "getUprightRadius", p->getUprightRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getUCAInertiaMoments", p->getUCAInertiaMoments(), p);
        emit(id, "getUCAInertiaProducts", p->getUCAInertiaProducts(), p);
        emit(id, "getLCAInertiaMoments", p->getLCAInertiaMoments(), p);
        emit(id, "getLCAInertiaProducts", p->getLCAInertiaProducts(), p);
        emit(id, "getUprightInertiaMoments", p->getUprightInertiaMoments(), p);
        emit(id, "getUprightInertiaProducts", p->getUprightInertiaProducts(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getUCABushingData", p->getUCABushingData(), p);
        emit(id, "getLCABushingData", p->getLCABushingData(), p);
        emit(id, "getTierodBushingData", p->getTierodBushingData(), p);
    }
    if (auto p = dynamic_cast<DoubleWishboneReduced*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getUprightMass", p->getUprightMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getUprightRadius", p->getUprightRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getUprightInertia", p->getUprightInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getSpringRestLength());
    }
    if (auto p = dynamic_cast<HendricksonPRIMAXX*>(s)) {
        emit(id, "UseTierodBodies", p->UseTierodBodies(), p);
        emit(id, "getAxlehousingCOM", p->getAxlehousingCOM(), p);
        emit(id, "getTransversebeamCOM", p->getTransversebeamCOM(), p);
        emit(id, "getAxlehousingMass", p->getAxlehousingMass(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getTorquerodMass", p->getTorquerodMass(), p);
        emit(id, "getLowerbeamMass", p->getLowerbeamMass(), p);
        emit(id, "getTransversebeamMass", p->getTransversebeamMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getAxlehousingRadius", p->getAxlehousingRadius(), p);
        emit(id, "getKnuckleRadius", p->getKnuckleRadius(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getTorquerodRadius", p->getTorquerodRadius(), p);
        emit(id, "getLowerbeamRadius", p->getLowerbeamRadius(), p);
        emit(id, "getTransversebeamRadius", p->getTransversebeamRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getAxlehousingInertia", p->getAxlehousingInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getTorquerodInertia", p->getTorquerodInertia(), p);
        emit(id, "getLowerbeamInertia", p->getLowerbeamInertia(), p);
        emit(id, "getTransversebeamInertia", p->getTransversebeamInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getShockAHRestLength", p->getShockAHRestLength(), p);
        emitForce(id, "getShockAHForceCallback", p->getShockAHForceCallback(), p->getShockAHRestLength());
        emit(id, "getShockLBRestLength", p->getShockLBRestLength(), p);
        emitForce(id, "getShockLBForceCallback", p->getShockLBForceCallback(), p->getShockLBRestLength());
        emit(id, "getTierodBushingData", p->getTierodBushingData(), p);
    }
    if (auto p = dynamic_cast<LeafspringAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<MacPhersonStrut*>(s)) {
        emit(id, "UseTierodBodies", p->UseTierodBodies(), p);
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getStrutMass", p->getStrutMass(), p);
        emit(id, "getLCAMass", p->getLCAMass(), p);
        emit(id, "getUprightMass", p->getUprightMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getStrutRadius", p->getStrutRadius(), p);
        emit(id, "getLCARadius", p->getLCARadius(), p);
        emit(id, "getUprightRadius", p->getUprightRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getStrutInertia", p->getStrutInertia(), p);
        emit(id, "getLCAInertia", p->getLCAInertia(), p);
        emit(id, "getUprightInertia", p->getUprightInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getLCABushingData", p->getLCABushingData(), p);
        emit(id, "getTierodBushingData", p->getTierodBushingData(), p);
    }
    if (auto p = dynamic_cast<MultiLink*>(s)) {
        emit(id, "UseTierodBodies", p->UseTierodBodies(), p);
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getUpperArmMass", p->getUpperArmMass(), p);
        emit(id, "getLateralMass", p->getLateralMass(), p);
        emit(id, "getTrailingLinkMass", p->getTrailingLinkMass(), p);
        emit(id, "getUprightMass", p->getUprightMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getUpperArmRadius", p->getUpperArmRadius(), p);
        emit(id, "getLateralRadius", p->getLateralRadius(), p);
        emit(id, "getTrailingLinkRadius", p->getTrailingLinkRadius(), p);
        emit(id, "getUprightRadius", p->getUprightRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getUpperArmInertia", p->getUpperArmInertia(), p);
        emit(id, "getLateralInertia", p->getLateralInertia(), p);
        emit(id, "getTrailingLinkInertia", p->getTrailingLinkInertia(), p);
        emit(id, "getUprightInertia", p->getUprightInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getTierodBushingData", p->getTierodBushingData(), p);
    }
    if (auto p = dynamic_cast<PushPipeAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getPanhardRodRadius", p->getPanhardRodRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getPanhardRodInertia", p->getPanhardRodInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getPanhardRodMass", p->getPanhardRodMass(), p);
        emit(id, "getPortalOffset", p->getPortalOffset(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<RigidPanhardAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getARBRadius", p->getARBRadius(), p);
        emit(id, "getPanhardRodRadius", p->getPanhardRodRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getARBMass", p->getARBMass(), p);
        emit(id, "getPanhardRodMass", p->getPanhardRodMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getARBInertia", p->getARBInertia(), p);
        emit(id, "getPanhardRodInertia", p->getPanhardRodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getARBStiffness", p->getARBStiffness(), p);
        emit(id, "getARBDamping", p->getARBDamping(), p);
    }
    if (auto p = dynamic_cast<RigidPinnedAxle*>(s)) {
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getAxlePinLocation", p->getAxlePinLocation(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
    }
    if (auto p = dynamic_cast<RigidSuspension*>(s)) {
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
    }
    if (auto p = dynamic_cast<SAELeafspringAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getFrontLeafMass", p->getFrontLeafMass(), p);
        emit(id, "getRearLeafMass", p->getRearLeafMass(), p);
        emit(id, "getClampMass", p->getClampMass(), p);
        emit(id, "getShackleMass", p->getShackleMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getFrontLeafInertia", p->getFrontLeafInertia(), p);
        emit(id, "getRearLeafInertia", p->getRearLeafInertia(), p);
        emit(id, "getClampInertia", p->getClampInertia(), p);
        emit(id, "getShackleInertia", p->getShackleInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getLatTorqueFunctorA", p->getLatTorqueFunctorA(), p);
        emit(id, "getLatTorqueFunctorB", p->getLatTorqueFunctorB(), p);
        emit(id, "getVertTorqueFunctorA", p->getVertTorqueFunctorA(), p);
        emit(id, "getVertTorqueFunctorB", p->getVertTorqueFunctorB(), p);
        emit(id, "getShackleBushingData", p->getShackleBushingData(), p);
        emit(id, "getClampBushingData", p->getClampBushingData(), p);
        emit(id, "getLeafspringBushingData", p->getLeafspringBushingData(), p);
    }
    if (auto p = dynamic_cast<SAEToeBarLeafspringAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getDraglinkMass", p->getDraglinkMass(), p);
        emit(id, "getFrontLeafMass", p->getFrontLeafMass(), p);
        emit(id, "getRearLeafMass", p->getRearLeafMass(), p);
        emit(id, "getClampMass", p->getClampMass(), p);
        emit(id, "getShackleMass", p->getShackleMass(), p);
        emit(id, "getKnuckleRadius", p->getKnuckleRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getDraglinkRadius", p->getDraglinkRadius(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getDraglinkInertia", p->getDraglinkInertia(), p);
        emit(id, "getFrontLeafInertia", p->getFrontLeafInertia(), p);
        emit(id, "getRearLeafInertia", p->getRearLeafInertia(), p);
        emit(id, "getClampInertia", p->getClampInertia(), p);
        emit(id, "getShackleInertia", p->getShackleInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getLatTorqueFunctorA", p->getLatTorqueFunctorA(), p);
        emit(id, "getLatTorqueFunctorB", p->getLatTorqueFunctorB(), p);
        emit(id, "getVertTorqueFunctorA", p->getVertTorqueFunctorA(), p);
        emit(id, "getVertTorqueFunctorB", p->getVertTorqueFunctorB(), p);
        emit(id, "getShackleBushingData", p->getShackleBushingData(), p);
        emit(id, "getClampBushingData", p->getClampBushingData(), p);
        emit(id, "getLeafspringBushingData", p->getLeafspringBushingData(), p);
    }
    if (auto p = dynamic_cast<SemiTrailingArm*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getArmMass", p->getArmMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getArmRadius", p->getArmRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getArmInertia", p->getArmInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getCABushingData", p->getCABushingData(), p);
    }
    if (auto p = dynamic_cast<SingleWishbone*>(s)) {
        emit(id, "UseTierodBodies", p->UseTierodBodies(), p);
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getCAMass", p->getCAMass(), p);
        emit(id, "getUprightMass", p->getUprightMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getCARadius", p->getCARadius(), p);
        emit(id, "getUprightRadius", p->getUprightRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getCAInertiaMoments", p->getCAInertiaMoments(), p);
        emit(id, "getCAInertiaProducts", p->getCAInertiaProducts(), p);
        emit(id, "getUprightInertiaMoments", p->getUprightInertiaMoments(), p);
        emit(id, "getUprightInertiaProducts", p->getUprightInertiaProducts(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getCABushingData", p->getCABushingData(), p);
        emit(id, "getTierodBushingData", p->getTierodBushingData(), p);
    }
    if (auto p = dynamic_cast<SolidAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getULMass", p->getULMass(), p);
        emit(id, "getLLMass", p->getLLMass(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getDraglinkMass", p->getDraglinkMass(), p);
        emit(id, "getBellCrankMass", p->getBellCrankMass(), p);
        emit(id, "getTrackbarMass", p->getTrackbarMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getULRadius", p->getULRadius(), p);
        emit(id, "getLLRadius", p->getLLRadius(), p);
        emit(id, "getKnuckleRadius", p->getKnuckleRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getDraglinkRadius", p->getDraglinkRadius(), p);
        emit(id, "getBellCrankRadius", p->getBellCrankRadius(), p);
        emit(id, "getTrackbarRadius", p->getTrackbarRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getULInertia", p->getULInertia(), p);
        emit(id, "getLLInertia", p->getLLInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getDraglinkInertia", p->getDraglinkInertia(), p);
        emit(id, "getBellCrankInertia", p->getBellCrankInertia(), p);
        emit(id, "getTrackbarInertia", p->getTrackbarInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
    }
    if (auto p = dynamic_cast<SolidBellcrankThreeLinkAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getDraglinkMass", p->getDraglinkMass(), p);
        emit(id, "getBellcrankMass", p->getBellcrankMass(), p);
        emit(id, "getTriangleMass", p->getTriangleMass(), p);
        emit(id, "getLinkMass", p->getLinkMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getBellcrankInertia", p->getBellcrankInertia(), p);
        emit(id, "getDraglinkInertia", p->getDraglinkInertia(), p);
        emit(id, "getTriangleInertia", p->getTriangleInertia(), p);
        emit(id, "getLinkInertia", p->getLinkInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<SolidThreeLinkAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getTriangleMass", p->getTriangleMass(), p);
        emit(id, "getLinkMass", p->getLinkMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getTriangleInertia", p->getTriangleInertia(), p);
        emit(id, "getLinkInertia", p->getLinkInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<ThreeLinkIRS*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getArmMass", p->getArmMass(), p);
        emit(id, "getUpperLinkMass", p->getUpperLinkMass(), p);
        emit(id, "getLowerLinkMass", p->getLowerLinkMass(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getArmRadius", p->getArmRadius(), p);
        emit(id, "getUpperLinkRadius", p->getUpperLinkRadius(), p);
        emit(id, "getLowerLinkRadius", p->getLowerLinkRadius(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getArmInertia", p->getArmInertia(), p);
        emit(id, "getUpperLinkInertia", p->getUpperLinkInertia(), p);
        emit(id, "getLowerLinkInertia", p->getLowerLinkInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
        emit(id, "getArmChassisBushingData", p->getArmChassisBushingData(), p);
        emit(id, "getArmUpperBushingData", p->getArmUpperBushingData(), p);
        emit(id, "getArmLowerBushingData", p->getArmLowerBushingData(), p);
        emit(id, "getChassisUpperBushingData", p->getChassisUpperBushingData(), p);
        emit(id, "getChassisLowerBushingData", p->getChassisLowerBushingData(), p);
    }
    if (auto p = dynamic_cast<ToeBarDeDionAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getDraglinkMass", p->getDraglinkMass(), p);
        emit(id, "getWattCenterMass", p->getWattCenterMass(), p);
        emit(id, "getWattSideMass", p->getWattSideMass(), p);
        emit(id, "getWattLinkRadius", p->getWattLinkRadius(), p);
        emit(id, "getKnuckleRadius", p->getKnuckleRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getDraglinkRadius", p->getDraglinkRadius(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getDraglinkInertia", p->getDraglinkInertia(), p);
        emit(id, "getWattCenterInertia", p->getWattCenterInertia(), p);
        emit(id, "getWattSideInertia", p->getWattSideInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<ToeBarLeafspringAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getDraglinkMass", p->getDraglinkMass(), p);
        emit(id, "getKnuckleRadius", p->getKnuckleRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getDraglinkRadius", p->getDraglinkRadius(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getDraglinkInertia", p->getDraglinkInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<ToeBarPushPipeAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getDraglinkMass", p->getDraglinkMass(), p);
        emit(id, "getKnuckleRadius", p->getKnuckleRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getDraglinkRadius", p->getDraglinkRadius(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getPanhardRodMass", p->getPanhardRodMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getPanhardRodRadius", p->getPanhardRodRadius(), p);
        emit(id, "getPortalOffset", p->getPortalOffset(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getDraglinkInertia", p->getDraglinkInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getPanhardRodInertia", p->getPanhardRodInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
    if (auto p = dynamic_cast<ToeBarRigidPanhardAxle*>(s)) {
        emit(id, "getCamberAngle", p->getCamberAngle(), p);
        emit(id, "getToeAngle", p->getToeAngle(), p);
        emit(id, "getKnuckleMass", p->getKnuckleMass(), p);
        emit(id, "getTierodMass", p->getTierodMass(), p);
        emit(id, "getDraglinkMass", p->getDraglinkMass(), p);
        emit(id, "getPanhardRodMass", p->getPanhardRodMass(), p);
        emit(id, "getKnuckleRadius", p->getKnuckleRadius(), p);
        emit(id, "getTierodRadius", p->getTierodRadius(), p);
        emit(id, "getPanhardRodRadius", p->getPanhardRodRadius(), p);
        emit(id, "getDraglinkRadius", p->getDraglinkRadius(), p);
        emit(id, "getARBRadius", p->getARBRadius(), p);
        emit(id, "getAxleTubeCOM", p->getAxleTubeCOM(), p);
        emit(id, "getSpindleRadius", p->getSpindleRadius(), p);
        emit(id, "getSpindleWidth", p->getSpindleWidth(), p);
        emit(id, "getAxleTubeMass", p->getAxleTubeMass(), p);
        emit(id, "getSpindleMass", p->getSpindleMass(), p);
        emit(id, "getARBMass", p->getARBMass(), p);
        emit(id, "getAxleTubeRadius", p->getAxleTubeRadius(), p);
        emit(id, "getAxleTubeInertia", p->getAxleTubeInertia(), p);
        emit(id, "getSpindleInertia", p->getSpindleInertia(), p);
        emit(id, "getKnuckleInertia", p->getKnuckleInertia(), p);
        emit(id, "getTierodInertia", p->getTierodInertia(), p);
        emit(id, "getDraglinkInertia", p->getDraglinkInertia(), p);
        emit(id, "getARBInertia", p->getARBInertia(), p);
        emit(id, "getPanhardRodInertia", p->getPanhardRodInertia(), p);
        emit(id, "getAxleInertia", p->getAxleInertia(), p);
        emit(id, "getSpringRestLength", p->getSpringRestLength(), p);
        emit(id, "getShockRestLength", p->getShockRestLength(), p);
        emit(id, "getARBStiffness", p->getARBStiffness(), p);
        emit(id, "getARBDamping", p->getARBDamping(), p);
        emitForce(id, "getSpringForceFunctor", p->getSpringForceFunctor(), p->getSpringRestLength());
        emitForce(id, "getShockForceFunctor", p->getShockForceFunctor(), p->getShockRestLength());
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int c = 1; c < argc; ++c) {
        auto susp = ReadSuspensionJSON(argv[c]);
        new std::shared_ptr<ChSuspension>(susp);
        getters(susp.get(), c - 1);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -lChrono_vehicle -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/reference"
files=()
for f in $FILES; do files+=("$data/$f"); done
# Then one case per variant of rust/tests/suspension-getters-variants.tsv, in the order of first appearance: the source
# file with each (old, new) row applied in turn to the first occurrence of old. A missing old text stops the script.
declare -A text
order=()
while IFS=$'\t' read -r name source old new; do
    if [[ -z ${text[$name]+set} ]]; then
        text[$name]=$(< "$data/$source")
        order+=("$name")
    fi
    if [[ ${text[$name]} != *"$old"* ]]; then
        echo "variant $name: text not found: $old" >&2
        exit 1
    fi
    text[$name]=${text[$name]/"$old"/"$new"}
done < "$root/rust/tests/suspension-getters-variants.tsv"
for name in "${order[@]}"; do
    printf '%s\n' "${text[$name]}" > "$tmp/$name.json"
    files+=("$tmp/$name.json")
done
"$tmp/reference" "${files[@]}" > "$out/suspension-getters.csv"
