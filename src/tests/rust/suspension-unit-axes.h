// Unit axes for two suspension templates that put other axes into a rotation matrix: ChSingleWishbone.cpp:145-147 (an
// inclined arm) and ChMultiLink.cpp:254-262 and 273-281 (universal joints, axes of the class rounded and not at an exact
// right angle). Needs -fno-access-control.
#pragma once
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChMultiLink.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSingleWishbone.h"

using namespace chrono;
using namespace chrono::vehicle;

// Gives the arms of a single wishbone unit axes and attaches the arm joints and the shock at their hardpoints again.
// `frame` is the pose of the suspension with the axes of the world.
static void unit_arms(ChSuspension& susp, ChChassis& chassis, const ChVector3d& frame) {
    auto* s = dynamic_cast<ChSingleWishbone*>(&susp);
    if (!s)
        return;
    using P = ChSingleWishbone::PointId;
    for (int side = 0; side < 2; side++) {
        auto point = [&](P id) {
            auto p = s->getLocation(id);
            return frame + ChVector3d(p.x(), side == LEFT ? p.y() : -p.y(), p.z());
        };
        const auto v = (point(ChSingleWishbone::CA_U) - point(ChSingleWishbone::CA_C)).GetNormalized();
        const auto u = Vcross(v, ChVector3d(0, 0, 1)).GetNormalized();
        ChMatrix33<> rot;
        rot.SetFromDirectionAxes(u, v, Vcross(u, v));
        auto arm = s->m_control_arm[side];
        arm->SetRot(rot.GetQuaternion());
        auto joint = [&](ChJoint& j, std::shared_ptr<ChBody> a, std::shared_ptr<ChBody> b, const ChFrame<>& f) {
            std::dynamic_pointer_cast<ChLinkLock>(j.GetAsLink())->Initialize(a, b, f);
        };
        joint(*s->m_revoluteCA[side], chassis.GetBody(), arm, ChFrame<>(point(ChSingleWishbone::CA_C), QuatFromAngleY(CH_PI_2)));
        joint(*s->m_revoluteUA[side], arm, s->m_upright[side], ChFrame<>(point(ChSingleWishbone::CA_U), QUNIT));
        s->m_shock[side]->Initialize(chassis.GetBody(), arm, false, point(ChSingleWishbone::STRUT_C), point(ChSingleWishbone::STRUT_A));
    }
}

// Gives the universal joints of the lateral and trailing links of a multi-link suspension unit axes at a right angle: the
// chassis axis keeps its direction. `frame` as above.
static void unit_universals(ChSuspension& susp, ChChassis& chassis, const ChVector3d& frame) {
    auto* s = dynamic_cast<ChMultiLink*>(&susp);
    if (!s)
        return;
    using M = ChMultiLink;
    for (int side = 0; side < 2; side++) {
        auto mirror = [&](const ChVector3d& p) { return ChVector3d(p.x(), side == LEFT ? p.y() : -p.y(), p.z()); };
        auto fit = [&](ChLinkUniversal& joint, std::shared_ptr<ChBody> link, M::PointId at, M::DirectionId a, M::DirectionId b) {
            const auto u = mirror(s->getDirection(a)).GetNormalized();
            const auto y = mirror(s->getDirection(b));
            const auto v = (y - u * Vdot(u, y)).GetNormalized();
            ChMatrix33<> rot;
            rot.SetFromDirectionAxes(u, v, Vcross(u, v));
            joint.Initialize(link, chassis.GetBody(), ChFrame<>(frame + mirror(s->getLocation(at)), rot.GetQuaternion()));
        };
        fit(*s->m_universalLateralChassis[side], s->m_lateral[side], M::LAT_C, M::UNIV_AXIS_CHASSIS_LAT, M::UNIV_AXIS_LINK_LAT);
        fit(*s->m_universalTLChassis[side], s->m_trailingLink[side], M::TL_C, M::UNIV_AXIS_CHASSIS_TL, M::UNIV_AXIS_LINK_TL);
    }
}
