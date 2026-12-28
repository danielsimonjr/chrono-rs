// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Alessandro Tasora, Radu Serban
// =============================================================================

#include <limits>

#include "chrono/physics/ChLinkLockClearance.h"
#include "chrono/physics/ChSystem.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChLinkLockClearance)

ChLinkLockClearance::ChLinkLockClearance() {
    type = Type::CLEARANCE;

    clearance = 0.1;
    c_friction = 0.;
    c_restitution = 0.9;
    diameter = 0.8;

    contact_F_abs = VNULL;
    contact_V_abs = VNULL;

    LimitX().SetActive(true);
    LimitX().SetMax(clearance);
    LimitX().SetMin(-1000.0);

    // Mask: initialize our LinkMaskLF (lock formulation mask)
    mask.SetLockMask(false, false, false, false, true, true, false);
    BuildLink();
}

ChLinkLockClearance::ChLinkLockClearance(const ChLinkLockClearance& other) : ChLinkLockLock(other) {
    clearance = other.clearance;
    c_friction = other.c_friction;
    c_restitution = other.c_restitution;
    diameter = other.diameter;

    contact_F_abs = other.contact_F_abs;
    contact_V_abs = other.contact_V_abs;

    if (other.limit_X)
        limit_X.reset(other.limit_X->Clone());
}

double ChLinkLockClearance::GetEccentricity() const {
    return GetDistance();
}

double ChLinkLockClearance::GetAxisAngularLocation() const {
    if (!GetMarker2())
        return 0;
    double angle;
    ChVector3d axis;
    GetMarker2()->GetCoordsys().rot.GetAngleAxis(angle, axis);
    if (axis.z() < 0.0) {
        axis = Vmul(axis, -1.0);
        angle = CH_2PI - angle;
    }
    return angle;
}

double ChLinkLockClearance::GetRotationAngle() const {
    return GetRelAngle();
}

ChVector3d ChLinkLockClearance::GetContactPosAbs() const {
    if (!GetMarker2())
        return VNULL;
    const auto center = GetMarker2()->GetAbsCoordsys().pos;
    const auto axis = GetMarker2()->GetAbsFrame().TransformDirectionLocalToParent(VECT_Z);
    const auto offset = GetMarker1()->GetAbsCoordsys().pos - center;
    return center + Vdot(offset, axis) * axis - (clearance + diameter / 2) * GetContactNormalAbs();
}

ChVector3d ChLinkLockClearance::GetContactNormalAbs() const {
    if (!GetMarker2())
        return VECT_X;
    return GetMarker2()->GetAbsFrame().TransformDirectionLocalToParent(-VECT_X);
}

ChVector3d ChLinkLockClearance::GetContactForceAbs() const {
    return contact_F_abs;
}

double ChLinkLockClearance::GetContactForceNormal() const {
    if (!GetMarker2())
        return 0;
    return GetMarker2()->GetAbsFrame().TransformDirectionParentToLocal(contact_F_abs).x();
}

double ChLinkLockClearance::GetContactForceTangential() const {
    if (!GetMarker2())
        return 0;
    return GetMarker2()->GetAbsFrame().TransformDirectionParentToLocal(contact_F_abs).y();
}

double ChLinkLockClearance::GetContactSpeedTangential() const {
    if (!GetMarker2())
        return 0;
    return GetMarker2()->GetAbsFrame().TransformDirectionParentToLocal(contact_V_abs).y();
}

void ChLinkLockClearance::IntStateGather(const unsigned int off_x, ChState& x, const unsigned int off_v,
                                         ChStateDelta& v, double& T) {
    ChLinkLock::IntStateGather(off_x, x, off_v, v, T);
    initial_gap = limit_X->GetMax() - relM.pos.x();
    initial_speed = relM_dt.pos.x();
    initial_time = GetChTime();
    // A variable step may change the maximum friction impulse since the last scatter.
    UpdateForces(initial_time);
}

void ChLinkLockClearance::IntStateScatterReactions(const unsigned int off_L, const ChVectorDynamic<>& L) {
    ChLinkLock::IntStateScatterReactions(off_L, L);
    UpdateForces(GetChTime());
}

void ChLinkLockClearance::ConstraintsFetch_react(double factor) {
    ChLinkLock::ConstraintsFetch_react(factor);
    UpdateForces(GetChTime());
}

void ChLinkLockClearance::UpdateForces(double time) {
    C_force = VNULL;
    C_torque = VNULL;
    contact_F_abs = VNULL;
    contact_V_abs = VNULL;

    // The X lock row is free. The upper limit supplies the outward reaction on the hole.
    const double load = react_force.x();
    if (!limit_X->IsActive() || !limit_X->constr_upper.IsActive() || load <= 0 ||
        relM.pos.x() < limit_X->GetMax() - 1e-12)
        return;

    const ChVector3d point = GetContactPosAbs();
    const ChVector3d normal = GetContactNormalAbs();
    const ChVector3d v1 = m_body1->PointSpeedLocalToParent(m_body1->TransformPointParentToLocal(point));
    const ChVector3d v2 = m_body2->PointSpeedLocalToParent(m_body2->TransformPointParentToLocal(point));
    contact_V_abs = v1 - v2;
    const ChVector3d slip = contact_V_abs - normal * Vdot(normal, contact_V_abs);
    const double speed = slip.Length();
    ChVector3d friction = VNULL;
    if (speed > 1e-12 && GetFriction() > 0) {
        const auto tangent = slip / speed;
        double magnitude = GetFriction() * load;
        // An explicit Coulomb impulse must not drive the contact through zero slip.
        // J M^-1 J' includes both moment arms and both bodies' rotational inertia.
        double inverse_mass = 0;
        for (auto body : {m_body1, m_body2}) {
            auto& vars = body->Variables();
            if (!vars.IsActive())
                continue;
            ChVectorDynamic<> j(6);
            const auto torque = Vcross(point - body->GetPos(), tangent);
            j.segment(0, 3) = tangent.eigen();
            j.segment(3, 3) = body->TransformDirectionParentToLocal(torque).eigen();
            ChVectorDynamic<> response(6);
            vars.ComputeMassInverseTimesVector(response, j);
            inverse_mass += j.dot(response);
        }
        const double dt = GetSystem() ? GetSystem()->GetStep() : 0.;
        if (dt > 0 && inverse_mass > 0)
            magnitude = std::min(magnitude, speed / (dt * inverse_mass));
        friction = -magnitude * tangent;
    }

    // ChLinkMarkers applies the force at marker 1. Shift its moment to the actual wall contact.
    const auto& frame = marker2->GetAbsFrame();
    C_force = frame.TransformDirectionParentToLocal(friction);
    C_torque = frame.TransformDirectionParentToLocal(Vcross(point - marker1->GetAbsCoordsys().pos, friction));
    contact_F_abs = -load * normal - friction;
}

double ChLinkLockClearance::ReboundCorrection(double c,
                                                double c_vel,
                                                double recovery_clamp,
                                                bool do_clamp,
                                                bool incremental) const {
    if (!limit_X->IsActive() || !limit_X->constr_upper.IsActive() || c_restitution <= 0 || c <= 0 || c_vel <= 0)
        return 0;

    const double gap = limit_X->GetMax() - relM.pos.x();
    const double start_gap = incremental ? initial_gap : gap;
    const double approach = incremental ? initial_speed : relM_dt.pos.x();
    const double dt = incremental ? GetChTime() - initial_time : c_vel / c;
    if (approach < 0.15 || start_gap > approach * dt + 1e-12)
        return 0;

    // Replace the ordinary upper-stop term, retaining stronger penetration recovery.
    // Newton systems solve for a velocity increment relative to the current iterate.
    auto recovery = [&](double distance) {
        return do_clamp ? std::max(c * distance, -recovery_clamp) : c * distance;
    };
    const double target = std::min(recovery(start_gap), -c_vel * c_restitution * approach);
    return target - (incremental ? c_vel * relM_dt.pos.x() : 0.) - recovery(gap);
}

void ChLinkLockClearance::IntLoadConstraint_C(const unsigned int off_L,
                                              ChVectorDynamic<>& Qc,
                                              const double c,
                                              const double c_vel,
                                              bool do_clamp,
                                              double recovery_clamp) {
    ChLinkLock::IntLoadConstraint_C(off_L, Qc, c, c_vel, do_clamp, recovery_clamp);
    if (limit_X->IsActive() && limit_X->constr_upper.IsActive()) {
        const auto upper = off_L + m_num_constr + unsigned(limit_X->constr_lower.IsActive());
        bool incremental = false;
        if (GetSystem() && GetChTime() > initial_time) {
            const auto type = GetSystem()->GetTimestepperType();
            incremental = type == ChTimestepper::Type::EULER_IMPLICIT || type == ChTimestepper::Type::TRAPEZOIDAL ||
                          type == ChTimestepper::Type::HHT || type == ChTimestepper::Type::NEWMARK;
        }
        Qc(upper) += ReboundCorrection(c, c_vel, recovery_clamp, do_clamp, incremental);
    }
}

void ChLinkLockClearance::ConstraintsBiLoad_C(double factor, double recovery_clamp, bool do_clamp) {
    ChLinkLock::ConstraintsBiLoad_C(factor, recovery_clamp, do_clamp);
    auto& upper = limit_X->constr_upper;
    upper.SetRightHandSide(upper.GetRightHandSide() + ReboundCorrection(factor, 1., recovery_clamp, do_clamp, false));
}

void ChLinkLockClearance::SetClearance(double mset) {
    clearance = mset;
    limit_X->SetMax(clearance);
}

void ChLinkLockClearance::SetRestitution(double mset) {
    c_restitution = mset;
}

void ChLinkLockClearance::UpdateTime(double time) {
    // First, inherit to parent class
    ChLinkLockLock::UpdateTime(time);

    // Move (well, rotate...) marker 2 to align it in actuator direction

    // ! Require that the BDF routine of marker won't handle speed and acc.calculus of the moved marker 2!
    marker2->SetMotionType(ChMarker::MotionType::EXTERNAL);

    ChMatrix33<> ma;
    ma.SetFromQuaternion(marker2->GetAbsCoordsys().rot);

    ChVector3d absdist = Vsub(marker1->GetAbsCoordsys().pos, marker2->GetAbsCoordsys().pos);

    const ChVector3d mz = ma.GetAxisZ();
    ChVector3d my = Vcross(mz, absdist);
    const double radius = my.Length();
    // Treat roundoff in a purely axial separation as centered, too. Project world X onto
    // the plane normal to the hole, choosing a stable perpendicular when X is the hole axis.
    const bool centered = radius <= 16 * std::numeric_limits<double>::epsilon() * absdist.Length();
    if (centered) {
        my = VECT_X - mz * mz.x();
        my = my.Length() > 1e-6 ? Vcross(mz, Vcross(my, mz)) : Vcross(mz, VECT_Y);
    }
    my.Normalize();
    const ChVector3d mx = Vnorm(Vcross(my, mz));

    ma.SetFromDirectionAxes(mx, my, mz);

    // rotate "main" marker2 into tangent position
    marker2->ImposeAbsoluteTransform(ChFrame<>(marker2->GetAbsCoordsys().pos, ma.GetQuaternion()));

    // imposed relative positions/speeds
    deltaC.pos = VNULL;
    deltaC.pos.x() = clearance;  // distance is always on M2 'X' axis

    deltaC_dt.pos = VNULL;
    deltaC_dt.pos.x() = 0;  // distance speed

    deltaC_dtdt.pos = VNULL;

    // The hole is cylindrical. Axial motion contributes neither radius nor centripetal acceleration.
    if (!centered) {
        const double tangential = GetRelCoordsysDt().pos.y();
        deltaC_dtdt.pos.x() = -tangential * tangential / radius;
    }

    deltaC.rot = QUNIT;  // no relative rotations imposed!
    deltaC_dt.rot = QNULL;
    deltaC_dtdt.rot = QNULL;
}

void ChLinkLockClearance::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChLinkLockClearance>();

    // serialize parent class
    ChLinkLockLock::ArchiveOut(archive_out);

    // serialize all member data:
    archive_out << CHNVP(clearance);
    archive_out << CHNVP(c_friction);
    archive_out << CHNVP(c_restitution);
    archive_out << CHNVP(diameter);
}

/// Method to allow de serialization of transient data from archives.
void ChLinkLockClearance::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChLinkLockClearance>();

    // deserialize parent class
    ChLinkLockLock::ArchiveIn(archive_in);

    // deserialize all member data:
    archive_in >> CHNVP(clearance);
    archive_in >> CHNVP(c_friction);
    archive_in >> CHNVP(c_restitution);
    archive_in >> CHNVP(diameter);
    SetClearance(clearance);  // Rebuild the radial stop, which is absent from the legacy archive.
}

}  // end namespace chrono
