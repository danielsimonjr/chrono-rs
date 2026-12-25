// Descriptions of the chrono_models suspension classes as the keys of the C++ JSON templates MacPhersonStrut,
// RigidSuspension, RigidPinnedAxle, SolidAxle and HendricksonPRIMAXX, and a dump of an installed suspension, for the
// models-*.sh generators. Needs -fno-access-control. Port keys of a description: see models-tsda.h; `port` false
// leaves them out for the C++ template.
#pragma once

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ostream>
#include <stdexcept>
#include <vector>

#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/chassis/ChRigidChassis.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChHendricksonPRIMAXX.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChMacPhersonStrut.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChRigidPinnedAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChRigidSuspension.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSolidAxle.h"
#include "models-doc.h"
#include "models-tsda.h"

namespace modelsusp {
using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

// ---- DoubleWishbone. `spring` and `shock` write the force keys of the two elements.
using DW = ChDoubleWishbone;
inline void wishbone_body(Doc& d, const std::string& p, double mass, const ChVector3d& com, const ChVector3d& moments,
                          const ChVector3d& products, double radius) {
    d.n(p + "|Mass", mass);
    d.v3(p + "|COM", com);
    d.v3(p + "|Moments of Inertia", moments);
    d.v3(p + "|Products of Inertia", products);
    d.n(p + "|Radius", radius);
}
template <class Spring, class Shock>
Doc wishbone_doc(const std::string& vehicle, const std::string& name, DW& x, Spring spring, Shock shock) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "DoubleWishbone");
    d.b("Vehicle-Frame Inertia", x.m_vehicle_frame_inertia);
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(DW::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    wishbone_body(d, "Upright", x.getUprightMass(), x.getLocation(DW::UPRIGHT), x.getUprightInertiaMoments(),
         x.getUprightInertiaProducts(), x.getUprightRadius());
    wishbone_body(d, "Upper Control Arm", x.getUCAMass(), x.getLocation(DW::UCA_CM), x.getUCAInertiaMoments(),
         x.getUCAInertiaProducts(), x.getUCARadius());
    d.v3("Upper Control Arm|Location Chassis Front", x.getLocation(DW::UCA_F));
    d.v3("Upper Control Arm|Location Chassis Back", x.getLocation(DW::UCA_B));
    d.v3("Upper Control Arm|Location Upright", x.getLocation(DW::UCA_U));
    wishbone_body(d, "Lower Control Arm", x.getLCAMass(), x.getLocation(DW::LCA_CM), x.getLCAInertiaMoments(),
         x.getLCAInertiaProducts(), x.getLCARadius());
    d.v3("Lower Control Arm|Location Chassis Front", x.getLocation(DW::LCA_F));
    d.v3("Lower Control Arm|Location Chassis Back", x.getLocation(DW::LCA_B));
    d.v3("Lower Control Arm|Location Upright", x.getLocation(DW::LCA_U));
    if (x.getUCABushingData() || x.getLCABushingData() || x.getTierodBushingData())
        throw std::runtime_error("bushings are not exported");
    if (x.UseTierodBodies()) {
        d.n("Tierod|Mass", x.getTierodMass());
        d.n("Tierod|Radius", x.getTierodRadius());
        d.v3("Tierod|Inertia", x.getTierodInertia());
    }
    d.v3("Tierod|Location Chassis", x.getLocation(DW::TIEROD_C));
    d.v3("Tierod|Location Upright", x.getLocation(DW::TIEROD_U));
    d.v3("Spring|Location Chassis", x.getLocation(DW::SPRING_C));
    d.v3("Spring|Location Arm", x.getLocation(DW::SPRING_A));
    spring(d);
    d.v3("Shock|Location Chassis", x.getLocation(DW::SHOCK_C));
    d.v3("Shock|Location Arm", x.getLocation(DW::SHOCK_A));
    shock(d);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

// ---- MacPhersonStrut
// The damper keys of a strut: with `port` a degressive damper takes one coefficient per stroke, also when they are equal.
inline void strut_damper(Doc& d, const std::string& p, ChLinkTSDA::ForceFunctor* f, bool port) {
    auto* g = dynamic_cast<utils::DegressiveDamperForce*>(f);
    if (!g || !port)
        return modeldoc::damper(d, p, f, port);
    d.n(p + "|Damping Coefficient Compression", g->m_c_compression);
    d.n(p + "|Damping Coefficient Expansion", g->m_c_expansion);
    d.n(p + "|Degressivity Compression", g->m_degr_compression);
    d.n(p + "|Degressivity Expansion", g->m_degr_expansion);
}
using M = ChMacPhersonStrut;
inline Doc strut_doc(const std::string& vehicle, const std::string& name, M& x, bool port) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "MacPhersonStrut");
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(M::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Upright|Mass", x.getUprightMass());
    d.v3("Upright|COM", x.getLocation(M::UPRIGHT));
    d.v3("Upright|Inertia", x.getUprightInertia());
    d.n("Upright|Radius", x.getUprightRadius());
    d.n("Control Arm|Mass", x.getLCAMass());
    d.v3("Control Arm|COM", x.getLocation(M::LCA_CM));
    d.v3("Control Arm|Inertia", x.getLCAInertia());
    d.n("Control Arm|Radius", x.getLCARadius());
    d.v3("Control Arm|Location Chassis Front", x.getLocation(M::LCA_F));
    d.v3("Control Arm|Location Chassis Back", x.getLocation(M::LCA_B));
    d.v3("Control Arm|Location Upright", x.getLocation(M::LCA_U));
    if (x.getLCABushingData() || x.getTierodBushingData())
        throw std::runtime_error("bushings are not exported");
    d.n("Strut|Mass", x.getStrutMass());
    d.v3("Strut|Inertia", x.getStrutInertia());
    d.n("Strut|Radius", x.getStrutRadius());
    if (x.UseTierodBodies()) {
        d.n("Tierod|Mass", x.getTierodMass());
        d.n("Tierod|Radius", x.getTierodRadius());
        d.v3("Tierod|Inertia", x.getTierodInertia());
    }
    d.v3("Tierod|Location Chassis", x.getLocation(M::TIEROD_C));
    d.v3("Tierod|Location Upright", x.getLocation(M::TIEROD_U));
    d.v3("Spring|Location Chassis", x.getLocation(M::SPRING_C));
    d.v3("Spring|Location Upright", x.getLocation(M::SPRING_U));
    // Stop curves other than those of enable_stops take the port keys of models-tsda.h.
    modeldoc::spring(d, "Spring", x.getSpringForceFunctor().get(), x.getSpringRestLength());
    d.v3("Shock|Location Chassis", x.getLocation(M::SHOCK_C));
    d.v3("Shock|Location Upright", x.getLocation(M::SHOCK_U));
    strut_damper(d, "Shock", x.getShockForceFunctor().get(), port);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

// ---- RigidSuspension
inline Doc rigid_doc(const std::string& vehicle, const std::string& name, ChRigidSuspension& x, bool) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "RigidSuspension");
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(ChRigidSuspension::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

// ---- SolidAxle and LeafspringAxle
template <class A>
inline void spindle_tube(Doc& d, A& x) {
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(A::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Axle Tube|Mass", x.getAxleTubeMass());
    d.v3("Axle Tube|COM", x.getAxleTubeCOM());
    d.v3("Axle Tube|Inertia", x.getAxleTubeInertia());
    d.n("Axle Tube|Radius", x.getAxleTubeRadius());
}
template <class A>
inline void elements(Doc& d, A& x, bool port) {
    d.v3("Spring|Location Chassis", x.getLocation(A::SPRING_C));
    d.v3("Spring|Location Axle", x.getLocation(A::SPRING_A));
    // Stop curves other than those of enable_stops take the port keys of models-tsda.h.
    modeldoc::spring(d, "Spring", x.getSpringForceFunctor().get(), x.getSpringRestLength());
    d.v3("Shock|Location Chassis", x.getLocation(A::SHOCK_C));
    d.v3("Shock|Location Axle", x.getLocation(A::SHOCK_A));
    modeldoc::damper(d, "Shock", x.getShockForceFunctor().get(), port);
    d.n("Axle|Inertia", x.getAxleInertia());
}
using SA = ChSolidAxle;
inline void link(Doc& d, const std::string& p, double mass, const ChVector3d& inertia, double radius) {
    d.n(p + "|Mass", mass);
    d.v3(p + "|Inertia", inertia);
    d.n(p + "|Radius", radius);
}
inline Doc solid_doc(const std::string& vehicle, const std::string& name, SA& x, bool port, bool trackbar = true) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "SolidAxle");
    spindle_tube(d, x);
    d.n("Knuckle|Mass", x.getKnuckleMass());
    d.v3("Knuckle|COM", x.getLocation(SA::KNUCKLE_CM));
    d.v3("Knuckle|Inertia", x.getKnuckleInertia());
    d.n("Knuckle|Radius", x.getKnuckleRadius());
    d.v3("Knuckle|Location Lower", x.getLocation(SA::KNUCKLE_L));
    d.v3("Knuckle|Location Upper", x.getLocation(SA::KNUCKLE_U));
    d.n("Upper Link|Mass", x.getULMass());
    d.v3("Upper Link|COM", x.getLocation(SA::UL_CM));
    d.v3("Upper Link|Inertia", x.getULInertia());
    d.n("Upper Link|Radius", x.getULRadius());
    d.v3("Upper Link|Location Chassis", x.getLocation(SA::UL_C));
    d.v3("Upper Link|Location Axle", x.getLocation(SA::UL_A));
    d.n("Lower Link|Mass", x.getLLMass());
    d.v3("Lower Link|COM", x.getLocation(SA::LL_CM));
    d.v3("Lower Link|Inertia", x.getLLInertia());
    d.n("Lower Link|Radius", x.getLLRadius());
    d.v3("Lower Link|Location Chassis", x.getLocation(SA::LL_C));
    d.v3("Lower Link|Location Axle", x.getLocation(SA::LL_A));
    if (trackbar) {
        link(d, "Trackbar", x.getTrackbarMass(), x.getTrackbarInertia(), x.getTrackbarRadius());
        d.v3("Trackbar|Location Axle", x.getLocation(SA::TRACKBAR_A));
        d.v3("Trackbar|Location Chassis", x.getLocation(SA::TRACKBAR_C));
    }
    link(d, "Tierod", x.getTierodMass(), x.getTierodInertia(), x.getTierodRadius());
    d.v3("Tierod|Location Knuckle", x.getLocation(SA::TIEROD_K));
    link(d, "Draglink", x.getDraglinkMass(), x.getDraglinkInertia(), x.getDraglinkRadius());
    d.v3("Draglink|Location Chassis", x.getLocation(SA::DRAGLINK_C));
    d.v3("Draglink|Location Bell Crank", x.getLocation(SA::BELLCRANK_DRAGLINK));
    link(d, "Bell Crank", x.getBellCrankMass(), x.getBellCrankInertia(), x.getBellCrankRadius());
    d.v3("Bell Crank|Location Tierod", x.getLocation(SA::BELLCRANK_TIEROD));
    d.v3("Bell Crank|Location Axle", x.getLocation(SA::BELLCRANK_AXLE));
    elements(d, x, port);
    return d;
}

// ---- RigidPinnedAxle
inline Doc pinned_doc(const std::string& vehicle, const std::string& name, ChRigidPinnedAxle& x) {
    using P = ChRigidPinnedAxle;
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "RigidPinnedAxle");
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(P::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Tube|Mass", x.getAxleTubeMass());
    d.v3("Tube|COM", x.getAxleTubeCOM());
    d.v3("Tube|Inertia", x.getAxleTubeInertia());
    d.n("Tube|Radius", x.getAxleTubeRadius());
    d.v3("Tube|Pin Location", x.getAxlePinLocation());
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

// ---- HendricksonPRIMAXX
// The class sets its shocks as LinearSpringDamperForce, whose rest length the template reads but never applies.
inline Doc primaxx_doc(const std::string& vehicle, const std::string& name, ChHendricksonPRIMAXX& x) {
    using P = ChHendricksonPRIMAXX;
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "HendricksonPRIMAXX");
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(P::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    auto body = [&](const std::string& p, double m, const ChVector3d& com, const ChVector3d& i, double r) {
        d.n(p + "|Mass", m);
        d.v3(p + "|COM", com);
        d.v3(p + "|Inertia", i);
        d.n(p + "|Radius", r);
    };
    body("Axle Housing", x.getAxlehousingMass(), x.getAxlehousingCOM(), x.getAxlehousingInertia(),
         x.getAxlehousingRadius());
    body("Transverse Beam", x.getTransversebeamMass(), x.getTransversebeamCOM(), x.getTransversebeamInertia(),
         x.getTransversebeamRadius());
    body("Lower Beam", x.getLowerbeamMass(), x.getLocation(P::LOWERBEAM_CM), x.getLowerbeamInertia(),
         x.getLowerbeamRadius());
    d.v3("Lower Beam|Chassis Attachment Point", x.getLocation(P::LOWERBEAM_C));
    d.v3("Lower Beam|Axle Housing Attachment Point", x.getLocation(P::LOWERBEAM_AH));
    d.v3("Lower Beam|Transverse Beam Attachment Point", x.getLocation(P::LOWERBEAM_TB));
    body("Torque Rod", x.getTorquerodMass(), x.getLocation(P::TORQUEROD_CM), x.getTorquerodInertia(),
         x.getTorquerodRadius());
    d.v3("Torque Rod|Chassis Attachment Point", x.getLocation(P::TORQUEROD_C));
    d.v3("Torque Rod|Axle Housing Attachment Point", x.getLocation(P::TORQUEROD_AH));
    body("Knuckle", x.getKnuckleMass(), x.getLocation(P::KNUCKLE_CM), x.getKnuckleInertia(), x.getKnuckleRadius());
    d.v3("Knuckle|Lower Attachment Point", x.getLocation(P::KNUCKLE_L));
    d.v3("Knuckle|Upper Attachment Point", x.getLocation(P::KNUCKLE_U));
    if (x.UseTierodBodies())
        throw std::runtime_error("tie rod bodies are not exported");
    d.v3("Tierod|Location Chassis", x.getLocation(P::TIEROD_C));
    d.v3("Tierod|Location Knuckle", x.getLocation(P::TIEROD_K));
    auto shock = [&](const std::string& p, const std::string& end, P::PointId a, P::PointId b,
                     ChLinkTSDA::ForceFunctor* f, double rest) {
        auto* l = dynamic_cast<utils::LinearSpringDamperForce*>(f);
        if (!l || l->m_P != 0)
            throw std::runtime_error("unsupported shock functor");
        d.v3(p + "|Location Chassis", x.getLocation(a));
        d.v3(p + "|" + end, x.getLocation(b));
        d.n(p + "|Free Length", rest);
        d.n(p + "|Spring Coefficient", l->m_k);
        d.n(p + "|Damping Coefficient", l->m_c);
    };
    shock("Shock Axle Housing", "Location Axle Housing", P::SHOCKAH_C, P::SHOCKAH_AH, x.getShockAHForceCallback().get(),
          x.getShockAHRestLength());
    shock("Shock Lower Beam", "Location Lower Beam", P::SHOCKLB_C, P::SHOCKLB_LB, x.getShockLBForceCallback().get(),
          x.getShockLBRestLength());
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

// ---- An installed suspension
// A vehicle that only owns the system of the chassis.
struct SuspensionBench : public ChVehicle {
    SuspensionBench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

struct SuspensionChassis : public ChRigidChassis {
    SuspensionChassis() : ChRigidChassis("chassis", true) {}
    ChCoordsys<> GetLocalDriverCoordsys() const override { return ChCoordsys<>(); }
    double GetBodyMass() const override { return 2000; }
    ChFrame<> GetBodyCOMFrame() const override { return ChFrame<>(); }
    ChMatrix33<> GetBodyInertia() const override { return ChMatrix33<>(1); }
};

// Rows of numbers after a kind letter. The suspension is mounted without steering at (1.3, 0, 0.05) m on a fixed
// chassis with the pose of suspension-queries.sh, with wheel spins 4 and -6 rad/s:
//  T: IsSteerable, IsIndependent, GetTrack [m], GetMass [kg], axle shaft inertia left and right [kg.m2]
//  B, for each body: mass [kg], center xyz [m], inertia tensor about it in world axes xx yy zz xy xz yz [kg.m2],
//     velocity xyz [m/s], angular velocity xyz [rad/s] in the world
//  C, for each cylinder of AddVisualizationAssets(PRIMITIVES): center of its body xyz, end points xyz, radius [m]
//  L, for each ChLinkTSDA: points 1 and 2 xyz, rest length [m], force at assembly [N]
//  D, for each ChLinkDistance: end points 1 and 2 xyz, imposed distance [m]
//  G, for each getter of the class (models-suspension-getters.sh): its C++ name, then the value: a number, a vector, or
//     the force at the seven samples of suspension-getters.sh for a functor ("none" for an empty pointer)
using Rows = std::vector<std::pair<std::string, std::vector<double>>>;
inline Rows installed(ChSuspension& s) {
    Rows rows;
    auto push = [](std::vector<double>& v, const ChVector3d& x) { v.insert(v.end(), {x.x(), x.y(), x.z()}); };
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    SuspensionBench bench(&sys);
    auto chassis = chrono_types::make_shared<SuspensionChassis>();
    const ChQuaternion<> tilt = QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05);
    chassis->Initialize(&bench, ChCoordsys<>(ChVector3d(0.7, -0.4, 0.3), tilt), 0);
    s.Initialize(chassis, nullptr, nullptr, ChVector3d(1.3, 0, 0.05), 4, -6);
    s.InitializeInertiaProperties();
    sys.Update(0.0, UpdateFlags::UPDATE_ALL);
    rows.push_back({"T", {double(s.IsSteerable()), double(s.IsIndependent()), s.GetTrack(), s.GetMass(),
                          s.GetAxle(LEFT)->GetInertia(), s.GetAxle(RIGHT)->GetInertia()}});
    s.AddVisualizationAssets(VisualizationType::PRIMITIVES);
    for (auto& b : sys.GetBodies()) {
        if (b == chassis->GetBody())
            continue;
        const ChMatrix33<> a(b->GetRot());
        const ChMatrix33<> j = a * b->GetInertia() * a.transpose();
        std::vector<double> v{b->GetMass()};
        push(v, b->GetPos());
        v.insert(v.end(), {j(0, 0), j(1, 1), j(2, 2), j(0, 1), j(0, 2), j(1, 2)});
        push(v, b->GetPosDt());
        push(v, b->GetAngVelParent());
        rows.push_back({"B", v});
    }
    for (auto& b : sys.GetBodies()) {
        if (b == chassis->GetBody() || !b->GetVisualModel())
            continue;
        for (const auto& i : b->GetVisualModel()->GetShapeInstances()) {
            auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(i.shape);
            if (!c)
                throw std::runtime_error("a body shape that is not a cylinder");
            const auto frame = b->GetFrameRefToAbs() * i.frame;
            std::vector<double> v;
            push(v, b->GetPos());
            for (double end : {-0.5, 0.5})
                push(v, frame.TransformPointLocalToParent(ChVector3d(0, 0, end * c->GetHeight())));
            v.push_back(c->GetRadius());
            rows.push_back({"C", v});
        }
    }
    for (auto& link : sys.GetLinks()) {
        std::vector<double> v;
        if (auto t = std::dynamic_pointer_cast<ChLinkTSDA>(link)) {
            push(v, t->GetPoint1Abs());
            push(v, t->GetPoint2Abs());
            v.insert(v.end(), {t->GetRestLength(), t->GetForce()});
            rows.push_back({"L", v});
        } else if (auto d = std::dynamic_pointer_cast<ChLinkDistance>(link)) {
            push(v, d->GetEndPoint1Abs());
            push(v, d->GetEndPoint2Abs());
            v.push_back(d->GetImposedDistance());
            rows.push_back({"D", v});
        }
    }
    return rows;
}

// Rows of kind G, called by the code of models-suspension-getters.sh.
struct Getters {
    Rows& rows;
    void add(const std::string& name, std::vector<double> v) { rows.push_back({"G," + name, v}); }
    void get(const std::string& name, double v) { add(name, {v}); }
    void get(const std::string& name, const ChVector3d& v) { add(name, {v.x(), v.y(), v.z()}); }
    void force(const std::string& name, std::shared_ptr<ChLinkTSDA::ForceFunctor> f, double rest) {
        if (!f)
            return add(name + ",none", {});
        ChLinkTSDA link;
        std::vector<double> v;
        const double samples[7][2] = {{-0.05, -0.5}, {0, 0}, {0.05, 0.7}, {0.15, 1.5}, {-0.2, -2}, {0.3, 3}, {0.6, 0.2}};
        for (auto& s : samples)
            v.push_back(f->evaluate(0, rest, rest + s[0], s[1], link));
        add(name, v);
    }
};

// Largest difference relative to max(1, |value|) between two dumps, for a description read back by a C++ template.
inline double difference(const Rows& a, const Rows& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++) {
        if (a[i].first != b[i].first || a[i].second.size() != b[i].second.size())
            return 1e300;
        for (size_t k = 0; k < a[i].second.size(); k++)
            worst = std::max(worst, std::abs(a[i].second[k] - b[i].second[k]) / std::max(1.0, std::abs(b[i].second[k])));
    }
    return worst;
}

inline void write(std::ostream& o, int variant, const Rows& rows) {
    for (auto& r : rows) {
        o << variant << ',' << r.first;
        for (double x : r.second)
            o << ',' << x;
        o << '\n';
    }
}
}  // namespace modelsusp
