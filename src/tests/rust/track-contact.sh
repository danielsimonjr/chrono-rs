#!/usr/bin/env bash
# Usage: bash track-contact.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Writes cpp.csv (full table from the current C++ ChTrackContactManager) and torques.csv (42 corrected sprocket
# resistive torque rows: 24 vehicle rows 5,case,step,Lxyz,Rxyz and 18 rig rows 14,case,step,Sxyz).
# Historical rust/tests/track-contact.csv preserves the pre-#945 body-B sum (e.g. from commit aa38b275b).
# The real ChTrackContactManager on the M113 single-pin vehicle of M113_Vehicle_SinglePin.json, and the real
# ChTrackCollisionManager with a ChTrackCustomContact on tagged bodies.
# The contact manager reads its contacts from a contact container that reports a fixed list of contacts; the contacts
# are drawn from a seeded generator over the monitored bodies and others, with zero and positive distances, zero forces
# and shoe-sprocket pairs. Members that the classes keep private are read with -fno-access-control.
# Headerless cpp.csv, one record per line, the kind first:
#   0, body, position xyz, rotation e0 e1 e2 e3 of the body frame (bodies: chassis, left and right sprocket gears,
#      left and right idler wheels, the left shoes, the right shoes, the first left and right road wheels, a ground).
#   1, left shoe count, right shoe count.
#   2, case, left shoe index, right shoe index, collect flag.
#   3, case, step, flags added by MonitorContacts before the step (may be 0).
#   4, case, step, time, body A, body B, point A xyz, point B xyz, plane X, Y, Z columns, distance, force xyz,
#      torque xyz.
#   5, case, step, flags after Process, InContact of NONE, each of the 11 flags and ALL, sprocket resistive torque
#      left xyz and right xyz, the counts of the 7 lists, 1 if Process wrote a row else 0, the row.
#   6, manager, idler, wheel and ground flags.
#   7, manager, collision, body A, body B, point A xyz, point B xyz, normal xyz, distance, OnNarrowphase result.
#   8, manager, load, body, force xyz, point xyz (after ApplyForces).
#   9, body, part tag, fixed flag, position xyz, rotation e0..e3 (bodies of the collision manager).
#  10, rig case, body, position xyz, rotation e0..e3 (bodies of a ChTrackTestRig: chassis, sprocket gear, idler wheel,
#      the shoes, the first two road wheels, post 0, a ground).
#  11, rig case, side, create track flag, shoe count, monitored shoe index, collect flag.
#  12, rig case, step, flags added before the step.
#  13, rig case, step, then the fields of kind 4 from the time on.
#  14, rig case, step, flags after Process(ChTrackTestRig*), InContact of NONE, the 11 flags and ALL, the sprocket
#      resistive torque of the rig side xyz, the counts of the 7 lists, 1 if Process wrote a row else 0, the row.
#  15, case, step, segment, start xyz, end xyz, color rgb: the segments that renderOtherGraphics of
#      ChTrackedVehicleVisualSystemIrrlicht draws after Process with normals and forces (scale 2e-3) of cases 0 and 1, normals
#      only of case 2 and forces only (scale 1e-3) of case 3. Irrlicht is not needed: sed copies the two functions of the
#      source file into a class whose DrawSegment writes the row.
#  16, case, line, the numbers of a line of the file of WriteContacts, whose last comma is left out, for a manager with the
#      default stream precision.
# The rig cases come last, so the earlier records keep their seeded numbers.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
sed -n '/::renderOtherGraphics()/,/^}/p; /::renderContacts(/,/^}/p' \
    "$root/src/chrono_vehicle/tracked_vehicle/ChTrackedVehicleVisualSystemIrrlicht.cpp" |
    sed 's/ChTrackedVehicleVisualSystemIrrlicht::/Renderer::/' > "$out/render.inc"
cat > "$out/contact.cpp" <<'CPP'
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/ChTrackContactManager.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;
static std::string directory;

// Seeded generator: the same numbers on every platform.
static uint64_t seed = 0x2545F4914F6CDD1DULL;
static double Uniform() {
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    return double(seed >> 11) / 9007199254740992.0;
}
static double Range(double a, double b) { return a + (b - a) * Uniform(); }
static int Pick(int n) { return int(Uniform() * n) % n; }
static ChVector3d Vec(double s) { return ChVector3d(Range(-s, s), Range(-s, s), Range(-s, s)); }
static ChQuaterniond Rot() {
    ChQuaterniond q(Range(-1, 1), Range(-1, 1), Range(-1, 1), Range(-1, 1));
    q.Normalize();
    return q;
}
static void Out(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void Out(const ChQuaterniond& q) { csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

static int case_id, step_id, segment_id;
namespace irrlicht {
namespace tools {
static void DrawSegment(void*, const ChVector3d& a, const ChVector3d& b, const ChColor& c, bool) {
    csv << 15 << ',' << case_id << ',' << step_id << ',' << segment_id++;
    Out(a);
    Out(b);
    csv << ',' << c.R << ',' << c.G << ',' << c.B << '\n';
}
}  // namespace tools
}  // namespace irrlicht

// The members that the copied functions read, with no coordinate frames to draw.
class Renderer {
  public:
    ChTrackedVehicle* m_tvehicle;
    bool m_render_frame_idlers[2] = {false, false}, m_render_frame_shoes[2] = {false, false},
         m_render_frame_sprockets[2] = {false, false};
    double m_axis_idlers[2], m_axis_shoes[2], m_axis_sprockets[2];
    template <class T>
    void RenderFrame(const T&, double) {}
    void renderOtherGraphics();
    void renderContacts(const std::list<ChTrackContactManager::ContactInfo>& lst, const ChColor& col, bool normals,
                        bool forces, double scale_normals, double scale_forces);
};
#include "render.inc"

struct Reported {
    ChVector3d pA, pB;
    ChMatrix33<> plane;
    double distance;
    ChVector3d force, torque;
    ChContactable* a;
    ChContactable* b;
};

// A contact container that reports a fixed list of contacts. ChSystemNSC only accepts an NSC container.
class ListContainer : public ChContactContainerNSC {
  public:
    std::vector<Reported> list;
    virtual void ReportAllContacts(std::shared_ptr<ReportContactCallback> callback) override {
        for (auto& c : list)
            if (!callback->OnReportContact(c.pA, c.pB, c.plane, c.distance, 0.01, c.force, c.torque, c.a, c.b, 0))
                break;
    }
};

// A custom contact with a closed-form force of each kind.
class Custom : public ChTrackCustomContact {
  public:
    bool idler, wheel, ground;
    virtual bool OverridesIdlerContact() const override { return idler; }
    virtual bool OverridesWheelContact() const override { return wheel; }
    virtual bool OverridesGroundContact() const override { return ground; }
    static ChVector3d Force(const ChCollisionInfo& c, double k) {
        return c.vN * (-c.distance * k) + (c.vpB - c.vpA) * 37.0 + ChVector3d(0, 0.5 * k, 0);
    }
    virtual void ComputeIdlerContactForce(const ChCollisionInfo& c, std::shared_ptr<ChBody>, std::shared_ptr<ChBody>,
                                          ChVector3d& f) override { f = Force(c, 1e5); }
    virtual void ComputeWheelContactForce(const ChCollisionInfo& c, std::shared_ptr<ChBody>, std::shared_ptr<ChBody>,
                                          ChVector3d& f) override { f = Force(c, 2e5); }
    virtual void ComputeGroundContactForce(const ChCollisionInfo& c, std::shared_ptr<ChBody>, std::shared_ptr<ChBody>,
                                           ChVector3d& f) override { f = Force(c, 3e5); }
};

static void ContactManager() {
    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"));
    vehicle.Initialize(ChCoordsys<>(ChVector3d(1.5, -0.7, 0.9), QuatFromAngleZ(0.4) * QuatFromAngleX(0.05)));
    auto container = chrono_types::make_shared<ListContainer>();
    vehicle.GetSystem()->SetContactContainer(container);
    auto L = vehicle.GetTrackAssembly(LEFT), R = vehicle.GetTrackAssembly(RIGHT);
    std::vector<ChBody*> bodies = {vehicle.GetChassisBody().get(), L->GetSprocket()->GetGearBody().get(),
                                   R->GetSprocket()->GetGearBody().get(), L->GetIdler()->GetWheelBody().get(),
                                   R->GetIdler()->GetWheelBody().get()};
    for (size_t i = 0; i < L->GetNumTrackShoes(); i++) bodies.push_back(L->GetTrackShoe(i)->GetShoeBody().get());
    for (size_t i = 0; i < R->GetNumTrackShoes(); i++) bodies.push_back(R->GetTrackShoe(i)->GetShoeBody().get());
    bodies.push_back(L->GetRoadWheel(0)->GetBody().get());
    bodies.push_back(R->GetRoadWheel(0)->GetBody().get());
    auto ground = chrono_types::make_shared<ChBody>();
    bodies.push_back(ground.get());
    for (size_t i = 0; i < bodies.size(); i++) {
        csv << 0 << ',' << i;
        Out(bodies[i]->GetPos());
        Out(bodies[i]->GetRot());
        csv << '\n';
    }
    const int nL = (int)L->GetNumTrackShoes(), nR = (int)R->GetNumTrackShoes();
    csv << 1 << ',' << nL << ',' << nR << '\n';
    const int flags[] = {TrackedCollisionFlag::NONE,          TrackedCollisionFlag::CHASSIS,
                         TrackedCollisionFlag::SPROCKET_LEFT, TrackedCollisionFlag::SPROCKET_RIGHT,
                         TrackedCollisionFlag::IDLER_LEFT,    TrackedCollisionFlag::IDLER_RIGHT,
                         TrackedCollisionFlag::WHEELS_LEFT,   TrackedCollisionFlag::WHEELS_RIGHT,
                         TrackedCollisionFlag::SHOES_LEFT,    TrackedCollisionFlag::SHOES_RIGHT,
                         TrackedCollisionFlag::ROLLERS_LEFT,  TrackedCollisionFlag::ROLLERS_RIGHT,
                         TrackedCollisionFlag::ALL};
    // Cases: shoe indices, collection, and the flags added before each of 6 steps.
    struct Case {
        int shoeL, shoeR;
        bool collect;
        std::vector<int> add;
    };
    const std::vector<Case> cases = {
        {3, 5, true, {TrackedCollisionFlag::ALL, 0, 0, 0, 0, 0}},
        {0, nR - 1, true,
         {0, TrackedCollisionFlag::SHOES_LEFT | TrackedCollisionFlag::SPROCKET_RIGHT, 0,
          TrackedCollisionFlag::IDLER_LEFT | TrackedCollisionFlag::WHEELS_RIGHT, 0, TrackedCollisionFlag::CHASSIS}},
        {nL - 1, 2, false, {TrackedCollisionFlag::SPROCKET_LEFT | TrackedCollisionFlag::SHOES_RIGHT, 0, 0, 0, 0, 0}},
        {7, 9, true, {TrackedCollisionFlag::IDLER_RIGHT | TrackedCollisionFlag::SHOES_LEFT, 0, 0, 0, 0, 0}},
    };
    // Bodies that contacts pick from: the monitored parts, the monitored shoes, others.
    for (size_t k = 0; k < cases.size(); k++) {
        const auto& cs = cases[k];
        auto manager = chrono_types::make_shared<ChTrackContactManager>();
        ChTrackContactManager& m = *manager;
        vehicle.m_contact_manager = manager;
        vehicle.SetRenderContactNormals(k != 3);
        if (k != 2)
            vehicle.SetRenderContactForces(true, k == 3 ? 1e-3 : 2e-3);
        // The same manager with the default precision of its file.
        ChTrackContactManager file;
        file.SetTrackShoeIndexLeft(cs.shoeL);
        file.SetTrackShoeIndexRight(cs.shoeR);
        file.SetContactCollection(cs.collect);
        Renderer renderer;
        renderer.m_tvehicle = &vehicle;
        m.SetTrackShoeIndexLeft(cs.shoeL);
        m.SetTrackShoeIndexRight(cs.shoeR);
        m.SetContactCollection(cs.collect);
        m.m_csv.Stream() << std::setprecision(17);
        csv << 2 << ',' << k << ',' << cs.shoeL << ',' << cs.shoeR << ',' << int(cs.collect) << '\n';
        const std::vector<int> pool = {0, 1, 2, 3, 4, 5 + cs.shoeL, 5 + nL + cs.shoeR, 5 + 1, 5 + nL + 3,
                                       5 + nL + nR, 5 + nL + nR + 1, 5 + nL + nR + 2};
        for (int step = 0; step < 6; step++) {
            m.MonitorContacts(cs.add[step]);
            file.MonitorContacts(cs.add[step]);
            csv << 3 << ',' << k << ',' << step << ',' << cs.add[step] << '\n';
            container->list.clear();
            const double time = 0.01 * step + 0.1 * k;
            const int n = step == 4 ? 0 : 6 + Pick(14);
            for (int i = 0; i < n; i++) {
                Reported c;
                int a = pool[Pick((int)pool.size())], b = pool[Pick((int)pool.size())];
                if (Uniform() < 0.25) {  // shoe-sprocket pairs
                    a = Uniform() < 0.5 ? 1 : 2;
                    b = Uniform() < 0.5 ? 5 + cs.shoeL : 5 + nL + cs.shoeR;
                    if (Uniform() < 0.5) std::swap(a, b);
                }
                c.a = bodies[a];
                c.b = bodies[b];
                c.pA = bodies[a]->GetPos() + Vec(0.3);
                c.pB = c.pA + Vec(0.01);
                c.plane = ChMatrix33<>(Rot());
                const double u = Uniform();
                c.distance = u < 0.15 ? 0.0 : (u < 0.3 ? Range(0, 0.002) : -Range(0, 0.01));
                c.force = Uniform() < 0.15 ? VNULL : Vec(500);
                if (Uniform() < 0.1) c.force = ChVector3d(0, 0, Range(-1, 1));
                c.torque = Uniform() < 0.5 ? VNULL : Vec(20);
                container->list.push_back(c);
                csv << 4 << ',' << k << ',' << step << ',' << time << ',' << a << ',' << b;
                Out(c.pA);
                Out(c.pB);
                Out(c.plane.GetAxisX());
                Out(c.plane.GetAxisY());
                Out(c.plane.GetAxisZ());
                csv << ',' << c.distance;
                Out(c.force);
                Out(c.torque);
                csv << '\n';
            }
            vehicle.GetSystem()->SetChTime(time);
            const size_t before = m.m_csv.Stream().str().size();
            m.Process(&vehicle);
            const std::string text = m.m_csv.Stream().str().substr(before);
            csv << 5 << ',' << k << ',' << step << ',' << m.m_flags;
            for (int f : flags) csv << ',' << int(m.InContact(TrackedCollisionFlag::Enum(f)));
            Out(m.GetSprocketResistiveTorque(LEFT));
            Out(m.GetSprocketResistiveTorque(RIGHT));
            csv << ',' << m.m_chassis_contacts.size() << ',' << m.m_sprocket_L_contacts.size() << ','
                << m.m_sprocket_R_contacts.size() << ',' << m.m_idler_L_contacts.size() << ','
                << m.m_idler_R_contacts.size() << ',' << m.m_shoe_L_contacts.size() << ','
                << m.m_shoe_R_contacts.size() << ',' << int(!text.empty());
            if (!text.empty()) csv << ',' << text.substr(0, text.size() - 2);  // drop the trailing ",\n"
            csv << '\n';
            file.Process(&vehicle);
            case_id = int(k);
            step_id = step;
            segment_id = 0;
            renderer.renderOtherGraphics();
        }
        const std::string path = directory + "/contacts_" + std::to_string(k) + ".txt";
        file.WriteContacts(path);
        std::ifstream in(path);
        std::string line;
        for (int n = 0; std::getline(in, line); n++)
            csv << 16 << ',' << k << ',' << n << ',' << line.substr(0, line.size() - 1) << '\n';
    }
}

static void CollisionManager() {
    ChSystemNSC sys;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    const uint16_t tags[] = {VehiclePartTag::SHOE,    VehiclePartTag::SHOE,  VehiclePartTag::IDLER,
                             VehiclePartTag::TRACK_WHEEL, VehiclePartTag::CHASSIS, VehiclePartTag::SPROCKET,
                             VehiclePartTag::SHOE,    0};
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (int i = 0; i < 8; i++) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetTag(VehicleObjTag::Generate(1, tags[i]));
        b->SetPos(Vec(2));
        b->SetRot(i == 2 ? QUNIT : Rot());
        b->SetFixed(i == 7);
        b->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(mat, 0.1));
        b->EnableCollision(true);
        sys.AddBody(b);
        bodies.push_back(b);
        csv << 9 << ',' << i << ',' << tags[i] << ',' << int(i == 7);
        Out(b->GetPos());
        Out(b->GetRot());
        csv << '\n';
    }
    const bool kinds[][3] = {{true, false, false}, {false, true, true}, {true, true, true}, {false, false, true}};
    for (int k = 0; k < 4; k++) {
        ChTrackCollisionManager manager(nullptr);
        manager.m_idler_shoe = kinds[k][0];
        manager.m_wheel_shoe = kinds[k][1];
        manager.m_ground_shoe = kinds[k][2];
        csv << 6 << ',' << k << ',' << kinds[k][0] << ',' << kinds[k][1] << ',' << kinds[k][2] << '\n';
        auto custom = chrono_types::make_shared<Custom>();
        custom->idler = kinds[k][0];
        custom->wheel = kinds[k][1];
        custom->ground = kinds[k][2];
        custom->m_collision_manager = &manager;
        for (int round = 0; round < 2; round++) {
            manager.Reset();
            for (int i = 0; i < 40; i++) {
                int a = Pick(8), b = Pick(8);
                if (a == b) b = (b + 1) % 8;
                ChCollisionInfo c;
                c.modelA = bodies[a]->GetCollisionModel().get();
                c.modelB = bodies[b]->GetCollisionModel().get();
                c.vpA = bodies[a]->GetPos() + Vec(0.1);
                c.vpB = c.vpA + Vec(0.01);
                // Some normals near the lateral threshold of the other body.
                ChVector3d n = Vec(1);
                if (Uniform() < 0.4) {
                    const double y = Uniform() < 0.5 ? Range(0.75, 0.85) : Range(0.95, 1.0);
                    const double s = std::sqrt(1 - y * y), t = Range(0, 6.283185307179586);
                    ChVector3d local(s * std::cos(t), (Uniform() < 0.5 ? -y : y), s * std::sin(t));
                    n = bodies[Uniform() < 0.5 ? a : b]->TransformDirectionLocalToParent(local);
                }
                c.vN = n.GetNormalized();
                c.distance = -Range(0, 0.01);
                const bool keep = manager.OnNarrowphase(c);
                csv << 7 << ',' << k << ',' << (40 * round + i) << ',' << a << ',' << b;
                Out(c.vpA);
                Out(c.vpB);
                Out(c.vN);
                csv << ',' << c.distance << ',' << int(keep) << '\n';
            }
            custom->ApplyForces();
            int index = 0;
            for (auto& load : custom->GetLoadList()) {
                auto f = std::dynamic_pointer_cast<ChLoadBodyForce>(load);
                auto body = std::dynamic_pointer_cast<ChBody>(f->loadable);
                int id = 0;
                while (bodies[id] != body) id++;
                csv << 8 << ',' << k << ',' << (round * 1000 + index++) << ',' << id;
                Out(f->m_force);
                Out(f->m_point);
                csv << '\n';
            }
        }
    }
}

// Process(ChTrackTestRig*) on real rigs: a left rig with its track and a right rig without one. The rig clears the
// chassis flag and the flags of the other side; the other side has no sprocket, so its torque is not read.
static void RigManager() {
    struct RigCase {
        std::string file;
        bool track;
        int shoe;
        bool collect;
        std::vector<int> add;
    };
    const std::vector<RigCase> cases = {
        {"M113/track_assembly/M113_TrackAssemblySinglePin_Left.json", true, 4, true,
         {TrackedCollisionFlag::ALL, 0, 0, 0, 0, 0}},
        {"M113/track_assembly/M113_TrackAssemblySinglePin_Right.json", false, 0, true,
         {TrackedCollisionFlag::CHASSIS, TrackedCollisionFlag::SPROCKET_LEFT | TrackedCollisionFlag::IDLER_LEFT,
          TrackedCollisionFlag::SPROCKET_RIGHT | TrackedCollisionFlag::WHEELS_RIGHT, 0,
          TrackedCollisionFlag::IDLER_RIGHT | TrackedCollisionFlag::ROLLERS_RIGHT, 0}},
        {"M113/track_assembly/M113_TrackAssemblyDoublePin_Right.json", true, 7, false,
         {TrackedCollisionFlag::SHOES_RIGHT | TrackedCollisionFlag::SPROCKET_RIGHT | TrackedCollisionFlag::SHOES_LEFT, 0,
          0, TrackedCollisionFlag::IDLER_RIGHT, 0, 0}},
    };
    const int flags[] = {TrackedCollisionFlag::NONE,          TrackedCollisionFlag::CHASSIS,
                         TrackedCollisionFlag::SPROCKET_LEFT, TrackedCollisionFlag::SPROCKET_RIGHT,
                         TrackedCollisionFlag::IDLER_LEFT,    TrackedCollisionFlag::IDLER_RIGHT,
                         TrackedCollisionFlag::WHEELS_LEFT,   TrackedCollisionFlag::WHEELS_RIGHT,
                         TrackedCollisionFlag::SHOES_LEFT,    TrackedCollisionFlag::SHOES_RIGHT,
                         TrackedCollisionFlag::ROLLERS_LEFT,  TrackedCollisionFlag::ROLLERS_RIGHT,
                         TrackedCollisionFlag::ALL};
    for (size_t k = 0; k < cases.size(); k++) {
        const auto& cs = cases[k];
        ChTrackTestRig rig(GetVehicleDataFile(cs.file), cs.track, ChContactMethod::NSC);
        auto container = chrono_types::make_shared<ListContainer>();
        rig.GetSystem()->SetContactContainer(container);
        auto T = rig.GetTrackAssembly();
        const int side = T->GetVehicleSide() == LEFT ? 0 : 1;
        std::vector<ChBody*> bodies = {rig.GetChassisBody().get(), T->GetSprocket()->GetGearBody().get(),
                                       T->GetIdler()->GetIdlerWheel()->GetBody().get()};
        int shoes = 0;
        for (size_t i = 0; i < T->GetNumTrackShoes(); i++) {
            if (!T->GetTrackShoe(i)->GetShoeBody())
                break;
            bodies.push_back(T->GetTrackShoe(i)->GetShoeBody().get());
            shoes++;
        }
        bodies.push_back(T->GetRoadWheel(0)->GetBody().get());
        bodies.push_back(T->GetRoadWheel(1)->GetBody().get());
        bodies.push_back(rig.m_post[0].get());
        auto ground = chrono_types::make_shared<ChBody>();
        bodies.push_back(ground.get());
        for (size_t i = 0; i < bodies.size(); i++) {
            csv << 10 << ',' << k << ',' << i;
            Out(bodies[i]->GetPos());
            Out(bodies[i]->GetRot());
            csv << '\n';
        }
        ChTrackContactManager m;
        if (side == 0)
            m.SetTrackShoeIndexLeft(cs.shoe);
        else
            m.SetTrackShoeIndexRight(cs.shoe);
        m.SetContactCollection(cs.collect);
        m.m_csv.Stream() << std::setprecision(17);
        csv << 11 << ',' << k << ',' << side << ',' << int(cs.track) << ',' << shoes << ',' << cs.shoe << ','
            << int(cs.collect) << '\n';
        // The chassis, the sprocket, the idler, the monitored shoe and another shoe (if any), the road wheels, the
        // post and the ground.
        std::vector<int> pool = {0, 1, 2};
        if (shoes > 0) {
            pool.push_back(3 + cs.shoe % shoes);
            pool.push_back(3 + (cs.shoe + 1) % shoes);
        }
        for (int i = 0; i < 4; i++)
            pool.push_back(3 + shoes + i);
        for (int step = 0; step < 6; step++) {
            m.MonitorContacts(cs.add[step]);
            csv << 12 << ',' << k << ',' << step << ',' << cs.add[step] << '\n';
            container->list.clear();
            const double time = 0.01 * step + 0.1 * k;
            const int n = step == 3 ? 0 : 6 + Pick(14);
            for (int i = 0; i < n; i++) {
                Reported c;
                int a = pool[Pick((int)pool.size())], b = pool[Pick((int)pool.size())];
                if (shoes > 0 && Uniform() < 0.25) {  // shoe-sprocket pairs
                    a = 1;
                    b = 3 + cs.shoe % shoes;
                    if (Uniform() < 0.5)
                        std::swap(a, b);
                }
                c.a = bodies[a];
                c.b = bodies[b];
                c.pA = bodies[a]->GetPos() + Vec(0.3);
                c.pB = c.pA + Vec(0.01);
                c.plane = ChMatrix33<>(Rot());
                const double u = Uniform();
                c.distance = u < 0.15 ? 0.0 : (u < 0.3 ? Range(0, 0.002) : -Range(0, 0.01));
                c.force = Uniform() < 0.15 ? VNULL : Vec(500);
                c.torque = Uniform() < 0.5 ? VNULL : Vec(20);
                container->list.push_back(c);
                csv << 13 << ',' << k << ',' << step << ',' << time << ',' << a << ',' << b;
                Out(c.pA);
                Out(c.pB);
                Out(c.plane.GetAxisX());
                Out(c.plane.GetAxisY());
                Out(c.plane.GetAxisZ());
                csv << ',' << c.distance;
                Out(c.force);
                Out(c.torque);
                csv << '\n';
            }
            rig.GetSystem()->SetChTime(time);
            const size_t before = m.m_csv.Stream().str().size();
            m.Process(&rig);
            const std::string text = m.m_csv.Stream().str().substr(before);
            csv << 14 << ',' << k << ',' << step << ',' << m.m_flags;
            for (int f : flags) csv << ',' << int(m.InContact(TrackedCollisionFlag::Enum(f)));
            Out(m.GetSprocketResistiveTorque(side == 0 ? LEFT : RIGHT));
            csv << ',' << m.m_chassis_contacts.size() << ',' << m.m_sprocket_L_contacts.size() << ','
                << m.m_sprocket_R_contacts.size() << ',' << m.m_idler_L_contacts.size() << ','
                << m.m_idler_R_contacts.size() << ',' << m.m_shoe_L_contacts.size() << ','
                << m.m_shoe_R_contacts.size() << ',' << int(!text.empty());
            if (!text.empty()) csv << ',' << text.substr(0, text.size() - 2);  // drop the trailing ",\n"
            csv << '\n';
        }
    }
}

int main(int argc, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    directory = argv[3];
    ContactManager();
    CollisionManager();
    RigManager();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -fno-access-control -I"$root/src" -I"$here" -I"$build" -I"$out" \
    -I"$root/src/chrono/collision/bullet" -isystem "$eigen" "$out/contact.cpp" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/contact"
"$out/contact" "$out/cpp.csv" "$repo/data" "$out" > "$out/log.txt"
awk -F, '$1==5 { print $1","$2","$3","$18","$19","$20","$21","$22","$23 } $1==14 { print $1","$2","$3","$18","$19","$20 }' \
    "$out/cpp.csv" > "$out/torques.csv"
