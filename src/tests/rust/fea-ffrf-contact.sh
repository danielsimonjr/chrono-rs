#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-contact.sh BUILD OUT (shared Chrono_core)
# ChFfrfBody with ChFfrfBody::AddContactNodeCloud in a ChSystemSMC with ChCollisionSystemBullet, ChSolverSparseLU and
# EULER_IMPLICIT_LINEARIZED (1 ms steps, gravity (0.3, -0.2, -9.81)), for the two reduced models of
# rust/tests/fea-ffrf-body-xyz.json (three xyz nodes) and fea-ffrf-body-rot.json (two xyzrot nodes), each with the law
#   0 ChDefaultContactForceTorqueSMC (Hertz, material properties), 1 ChContactForcePhysicalSMC Hooke, 2 the same Hertz
#   (material properties off).
# Two bodies carry a box: 0 a fixed floor, tilted by 0.05 rad about Y, 1 a free box that falls on the body with a spin.
# The envelope is 0.02 m and the margin 0.005 m. Two surfaces: radius 0.04 on every node, 0.06 on node 0.
# Headerless OUT/fea-ffrf-contact.csv, 17 significant digits, rows model,law,code,values:
#   0 the floor and the free box: lengths, mass, position, rotation, for each; then friction, restitution, E, nu, kn, gn, kt,
#     gt of the material of the boxes, of surface 0 and of surface 1
#   1 k, time, x, v, the six reactions of the FFRF body, then position, rotation, velocity and local angular velocity of the
#     free box, after step k = 0..60 (0 is after Initialize)
#   2 k, contacts, the contact force on the floor and the contact force and torque on the free box, of step k
#   3 k, surface, node, box, the point on the surface and on the box, the normal from the surface to the box, distance,
#     effective radius, force on the box, for each contact of step k, by box, surface and node
#   4 k, GetTotalAABB (min, max), then GetCollisionModelFrame (position, rotation) of each node of both surfaces, every
#     tenth step
#   5 the entries of SaveInternalState after step 40, 6 the angular velocity and acceleration (local) of every xyzrot node
#     after LoadInternalState in a body whose rates were set to zero
#   7 GetTotalAABB before the first AddContactNodeCloud, after the first and after the second
# OUT/fea-ffrf-contact.txt: "label<TAB>what()" of each refused AddContactNodeCloud and LoadInternalState.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
models=$(realpath "$(dirname "$0")/../../../rust/tests")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-contact.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/contact.cpp" <<'CPP'
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/input_output/ChCheckpointBlock.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;
using namespace chrono::fea;
typedef std::vector<double> Row;

static void Print(int m, int law, int code, const Row& v) {
    std::printf("%d,%d,%d", m, law, code);
    for (double x : v)
        std::printf(",%.17g", x);
    std::printf("\n");
}
static void Put(Row& r, const ChVector3d& v) {
    r.insert(r.end(), {v.x(), v.y(), v.z()});
}
static void Put(Row& r, const ChQuaternion<>& q) {
    r.insert(r.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
}

struct Coefficients {
    float friction, restitution, young, poisson, kn, gn, kt, gt;
};
static std::shared_ptr<ChContactMaterialSMC> Material(const Coefficients& c) {
    auto m = chrono_types::make_shared<ChContactMaterialSMC>();
    m->SetFriction(c.friction);
    m->SetRestitution(c.restitution);
    m->SetYoungModulus(c.young);
    m->SetPoissonRatio(c.poisson);
    m->SetKn(c.kn);
    m->SetGn(c.gn);
    m->SetKt(c.kt);
    m->SetGt(c.gt);
    return m;
}

// The nodes of the surfaces, in the order of the boundary nodes given to AddContactNodeCloud.
struct Contactables {
    std::vector<std::vector<ChContactable*>> surfaces;
    std::vector<std::vector<int>> nodes;
    void Add(ChContactSurfaceNodeCloud& cloud, const std::vector<int>& ids) {
        std::vector<ChContactable*> list;
        for (auto& n : cloud.GetNodes())
            list.push_back(n.get());
        for (auto& n : cloud.GetNodesRot())
            list.push_back(n.get());
        surfaces.push_back(list);
        nodes.push_back(ids);
    }
};

class Report : public ChContactContainer::ReportContactCallback {
  public:
    const Contactables& all;
    std::vector<ChContactable*> boxes;
    std::vector<Row> rows;
    Report(const Contactables& c, std::vector<ChContactable*> b) : all(c), boxes(b) {}
    bool OnReportContact(const ChVector3d& pA,
                         const ChVector3d& pB,
                         const ChMatrix33<>& plane,
                         double distance,
                         double radius,
                         const ChVector3d& force,
                         const ChVector3d&,
                         ChContactable* a,
                         ChContactable* b,
                         int) override {
        const bool box_first = std::find(boxes.begin(), boxes.end(), a) != boxes.end();
        const int box = int(std::find(boxes.begin(), boxes.end(), box_first ? a : b) - boxes.begin());
        Row r;
        for (size_t s = 0; s < all.surfaces.size(); ++s)
            for (size_t i = 0; i < all.surfaces[s].size(); ++i)
                if (all.surfaces[s][i] == (box_first ? b : a))
                    r = {double(s), double(all.nodes[s][i]), double(box)};
        if (r.empty())
            return true;  // the two boxes
        const double sign = box_first ? -1 : 1;
        Put(r, box_first ? pB : pA);
        Put(r, box_first ? pA : pB);
        Put(r, plane.GetAxisX() * sign);
        r.push_back(distance);
        r.push_back(radius);
        Put(r, (plane * force) * sign);
        rows.push_back(r);
        return true;
    }
};

int main() {
    std::ofstream txt(OUT_TXT);
    for (int m = 0; m < 2; ++m) {
        const auto model = ChFfrfReductionResult::ReadFile(std::string(MODELS) + (m ? "/fea-ffrf-body-rot.json" : "/fea-ffrf-body-xyz.json")).model;
        const bool rot = m == 1;
        for (int law = 0; law < 3; ++law) {
            ChSystemSMC sys;  // Its constructor sets the envelope 0 and the margin 0.01.
            ChCollisionModel::SetDefaultSuggestedEnvelope(0.02);
            ChCollisionModel::SetDefaultSuggestedMargin(0.005);
            sys.SetNumThreads(1);
            sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            sys.SetGravitationalAcceleration(ChVector3d(0.3, -0.2, -9.81));
            sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
            sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
            sys.SetMaxPenetrationRecoverySpeed(0.6);
            if (law > 0) {
                sys.UseMaterialProperties(false);
                sys.SetContactForceTorqueAlgorithm(std::make_unique<ChContactForcePhysicalSMC>(law == 1 ? ChContactForcePhysicalSMC::Law::Hooke : ChContactForcePhysicalSMC::Law::Hertz));
            }
            const float k = rot ? 3000.f : 30.f, e = rot ? 1e5f : 2e4f;
            const float s = law == 2 ? 10.f : 1.f;
            const Coefficients c[3] = {{0.4f, 0.5f, e, 0.3f, k * s, k * s / 500, k * s / 2, k * s / 1000},
                                       {0.3f, 0.4f, e / 2, 0.25f, k * s, k * s / 800, k * s / 3, k * s / 900},
                                       {0.5f, 0.2f, 2 * e, 0.35f, 2 * k * s, k * s / 300, k * s / 4, k * s / 700}};
            auto shared = Material(c[0]);
            const ChVector3d lengths[2] = {{6, 6, 0.2}, {0.3, 0.4, 0.2}};
            const double mass[2] = {50, rot ? 0.5 : 0.01};
            std::shared_ptr<ChBody> box[2];
            for (int b = 0; b < 2; ++b) {
                box[b] = chrono_types::make_shared<ChBody>();
                box[b]->SetMass(mass[b]);
                box[b]->SetInertiaXX(ChVector3d(0.02, 0.013, 0.025) * mass[b]);
                box[b]->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(shared, lengths[b]));
                box[b]->EnableCollision(true);
                sys.AddBody(box[b]);
            }
            box[0]->SetFixed(true);
            box[0]->SetPos(ChVector3d(0, 0, -0.1));
            box[0]->SetRot(QuatFromAngleY(0.05));
            auto body = chrono_types::make_shared<ChFfrfBody>(model);
            auto aabb = [&]() {
                const ChAABB a = body->GetTotalAABB();
                Row r;
                Put(r, a.min);
                Put(r, a.max);
                return r;
            };
            const int count = int(rot ? body->GetBoundaryNodesXYZrot().size() : body->GetBoundaryNodesXYZ().size());
            std::vector<int> ids;
            for (int i = 0; i < count; ++i)
                ids.push_back(i);
            Contactables surfaces;
            Row boxes = aabb();
            surfaces.Add(*body->AddContactNodeCloud(Material(c[1]), 0.04), ids);
            for (double x : aabb())
                boxes.push_back(x);
            surfaces.Add(*body->AddContactNodeCloud(Material(c[2]), 0.06, {0}), {0});
            for (double x : aabb())
                boxes.push_back(x);
            sys.Add(body);
            // The lowest node starts above the floor, and the free box above the highest node.
            const ChQuaternion<> turn = QuatFromAngleX(0.1) * QuatFromAngleY(0.02);
            auto place = [&](double z) {
                body->Initialize(ChFrame<>(ChVector3d(0.1, -0.2, z), turn), ChVector3d(0.4, -0.1, -0.6), ChVector3d(0.2, 0.3, -0.1));
            };
            place(0);
            double gap = 1e9;
            const ChVector3d normal = box[0]->GetRot().GetAxisZ();
            auto position = [&](int i) { return rot ? body->GetBoundaryNodesXYZrot()[i]->GetPos() : body->GetBoundaryNodesXYZ()[i]->GetPos(); };
            for (int i = 0; i < count; ++i)
                gap = std::min(gap, (position(i) - box[0]->GetPos()).Dot(normal) - 0.1 - (i == 0 ? 0.06 : 0.04));
            place(0.004 - gap / normal.z());
            int highest = 0;
            for (int i = 0; i < count; ++i)
                if (position(i).z() > position(highest).z())
                    highest = i;
            box[1]->SetPos(position(highest) + ChVector3d(0.03, -0.02, 0.1 + (highest == 0 ? 0.06 : 0.04) + 0.012));
            box[1]->SetRot(QuatFromAngleX(0.03) * QuatFromAngleY(-0.04));
            box[1]->SetPosDt(ChVector3d(-0.2, 0.1, -1.1));
            box[1]->SetAngVelLocal(ChVector3d(0.5, -0.4, 0.8));

            Row scene;
            for (int b = 0; b < 2; ++b) {
                Put(scene, lengths[b]);
                scene.push_back(mass[b]);
                Put(scene, box[b]->GetPos());
                Put(scene, box[b]->GetRot());
            }
            for (auto& x : c)
                scene.insert(scene.end(), {x.friction, x.restitution, x.young, x.poisson, x.kn, x.gn, x.kt, x.gt});
            Print(m, law, 0, scene);
            Print(m, law, 7, boxes);

            Report report(surfaces, {box[0].get(), box[1].get()});
            for (int step = 0; step <= 60; ++step) {
                if (step > 0) {
                    sys.DoStepDynamics(1e-3);
                    report.rows.clear();
                    sys.GetContactContainer()->ReportAllContacts(std::shared_ptr<Report>(&report, [](Report*) {}));
                    std::stable_sort(report.rows.begin(), report.rows.end(), [](const Row& a, const Row& b) {
                        return std::vector<double>{a[2], a[0], a[1]} < std::vector<double>{b[2], b[0], b[1]};
                    });
                    Row totals = {double(step), double(report.rows.size())};
                    Put(totals, box[0]->GetContactForce());
                    Put(totals, box[1]->GetContactForce());
                    Put(totals, box[1]->GetContactTorque());
                    Print(m, law, 2, totals);
                    for (auto r : report.rows) {
                        r.insert(r.begin(), step);
                        Print(m, law, 3, r);
                    }
                }
                ChState x(sys.GetNumCoordsPosLevel(), &sys);
                ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys);
                ChVectorDynamic<> l(sys.GetNumConstraints());
                double t;
                sys.StateGather(x, v, t);
                sys.StateGatherReactions(l);
                Row row = {double(step), t};
                for (unsigned i = 0; i < body->GetNumCoordsPosLevel(); ++i)
                    row.push_back(x[body->GetOffset_x() + i]);
                for (unsigned i = 0; i < body->GetNumCoordsVelLevel(); ++i)
                    row.push_back(v[body->GetOffset_w() + i]);
                for (int i = 0; i < 6; ++i)
                    row.push_back(l[i]);
                Put(row, box[1]->GetPos());
                Put(row, box[1]->GetRot());
                Put(row, box[1]->GetPosDt());
                Put(row, box[1]->GetAngVelLocal());
                Print(m, law, 1, row);
                if (step % 10 == 0) {
                    Row frames = aabb();
                    frames.insert(frames.begin(), step);
                    body->SyncCollisionModels();
                    for (auto& surface : surfaces.surfaces)
                        for (auto* node : surface) {
                            const auto f = node->GetCollisionModelFrame();
                            Put(frames, f.GetPos());
                            Put(frames, f.GetRot());
                        }
                    Print(m, law, 4, frames);
                }
                if (step == 40) {
                    ChCheckpointWriter writer;
                    body->SaveInternalState(writer);
                    Row entries;
                    for (const auto& e : writer.GetEntries())
                        entries.push_back(e.value);
                    Print(m, law, 5, entries);
                    ChStateDelta a(sys.GetNumCoordsVelLevel(), &sys);
                    sys.StateGatherAcceleration(a);
                    Row full;
                    for (unsigned i = 0; i < body->GetNumCoordsVelLevel(); ++i)
                        full.push_back(a[body->GetOffset_w() + i]);
                    Print(m, law, 8, full);
                    Row rates;
                    std::vector<std::pair<ChVector3d, ChVector3d>> kept;
                    for (auto& n : body->GetBoundaryNodesXYZrot()) {
                        kept.push_back({n->GetAngVelLocal(), n->GetAngAccLocal()});
                        n->SetAngVelLocal(VNULL);
                        n->SetAngAccLocal(VNULL);
                    }
                    ChCheckpointReader reader(writer.GetEntries());
                    body->LoadInternalState(reader);
                    for (auto& n : body->GetBoundaryNodesXYZrot()) {
                        Put(rates, n->GetAngVelLocal());
                        Put(rates, n->GetAngAccLocal());
                    }
                    Print(m, law, 6, rates);
                    for (size_t i = 0; i < kept.size(); ++i) {
                        body->GetBoundaryNodesXYZrot()[i]->SetAngVelLocal(kept[i].first);
                        body->GetBoundaryNodesXYZrot()[i]->SetAngAccLocal(kept[i].second);
                    }
                }
            }
            if (law == 0) {
                auto reject = [&](const std::string& label, const std::function<void()>& f) {
                    try {
                        f();
                        txt << m << ' ' << label << "\tok\n";
                    } catch (const std::exception& e) {
                        txt << m << ' ' << label << '\t' << e.what() << '\n';
                    }
                };
                reject("zero", [&] { body->AddContactNodeCloud(shared, 0); });
                reject("nan", [&] { body->AddContactNodeCloud(shared, NAN); });
                reject("range", [&] { body->AddContactNodeCloud(shared, 0.01, {100}); });
                reject("repeated", [&] { body->AddContactNodeCloud(shared, 0.01, {1, 0, 1}); });
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O2 -DOUT_TXT="\"$out/fea-ffrf-contact.txt\"" -DMODELS="\"$models\"" -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/contact.cpp" \
    -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/contact"
"$tmp/contact" > "$out/fea-ffrf-contact.csv"
