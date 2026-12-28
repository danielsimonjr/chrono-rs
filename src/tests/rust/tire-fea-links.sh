#!/usr/bin/env bash
# Usage: bash tire-fea-links.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChFEATire::Initialize of the small tires 0 to 4 of tire-fea.sh on a real ChWheel, right side, offset 0.1 m, whose
# spindle has the wheel frame of tire-fea.sh. OUT/links.csv, headerless, 17 significant digits; tire, record, index,
# values:
#   0 the switches after construction (IsPressureEnabled, IsContactEnabled, IsRimConnectionEnabled), GetPressure after
#     Initialize, GetTireMass, GetTireInertia; the contact material: friction, restitution, Young modulus, Poisson
#     ratio, Kn, Gn, Kt, Gt; the number of nodes and the radius of the default node cloud
#   1 triangle of GetSurfaceMesh with the default node cloud: node indices
#   2 triangle of the contact surface after SetContactSurfaceType(TRIANGLE_MESH, 0.004): node indices
#   3 rim connection: node, link position and rotation e0..e3 on the spindle, then for ANCF tires the rotation of the
#     slope link
#   4 GetConstraintViolation of the links after the motion of tire-fea.sh (Perturb): 3 and 2 values for ANCF, 6 for
#     Reissner tires
#   5 ReportTireForce with the reactions (10 + k, -5 k, 3) N (and (0.1 k, 0.2, -0.3 k) N m) set on link k: point,
#     force and moment
#   6 those reactions on the wheel in link axes (GetReactionOnBody of the two ANCF links, GetReaction2): force, moment
# OUT/mounts.csv repeats the anchor and reaction rows 3 and 5 after #406 and records
# each node's position, velocity and slope derivative or local angular velocity.
# Codes 7/8/9 are signed offsets +0.1/-0.1/0 m. Record 10 gives mass, tire-local
# center and row-major centroidal inertia for +0.1 m. Moments in record 5 are
# taken about the reported wheel center. The original spindle-centered links.csv
# before #406 is pinned to commit 47d2a9b0d1 in rust/tests/tire-fea-links.csv.
set -euo pipefail
build=$(realpath "${1:?Provide shared Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-fea-links.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The wheel frame, the motion and the node index are those of tire-fea.sh.
sed -n "/^static ChFrameMoving<> Wheel() {/,/^static void NodeRow/p" "$here/tire-fea.sh" | sed '$d; s/ Wheel() {/ WheelFrame() {/' > "$tmp/shared.h"
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChLinkNodeSlopeFrame.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChNodeFEAxyzDD.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ANCFTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ANCFToroidalTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ReissnerTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ReissnerToroidalTire.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vehicle;
#include "shared.h"

static void put(double v) {
    std::printf(",%.17g", v);
}
static void put(const ChVector3d& v) {
    put(v.x()), put(v.y()), put(v.z());
}
static void put(const ChQuaternion<>& q) {
    put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3());
}

static std::string vehicle_data;

static std::shared_ptr<ChFEATire> make(int id) {
    auto load = [&](const char* file) {
        std::ifstream f(vehicle_data + "hmmwv/tire/" + file);
        rapidjson::IStreamWrapper w(f);
        rapidjson::Document d;
        d.ParseStream<rapidjson::kParseCommentsFlag>(w);
        return d;
    };
    if (id == 0) {
        auto d = load("HMMWV_ANCF4Tire.json");
        d["Number Elements Circumference"].SetInt(6);
        return chrono_types::make_shared<ANCFTire>(d);
    }
    if (id == 1) {
        auto d = load("HMMWV_ANCF8Tire.json");
        d["Number Elements Circumference"].SetInt(4);
        d["Tread Section"]["Number Elements"].SetInt(2);
        d["Sidewall Section"]["Number Elements"].SetInt(1);
        return chrono_types::make_shared<ANCFTire>(d);
    }
    if (id == 3) {
        auto d = load("HMMWV_ReissnerTire.json");
        d["Number Elements Circumference"].SetInt(6);
        d["Tread Section"]["Number Elements"].SetInt(2);
        d["Number Lugs Copies"].SetInt(2);
        return chrono_types::make_shared<ReissnerTire>(d);
    }
    auto toroidal = [](auto tire) {
        tire->SetRimRadius(0.3);
        tire->SetHeight(0.15);
        tire->SetThickness(0.012);
        tire->SetDivCircumference(6);
        tire->SetDivWidth(4);
        return tire;
    };
    if (id == 2)
        return toroidal(chrono_types::make_shared<ANCFToroidalTire>("toroidal"));
    return toroidal(chrono_types::make_shared<ReissnerToroidalTire>("toroidal"));
}

struct Mount {
    ChSystemSMC sys;
    std::shared_ptr<ChSpindle> spindle = chrono_types::make_shared<ChSpindle>();
    std::shared_ptr<ChWheel> wheel;
    Mount(std::shared_ptr<ChFEATire> tire, double offset = -0.1) {
        auto f = WheelFrame();
        spindle->SetPos(f.GetPos());
        spindle->SetRot(f.GetRot());
        spindle->SetPosDt(f.GetPosDt());
        spindle->SetAngVelParent(f.GetAngVelParent());
        sys.AddBody(spindle);
        wheel = chrono_types::make_shared<vehicle::Wheel>(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
        wheel->Initialize(nullptr, spindle, RIGHT, offset);
        tire->Initialize(wheel);
    }
};

static void rates(int id, int record, const ChFEATire& tire) {
    unsigned int i = 0;
    for (const auto& node : tire.GetMesh()->GetNodes()) {
        std::printf("%d,%d,%u", id, record, i++);
        if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node)) {
            put(n->GetPos());
            put(n->GetPosDt());
            put(n->GetAngVelLocal());
        } else {
            auto xyz = std::dynamic_pointer_cast<ChNodeFEAxyz>(node);
            auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(node);
            put(xyz->GetPos());
            put(xyz->GetPosDt());
            put(d ? d->GetSlope1Dt() : VNULL);
        }
        std::printf("\n");
    }
}

static void faces(int id, int record, ChFEATire& tire, ChContactSurfaceMesh& surface) {
    size_t i = 0;
    auto row = [&](const ChNodeFEAbase* a, const ChNodeFEAbase* b, const ChNodeFEAbase* c) {
        std::printf("%d,%d,%zu,%d,%d,%d", id, record, i++, Index(tire.m_mesh, a), Index(tire.m_mesh, b), Index(tire.m_mesh, c));
        std::printf("\n");
    };
    for (auto& f : surface.GetTrianglesXYZ())
        row(f->GetNode(0).get(), f->GetNode(1).get(), f->GetNode(2).get());
    for (auto& f : surface.GetTrianglesXYZRot())
        row(f->GetNode(0).get(), f->GetNode(1).get(), f->GetNode(2).get());
}

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IOLBF, 1 << 16);
    vehicle_data = std::string(argv[1]) + "/data/vehicle/";
    SetVehicleDataPath(vehicle_data);
    for (int id = 0; id < 5; id++) {
        auto tire = make(id);
        const bool flags[] = {tire->IsPressureEnabled(), tire->IsContactEnabled(), tire->IsRimConnectionEnabled()};
        Mount m(tire);
        rates(id, 7, *tire);
        std::printf("%d,10,0", id);
        put(tire->GetMass());
        put(tire->GetCOMFrame().GetPos());
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                put(tire->GetInertia()(i, j));
        std::printf("\n");
        for (int record : {8, 9}) {
            auto other = make(id);
            Mount other_mount(other, record == 8 ? 0.1 : 0.);
            rates(id, record, *other);
        }
        auto mat = tire->GetContactMaterial();
        auto cloud = std::dynamic_pointer_cast<ChContactSurfaceNodeCloud>(tire->GetContactSurface());
        std::printf("%d,0,0", id);
        for (bool f : flags)
            put(f);
        put(tire->GetPressure());
        put(tire->GetTireMass());
        put(tire->GetTireInertia());
        for (double v : {(double)mat->GetSlidingFriction(), (double)mat->GetRestitution(), (double)mat->GetYoungModulus(),
                         (double)mat->GetPoissonRatio(), (double)mat->GetKn(), (double)mat->GetGn(), (double)mat->GetKt(),
                         (double)mat->GetGt()})
            put(v);
        const auto& points = cloud->GetNodes();
        const auto& frames = cloud->GetNodesRot();
        put((double)(points.size() + frames.size()));
        put(tire->m_contact_surface_dim);
        std::printf("\n");
        faces(id, 1, *tire, *tire->GetSurfaceMesh());
        {
            auto other = make(id);
            other->SetContactSurfaceType(ChTire::ContactSurfaceType::TRIANGLE_MESH, 0.004);
            Mount n(other);
            faces(id, 2, *other, *std::dynamic_pointer_cast<ChContactSurfaceMesh>(other->GetContactSurface()));
        }
        auto rim = tire->GetConnectedNodes();
        const bool ancf = !tire->m_connections.empty();
        for (size_t k = 0; k < rim.size(); k++) {
            std::printf("%d,3,%zu,%d", id, k, Index(tire->m_mesh, rim[k].get()));
            if (ancf) {
                put(tire->m_connections[k]->m_csys.pos);
                put(tire->m_connections[k]->m_csys.rot);
                put(tire->m_connectionsD[k]->m_csys.rot);
            } else {
                put(tire->m_connectionsF[k]->m_frame2.GetPos());
                put(tire->m_connectionsF[k]->m_frame2.GetRot());
            }
            std::printf("\n");
        }
        Perturb(tire->m_mesh, tire->m_mesh->GetNumNodes());
        m.sys.Setup();
        m.sys.Update(0.0, UpdateFlags::UPDATE_ALL);
        for (size_t k = 0; k < rim.size(); k++) {
            std::printf("%d,4,%zu", id, k);
            auto write = [&](const auto& c) {
                for (int i = 0; i < c.size(); i++)
                    put(c(i));
            };
            if (ancf) {
                write(tire->m_connections[k]->GetConstraintViolation());
                write(tire->m_connectionsD[k]->GetConstraintViolation());
            } else
                write(tire->m_connectionsF[k]->GetConstraintViolation());
            std::printf("\n");
        }
        for (size_t k = 0; k < rim.size(); k++) {
            ChVector3d force(10.0 + k, -5.0 * k, 3), torque(0.1 * k, 0.2, -0.3 * k);
            if (ancf) {
                tire->m_connections[k]->m_react = force;
                tire->m_connectionsD[k]->m_react = torque;
            } else {
                auto& l = *tire->m_connectionsF[k];
                l.react_force = force;
                l.react_torque = torque;
            }
        }
        for (size_t k = 0; k < rim.size(); k++) {
            std::printf("%d,6,%zu", id, k);
            if (ancf) {
                put(tire->m_connections[k]->GetReactionOnBody());
                put(tire->m_connectionsD[k]->GetReactionOnBody());
            } else {
                put(tire->m_connectionsF[k]->GetReaction2().force);
                put(tire->m_connectionsF[k]->GetReaction2().torque);
            }
            std::printf("\n");
        }
        auto f = tire->ReportTireForce(nullptr);
        std::printf("%d,5,0", id);
        put(f.point);
        put(f.force);
        put(f.moment);
        std::printf("\n");
    }
}
CPP
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$tmp" -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/links"
"$tmp/links" "$root" | grep '^[0-9]' > "$tmp/all.csv"
awk -F, '$2 < 7' "$tmp/all.csv" > "$out/links.csv"
awk -F, '$2 == 3 || $2 == 5 || $2 >= 7' "$tmp/all.csv" > "$out/mounts.csv"
