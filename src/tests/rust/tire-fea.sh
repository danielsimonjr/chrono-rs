#!/usr/bin/env bash
# Usage: bash src/tests/rust/tire-fea.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless tire-fea.csv from the real deformable FEA tires: ANCFTire and
# ReissnerTire (from the HMMWV JSON files with fewer divisions, two lug copies),
# ANCFToroidalTire, ReissnerToroidalTire, and the HMMWV_ANCFTire (4 and 8
# nodes), HMMWV_ANCF4LumpedTire and HMMWV_ReissnerTire classes, whose sources
# are compiled into the generator. CreateMesh runs in a translated, rotated
# and moving wheel frame (SetRot before SetAngVelParent).
# Rows: tire, record, index, values. Records:
#   0 summary: nodes, elements, rim nodes, lug links, radius, rim radius, width, default pressure
#   1 node: position, then slope (xyzD), slope and curvature (xyzDD) or
#     rotation wxyz (xyzrot), then velocity; lug nodes (xyz): position, velocity
#   2 element: node indices, SetDimensions lengths (ANCF), layer count, then
#     thickness, fibre angle and density of each layer (shells only)
#   3 rim node index (GetConnectedNodes, CreateMeshANCF8 for 8 nodes)
#   4 lug link: lug node, triangle nodes of its ChLinkNodeFace
#   5 ComputeMassProperties: mass, COM, inertia (row-major)
#   6 node m_TotalMass        9 element mass (ComputeNodalMass alone)
#   7 generalised pressure load of CreatePressureLoad per node (pressure 150 kPa)
#   10 perturbed node state: position, slope (and curvature) or rotation,
#      velocity, slope rate (and curvature rate) or local angular velocity
#   8 internal forces of the shells per node at the perturbed state
#   11 wheel frame: position, rotation wxyz, velocity, angular velocity
# Tire 10, the full-size ReissnerTire file, writes records 0, 11 and 4 only.
# The full-size HMMWV tires write records 0, 5, 11, every 97th row of 1, 6 and 7,
# record 10 for their first 100 nodes (the only ones perturbed) and record 8 for
# their first 150 and last 50 nodes.
set -euo pipefail
build=$(realpath "${1:?Provide shared Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
cat > "$out/tire-fea.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
// The loads, the lug links and the mesh of the tires are protected or private.
#define private public
#define protected public
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChLinkNodeFace.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChNodeFEAxyzDD.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/physics/ChLoad.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_ANCF4LumpedTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_ANCFTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_ReissnerTire.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ANCFTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ANCFToroidalTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ReissnerTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ReissnerToroidalTire.h"
#undef private
#undef protected

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vehicle;

static std::ostream* csv = nullptr;

// Same layout as PointNodeXYZ and TriangleNodesXYZrot of ChLinkNodeFace.cpp, which has no accessors.
struct PointMirror : public ChLinkNodeFace::PointNode {
    std::shared_ptr<ChNodeFEAxyz> node;
};
struct TriangleMirror : public ChLinkNodeFace::TriangleNodes {
    std::shared_ptr<ChNodeFEAxyzrot> node1, node2, node3;
};

struct Row {
    std::ostringstream s;
    Row(int tire, int record, size_t index) {
        s << std::setprecision(17) << tire << ',' << record << ',' << index;
    }
    Row& operator<<(double v) {
        s << ',' << v;
        return *this;
    }
    Row& operator<<(const ChVector3d& v) { return *this << v.x() << v.y() << v.z(); }
    Row& operator<<(const ChQuaternion<>& q) { return *this << q.e0() << q.e1() << q.e2() << q.e3(); }
    ~Row() { *csv << s.str() << '\n'; }
};

static rapidjson::Document Load(const std::string& file) {
    std::ifstream ifs(file);
    rapidjson::IStreamWrapper isw(ifs);
    rapidjson::Document d;
    d.ParseStream<rapidjson::kParseCommentsFlag>(isw);
    return d;
}

static ChFrameMoving<> Wheel() {
    ChFrameMoving<> f;
    f.SetPos(ChVector3d(0.3, -0.2, 0.6));
    f.SetRot(QuatFromAngleAxis(0.4, ChVector3d(1, 2, 3).GetNormalized()));
    f.SetPosDt(ChVector3d(1.5, -0.25, 0.1));
    f.SetAngVelParent(ChVector3d(0.2, 7.0, -0.3));
    return f;
}

static int Index(const std::shared_ptr<ChMesh>& mesh, const ChNodeFEAbase* node) {
    for (unsigned int i = 0; i < mesh->GetNumNodes(); i++)
        if (mesh->GetNode(i).get() == node)
            return (int)i;
    return -1;
}

// Perturbed state: a deterministic small motion of the first `count` nodes.
static void Perturb(const std::shared_ptr<ChMesh>& mesh, unsigned int count) {
    for (unsigned int i = 0; i < count; i++) {
        double a = 0.37 * i;
        ChVector3d dp(2e-3 * std::sin(a + 0.1), 1.5e-3 * std::cos(1.3 * a), -1e-3 * std::sin(0.7 * a + 0.5));
        ChVector3d dv(0.4 * std::cos(a), -0.3 * std::sin(1.1 * a), 0.2 * std::cos(0.9 * a + 0.2));
        auto node = mesh->GetNode(i);
        if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node)) {
            n->SetPos(n->GetPos() + dp);
            n->SetRot(n->GetRot() * QuatFromRotVec(ChVector3d(0.02 * std::sin(a), -0.015 * std::cos(a), 0.01)));
            n->SetPosDt(n->GetPosDt() + dv);
            n->SetAngVelLocal(ChVector3d(0.5 * std::sin(a), 0.2, -0.3 * std::cos(a)));
        } else if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(node)) {
            n->SetPos(n->GetPos() + dp);
            n->SetPosDt(n->GetPosDt() + dv);
            if (auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(node)) {
                d->SetSlope1(d->GetSlope1() + ChVector3d(0.01 * std::cos(a), -0.02 * std::sin(a), 0.015));
                d->SetSlope1Dt(ChVector3d(0.3 * std::sin(a), 0.1, -0.2 * std::cos(a)));
            }
            if (auto dd = std::dynamic_pointer_cast<ChNodeFEAxyzDD>(node)) {
                dd->SetSlope2(ChVector3d(0.05 * std::sin(a), 0.03, -0.04 * std::cos(a)));
                dd->SetSlope2Dt(ChVector3d(-0.1, 0.2 * std::cos(a), 0.1 * std::sin(a)));
            }
        }
    }
}

static void NodeRow(int id, int record, unsigned int i, const std::shared_ptr<ChNodeBase>& node, bool rates) {
    Row r(id, record, i);
    if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node)) {
        r << n->GetPos() << n->GetRot() << n->GetPosDt();
        if (rates)
            r << n->GetAngVelLocal();
    } else if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(node)) {
        r << n->GetPos();
        auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(node);
        auto dd = std::dynamic_pointer_cast<ChNodeFEAxyzDD>(node);
        if (d)
            r << d->GetSlope1();
        if (dd)
            r << dd->GetSlope2();
        r << n->GetPosDt();
        if (rates && d)
            r << d->GetSlope1Dt();
        if (rates && dd)
            r << dd->GetSlope2Dt();
    }
}

// Scatter an element vector into per-node rows of the generalised coordinates.
static void Scatter(const std::shared_ptr<ChMesh>& mesh, ChElementBase* e, const ChVectorDynamic<>& q,
                    std::map<int, std::vector<double>>& acc) {
    unsigned int at = 0;
    for (unsigned int k = 0; k < e->GetNumNodes(); k++) {
        auto node = e->GetNode(k);
        int idx = Index(mesh, node.get());
        unsigned int n = node->GetNumCoordsVelLevel();
        auto& v = acc[idx];
        v.resize(n, 0.0);
        for (unsigned int c = 0; c < n; c++)
            v[c] += q(at + c);
        at += n;
    }
}

static void Report(int id, ChFEATire& tire, bool full) {
    auto sys = chrono_types::make_shared<ChSystemSMC>();
    auto frame = Wheel();
    tire.m_mesh = chrono_types::make_shared<ChMesh>();
    sys->Add(tire.m_mesh);
    tire.CreateMesh(frame, VehicleSide::LEFT);
    auto mesh = tire.m_mesh;
    auto rim = tire.GetConnectedNodes();
    std::vector<ChLinkNodeFace*> links;
    for (auto& l : sys->GetLinks())
        if (auto f = dynamic_cast<ChLinkNodeFace*>(l.get()))
            links.push_back(f);
    Row(id, 0, 0) << mesh->GetNumNodes() << mesh->GetNumElements() << rim.size() << links.size() << tire.GetRadius()
                  << tire.GetRimRadius() << tire.GetWidth() << tire.GetDefaultPressure();
    Row(id, 11, 0) << frame.GetPos() << frame.GetRot() << frame.GetPosDt() << frame.GetAngVelParent();
    auto sample = [&](size_t i) { return !full || i % 97 == 0; };
    for (unsigned int i = 0; i < mesh->GetNumNodes(); i++)
        if (sample(i))
            NodeRow(id, 1, i, mesh->GetNode(i), false);
    double mass;
    ChVector3d com;
    ChMatrix33<> inertia;
    mesh->ComputeMassProperties(mass, com, inertia);
    Row(id, 5, 0) << mass << com << inertia(0, 0) << inertia(0, 1) << inertia(0, 2) << inertia(1, 0)
                  << inertia(1, 1) << inertia(1, 2) << inertia(2, 0) << inertia(2, 1) << inertia(2, 2);
    // GetNumLayers counts the layers in SetupInitial, which ComputeMassProperties runs.
    if (!full) {
        for (unsigned int i = 0; i < mesh->GetNumElements(); i++) {
            auto e = mesh->GetElement(i);
            Row r(id, 2, i);
            for (unsigned int k = 0; k < e->GetNumNodes(); k++)
                r << Index(mesh, e->GetNode(k).get());
            if (auto s = std::dynamic_pointer_cast<ChElementShellANCF_3423>(e)) {
                r << s->GetLengthX() << s->GetLengthY() << s->GetNumLayers();
                for (size_t k = 0; k < s->GetNumLayers(); k++)
                    r << s->GetLayer(k).GetThickness() << s->GetLayer(k).GetFiberAngle()
                      << s->GetLayer(k).GetMaterial()->GetDensity();
            } else if (auto s = std::dynamic_pointer_cast<ChElementShellANCF_3833>(e)) {
                r << s->GetLengthX() << s->GetLengthY() << s->GetNumLayers();
                for (size_t k = 0; k < s->GetNumLayers(); k++)
                    r << s->GetLayer(k).GetThickness() << s->GetLayer(k).GetFiberAngle()
                      << s->GetLayer(k).GetMaterial()->GetDensity();
            } else if (auto s = std::dynamic_pointer_cast<ChElementShellReissner4>(e)) {
                r << 0.0 << 0.0 << s->GetNumLayers();
                for (size_t k = 0; k < s->GetNumLayers(); k++)
                    r << s->GetLayer(k).GetThickness() << s->GetLayer(k).GetFiberAngle()
                      << s->GetLayer(k).GetMaterial()->GetDensity();
            }
        }
        for (size_t k = 0; k < rim.size(); k++)
            Row(id, 3, k) << Index(mesh, rim[k].get());
        for (size_t k = 0; k < links.size(); k++) {
            auto t = static_cast<TriangleMirror*>(links[k]->m_triangle.get());
            auto p = static_cast<PointMirror*>(links[k]->m_point.get());
            Row(id, 4, k) << Index(mesh, p->node.get()) << Index(mesh, t->node1.get()) << Index(mesh, t->node2.get())
                          << Index(mesh, t->node3.get());
        }
    }
    for (unsigned int i = 0; i < mesh->GetNumNodes(); i++) {
        if (!sample(i))
            continue;
        double m = 0;
        if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i)))
            m = n->m_TotalMass;
        else if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(mesh->GetNode(i)))
            m = n->m_TotalMass;
        Row(id, 6, i) << m;
    }
    if (!full) {
        for (unsigned int i = 0; i < mesh->GetNumElements(); i++) {
            auto e = mesh->GetElement(i);
            for (unsigned int k = 0; k < e->GetNumNodes(); k++)
                if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(e->GetNode(k)))
                    n->m_TotalMass = 0;
            e->ComputeNodalMass();
            double m = 0;
            for (unsigned int k = 0; k < e->GetNumNodes(); k++)
                if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(e->GetNode(k)))
                    m += n->m_TotalMass;
            Row(id, 9, i) << m;
        }
    }
    // Pressure loads as CreatePressureLoad adds them.
    tire.m_load_container = chrono_types::make_shared<ChLoadContainer>();
    tire.SetPressure(150e3);
    tire.CreatePressureLoad();
    std::map<int, std::vector<double>> pressure;
    for (auto& l : tire.m_load_container->GetLoadList()) {
        auto load = std::dynamic_pointer_cast<ChLoad>(l);
        load->ComputeQ(nullptr, nullptr);
        auto e = dynamic_cast<ChElementBase*>(load->loader->GetLoadable().get());
        Scatter(mesh, e, load->loader->Q, pressure);
    }
    for (auto& [i, q] : pressure) {
        if (!sample(i))
            continue;
        Row r(id, 7, i);
        for (double v : q)
            r << v;
    }
    // The full-size tires perturb their first 100 nodes only and write the
    // forces of the first 150 and the last 50 nodes.
    unsigned int nodes = mesh->GetNumNodes();
    unsigned int perturbed = full ? 100 : nodes;
    Perturb(mesh, perturbed);
    for (unsigned int i = 0; i < perturbed; i++)
        NodeRow(id, 10, i, mesh->GetNode(i), true);
    auto written = [&](int i) { return !full || i < 150 || i >= (int)nodes - 50; };
    std::map<int, std::vector<double>> force;
    for (unsigned int i = 0; i < mesh->GetNumElements(); i++) {
        auto e = mesh->GetElement(i);
        if (std::dynamic_pointer_cast<ChElementHexaCorot_8>(e))
            continue;
        ChVectorDynamic<> f(e->GetNumCoordsPosLevel() == 72 ? 72 : 24);
        f.setZero();
        e->ComputeInternalForces(f);
        Scatter(mesh, e.get(), f, force);
    }
    for (auto& [i, q] : force) {
        if (!written(i))
            continue;
        Row r(id, 8, i);
        for (double v : q)
            r << v;
    }
}

// Records 0, 11 and 4 of a tire: the summary, the wheel frame and the lug links.
static void Links(int id, ChFEATire& tire) {
    auto sys = chrono_types::make_shared<ChSystemSMC>();
    auto frame = Wheel();
    tire.m_mesh = chrono_types::make_shared<ChMesh>();
    sys->Add(tire.m_mesh);
    tire.CreateMesh(frame, VehicleSide::LEFT);
    auto mesh = tire.m_mesh;
    std::vector<ChLinkNodeFace*> links;
    for (auto& l : sys->GetLinks())
        if (auto f = dynamic_cast<ChLinkNodeFace*>(l.get()))
            links.push_back(f);
    Row(id, 0, 0) << mesh->GetNumNodes() << mesh->GetNumElements() << tire.GetConnectedNodes().size()
                  << links.size() << tire.GetRadius() << tire.GetRimRadius() << tire.GetWidth()
                  << tire.GetDefaultPressure();
    Row(id, 11, 0) << frame.GetPos() << frame.GetRot() << frame.GetPosDt() << frame.GetAngVelParent();
    for (size_t k = 0; k < links.size(); k++) {
        auto t = static_cast<TriangleMirror*>(links[k]->m_triangle.get());
        auto p = static_cast<PointMirror*>(links[k]->m_point.get());
        Row(id, 4, k) << Index(mesh, p->node.get()) << Index(mesh, t->node1.get()) << Index(mesh, t->node2.get())
                      << Index(mesh, t->node3.get());
    }
}

int main(int argc, char** argv) {
    std::string data = argv[1];
    std::ofstream file(argv[2]);
    csv = &file;
    {
        auto d = Load(data + "/vehicle/hmmwv/tire/HMMWV_ANCF4Tire.json");
        d["Number Elements Circumference"].SetInt(6);
        ANCFTire tire(d);
        Report(0, tire, false);
    }
    {
        auto d = Load(data + "/vehicle/hmmwv/tire/HMMWV_ANCF8Tire.json");
        d["Number Elements Circumference"].SetInt(4);
        d["Tread Section"]["Number Elements"].SetInt(2);
        d["Sidewall Section"]["Number Elements"].SetInt(1);
        ANCFTire tire(d);
        Report(1, tire, false);
    }
    {
        ANCFToroidalTire tire("toroidal");
        tire.SetRimRadius(0.3);
        tire.SetHeight(0.15);
        tire.SetThickness(0.012);
        tire.SetDivCircumference(6);
        tire.SetDivWidth(4);
        Report(2, tire, false);
    }
    {
        auto d = Load(data + "/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
        d["Number Elements Circumference"].SetInt(6);
        d["Tread Section"]["Number Elements"].SetInt(2);
        d["Number Lugs Copies"].SetInt(2);
        ReissnerTire tire(d);
        Report(3, tire, false);
    }
    {
        ReissnerToroidalTire tire("toroidal");
        tire.SetRimRadius(0.3);
        tire.SetHeight(0.15);
        tire.SetThickness(0.012);
        tire.SetDivCircumference(6);
        tire.SetDivWidth(4);
        Report(4, tire, false);
    }
    {
        hmmwv::HMMWV_ANCFTire tire("ancf4", hmmwv::HMMWV_ANCFTire::ElementType::ANCF_4);
        Report(5, tire, true);
    }
    {
        hmmwv::HMMWV_ANCFTire tire("ancf8", hmmwv::HMMWV_ANCFTire::ElementType::ANCF_8);
        Report(6, tire, true);
    }
    {
        hmmwv::HMMWV_ANCF4LumpedTire tire("lumped");
        Report(7, tire, true);
    }
    {
        hmmwv::HMMWV_ReissnerTire tire("reissner");
        Report(8, tire, true);
    }
    {
        hmmwv::HMMWV_ANCF4LumpedTire tire("lumped");
        tire.SetMeshResolution(5, 1, 1, 2);
        Report(9, tire, false);
    }
    {
        // The full-size ReissnerTire file: 20 lug copies, 400 lug links.
        auto d = Load(data + "/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
        ReissnerTire tire(d);
        Links(10, tire);
    }
    return 0;
}
CPP
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS "${arch[@]}"
    -I"$root/src" -I"$build" -I"$build/src" -isystem "$eigen" -isystem "$yaml")
models="$root/src/chrono_models/vehicle/hmmwv/tire"
"${CXX:-$compiler}" "${flags[@]}" "$out/tire-fea.cpp" "$models/HMMWV_ANCFTire.cpp" \
    "$models/HMMWV_ANCF4LumpedTire.cpp" "$models/HMMWV_ReissnerTire.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/tire-fea"
"$out/tire-fea" "$root/data" "$out/tire-fea.csv"
