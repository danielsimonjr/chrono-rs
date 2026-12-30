#!/usr/bin/env bash
# bash fsi-interface.sh BUILD OUT   (shared Chrono_core build)
# Reference data of the solids of an FSI coupling: the REAL ChFsiInterface.cpp (ChFsiInterfaceGeneric), ChFsiSystem.cpp
# and ChFsiFluidSystem.cpp are compiled on the host, together with ExchangeSolidStates and ExchangeSolidForces of
# ChFsiInterfaceSPH.cpp, cut out and compiled unchanged over host arrays in place of the device ones. Two rigid bodies
# and an FEA mesh of nine free point nodes are coupled with a stub fluid. The contact surfaces of the mesh name the
# nodes out of order, two segment sets share node 6 and the triangles share node 1 with the first of them.
# The stub gives, at the end t of each fluid step and from the last states that it received, on each body the force
# -(50 r + 3 v + 0.2 a)(1 + t) and the torque -(0.07 w + 0.002 alpha) + t r x (0.3, -0.2, 0.1), r = pos - anchor, and on
# mesh node j of mesh m the force -(4 pos + 0.3 v + 0.01 a)(1 + t) + 0.5 (m + 1) dir + (0, 0, 0.1 j).
# Rows (no header), K = 0 generic, 1 SPH interface; D = node directions 0 NONE, 1 AVERAGE, 2 EXACT:
#  1,K,D,GetNumBodies,Meshes1D,Elements1D,Nodes1D,Meshes2D,Elements2D,Nodes2D
#  2,dim,mesh,element,local node of each corner
#  3,dim,mesh,local node,node of the FEA mesh
#  4,K,D,0,i,pos,rot(4),lin_vel,ang_vel,lin_acc,ang_acc   StoreSolidStates (K = 0, absolute axes) or the host arrays of
#      ExchangeSolidStates (K = 1, angular vectors in body axes)
#  4,K,D,dim,mesh,j,pos,vel,acc[,dir]                      the same for a mesh node (dir: K = 0 only, if allocated)
#  5,variant,CheckStateVectors,CheckForceVectors,StoreSolidStates throws,LoadSolidForces throws
#  6,K,S,k,0,i,pos,rot,lin_vel,ang_vel(abs),lin_acc,ang_acc(abs),accumulated force,GetFsiBodyForce,GetFsiBodyTorque
#  6,K,S,k,1,n,pos,vel,acc,sum of the accumulators         coupled step k with scheme S (0 CONCURRENT, 1 SEQUENTIAL)
#  7,GetStepSize before and after SetStepSize,DoStepDynamics throws before Initialize,GetSimTime after steps of 0.1 and
#      0.25,GetRtf * step - GetTimerStep
#  8,route,elements,nodes,corners...                       AddFeaMesh1D and 2D of a ChMesh (-1: null pointer)
#  9,character codes                                       what Initialize prints
#  10,mesh,character codes                                 what the REAL ChFsiProblemSPH::AddFeaMesh (cut out of
#      ChFsiProblemSPH.cpp) prints for the mesh of routes 2 mesh and 2 mesh + 1
#  11,mesh,step,IsFsiSolid of the mesh,of s1,s2,t1 and an empty segment set   the REAL ChFsiProblemSPH::IsFsiSolid before
#      (step 0) and after AddFeaMesh (1), and after AddFeaSurface of s1 (2), of t1 (3) and of the empty sets (4)
#  12,mesh,character codes                                 what those calls of the REAL AddFeaSurface print
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
fsi="$root/src/chrono_fsi"
{
    sed -n '/^void ChFsiInterfaceSPH::ExchangeSolidStates() {/,/^}/p' "$fsi/sph/ChFsiInterfaceSPH.cpp"
    sed -n '/^void ChFsiInterfaceSPH::ExchangeSolidForces() {/,/^}/p' "$fsi/sph/ChFsiInterfaceSPH.cpp"
} > "$tmp/exchange.inc"
sed -n '/^void ChFsiProblemSPH::AddFea\(Mesh\|Surface\)(/,/^}/p; /^bool ChFsiProblemSPH::IsFsiSolid(std::shared_ptr<fea/,/^}/p' \
    "$fsi/sph/ChFsiProblemSPH.cpp" > "$tmp/add_mesh.inc"
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceSegmentSet.h"
#include "chrono_fsi/ChFsiSystem.h"
#include "chrono_fsi/ChFsiInterface.h"
using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fea;

static std::ofstream out;
static void v(const ChVector3d& x) { out << ',' << x.x() << ',' << x.y() << ',' << x.z(); }
static void q(const ChQuaterniond& x) { out << ',' << x.e0() << ',' << x.e1() << ',' << x.e2() << ',' << x.e3(); }

// Host arrays in place of the device ones.
struct Real4 { double x, y, z, w; };
static ChVector3d ToReal3(const ChVector3d& a) { return a; }
static ChQuaterniond ToReal4(const ChQuaterniond& a) { return a; }
static ChVector3d ToChVector(const ChVector3d& a) { return a; }
struct BodyArrays {
    std::vector<ChVector3d> pos, lin_vel, lin_acc, ang_vel, ang_acc;
    std::vector<ChQuaterniond> rot;
    void CopyFromH(const BodyArrays& h) { *this = h; }
};
struct MeshArrays {
    std::vector<ChVector3d> pos, vel, acc, dir;
    void CopyFromH(const MeshArrays& h) { *this = h; }
};
struct FsiDataManager {
    std::shared_ptr<BodyArrays> fsiBodyState_H = std::make_shared<BodyArrays>(), fsiBodyState_D = std::make_shared<BodyArrays>();
    std::shared_ptr<MeshArrays> fsiMesh1DState_H = std::make_shared<MeshArrays>(), fsiMesh1DState_D = std::make_shared<MeshArrays>();
    std::shared_ptr<MeshArrays> fsiMesh2DState_H = std::make_shared<MeshArrays>(), fsiMesh2DState_D = std::make_shared<MeshArrays>();
    std::vector<ChVector3d> force, torque, force1, force2;
    std::vector<ChVector3d> GetRigidForces() { return force; }
    std::vector<ChVector3d> GetRigidTorques() { return torque; }
    std::vector<ChVector3d> GetMesh1DForces() { return force1; }
    std::vector<ChVector3d> GetMesh2DForces() { return force2; }
    void UpdateActiveDomains() {}
};
// The device kernels of the node directions are compared by sph-fea.sh.
static void calculateDirectionsMesh1D(FsiDataManager&) {}
static void calculateDirectionsMesh2D(FsiDataManager&) {}

class ChFsiInterfaceSPH : public ChFsiInterface {
  public:
    ChFsiInterfaceSPH(ChSystem* s, ChFsiFluidSystem* f, FsiDataManager* d) : ChFsiInterface(s, f), m_data_mgr(d) {}
    void ExchangeSolidStates() override;
    void ExchangeSolidForces() override;
    FsiDataManager* m_data_mgr;
};
#include "exchange.inc"

class StubFluid : public ChFsiFluidSystem {
  public:
    std::vector<FsiBodyState> s;
    std::vector<FsiBodyForce> f;
    std::vector<FsiMeshState> m1, m2;
    std::vector<FsiMeshForce> f1, f2;
    std::vector<ChVector3d> anchor{ChVector3d(0.1, -0.2, 0.25), ChVector3d(-0.3, 0.1, 0.5)};
    FsiDataManager data;
    bool sph = false;
    virtual void SetGravitationalAcceleration(const ChVector3d&) override {}
    // K = 1: the states of the host arrays, with the angular vectors turned into absolute axes.
    void Pull() {
        const auto& d = *data.fsiBodyState_D;
        for (size_t i = 0; i < s.size(); i++) {
            s[i].pos = d.pos[i];
            s[i].rot = d.rot[i];
            s[i].lin_vel = d.lin_vel[i];
            s[i].lin_acc = d.lin_acc[i];
            s[i].ang_vel = d.rot[i].Rotate(d.ang_vel[i]);
            s[i].ang_acc = d.rot[i].Rotate(d.ang_acc[i]);
        }
        auto mesh = [](const MeshArrays& a, std::vector<FsiMeshState>& m) {
            size_t k = 0;
            for (auto& x : m)
                for (size_t j = 0; j < x.pos.size(); j++, k++) {
                    x.pos[j] = a.pos[k];
                    x.vel[j] = a.vel[k];
                    x.acc[j] = a.acc[k];
                }
        };
        mesh(*data.fsiMesh1DState_D, m1);
        mesh(*data.fsiMesh2DState_D, m2);
    }
    virtual void OnDoStepDynamics(double time, double step) override {
        double t = time + step;
        for (size_t i = 0; i < s.size(); i++) {
            ChVector3d r = s[i].pos - anchor[i];
            f[i].force = -(50 * r + 3 * s[i].lin_vel + 0.2 * s[i].lin_acc) * (1 + t);
            f[i].torque = -(0.07 * s[i].ang_vel + 0.002 * s[i].ang_acc) + t * r.Cross(ChVector3d(0.3, -0.2, 0.1));
        }
        auto mesh = [&](const std::vector<FsiMeshState>& m, std::vector<FsiMeshForce>& g) {
            for (size_t i = 0; i < m.size(); i++)
                for (size_t j = 0; j < m[i].pos.size(); j++) {
                    ChVector3d d = m[i].dir.empty() ? VNULL : m[i].dir[j];
                    g[i].force[j] = -(4 * m[i].pos[j] + 0.3 * m[i].vel[j] + 0.01 * m[i].acc[j]) * (1 + t) + 0.5 * (i + 1.0) * d + ChVector3d(0, 0, 0.1 * j);
                }
        };
        mesh(m1, f1);
        mesh(m2, f2);
    }
    virtual void OnExchangeSolidForces() override {
        data.force.clear(), data.torque.clear(), data.force1.clear(), data.force2.clear();
        for (auto& x : f) data.force.push_back(x.force), data.torque.push_back(x.torque);
        for (auto& x : f1) data.force1.insert(data.force1.end(), x.force.begin(), x.force.end());
        for (auto& x : f2) data.force2.insert(data.force2.end(), x.force.begin(), x.force.end());
    }
    virtual void OnExchangeSolidStates() override {
        if (sph) Pull();
    }
    virtual void LoadSolidStates(const std::vector<FsiBodyState>& b) override { s = b; }
    virtual void StoreSolidForces(std::vector<FsiBodyForce>& b) override { b = f; }
    virtual void LoadSolidStates(const std::vector<FsiBodyState>& b, const std::vector<FsiMeshState>& a1, const std::vector<FsiMeshState>& a2) override { s = b, m1 = a1, m2 = a2; }
    virtual void StoreSolidForces(std::vector<FsiBodyForce>& b, std::vector<FsiMeshForce>& a1, std::vector<FsiMeshForce>& a2) override { b = f, a1 = f1, a2 = f2; }
    virtual void Initialize(const std::vector<FsiBodyState>& b) override { m_is_initialized = true; }
    virtual void Initialize(const std::vector<FsiBodyState>& b, const std::vector<FsiMeshState>& a1, const std::vector<FsiMeshState>& a2) override {
        LoadSolidStates(b, a1, a2);
        f.assign(b.size(), FsiBodyForce{VNULL, VNULL});
        auto zero = [](const std::vector<FsiMeshState>& a, std::vector<FsiMeshForce>& g, MeshArrays& h) {
            g.resize(a.size());
            size_t n = 0;
            for (size_t i = 0; i < a.size(); i++) g[i].force.assign(a[i].pos.size(), VNULL), n += a[i].pos.size();
            h.pos.resize(n), h.vel.resize(n), h.acc.resize(n);
        };
        zero(a1, f1, *data.fsiMesh1DState_H);
        zero(a2, f2, *data.fsiMesh2DState_H);
        auto& d = *data.fsiBodyState_H;
        size_t n = b.size();
        d.pos.resize(n), d.lin_vel.resize(n), d.lin_acc.resize(n), d.ang_vel.resize(n), d.ang_acc.resize(n), d.rot.resize(n);
        m_is_initialized = true;
    }
    using ChFsiFluidSystem::Initialize;
};

class TestFsi : public ChFsiSystem {
  public:
    TestFsi(ChSystem* mbs, StubFluid* cfd, int kind) : ChFsiSystem(mbs, cfd) {
        cfd->sph = kind == 1;
        if (kind == 0) m_fsi_interface = chrono_types::make_shared<ChFsiInterfaceGeneric>(mbs, cfd);
        else m_fsi_interface = chrono_types::make_shared<ChFsiInterfaceSPH>(mbs, cfd, &cfd->data);
    }
    void Scheme(int s) { SetCouplingScheme(s == 0 ? CouplingScheme::CONCURRENT : CouplingScheme::SEQUENTIAL); }
};

struct Scene {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> b[2];
    std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
    std::shared_ptr<ChMesh> mesh = chrono_types::make_shared<ChMesh>();
    std::shared_ptr<ChContactSurfaceSegmentSet> s1, s2;
    std::shared_ptr<ChContactSurfaceMesh> t1;
    Scene() {
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        const double mass[2] = {2, 3.5};
        const ChVector3d inertia[2] = {ChVector3d(0.02, 0.03, 0.04), ChVector3d(0.05, 0.04, 0.06)};
        const ChVector3d pos[2] = {ChVector3d(0.1, -0.2, 0.3), ChVector3d(-0.25, 0.15, 0.45)};
        const ChQuaterniond rot[2] = {QuatFromAngleAxis(0.4, ChVector3d(1, 2, 3).GetNormalized()), QuatFromAngleAxis(-0.7, ChVector3d(-1, 0.5, 2).GetNormalized())};
        const ChVector3d vel[2] = {ChVector3d(0.3, -0.1, 0.2), ChVector3d(-0.2, 0.25, -0.1)};
        const ChVector3d w[2] = {ChVector3d(1.5, -0.5, 2.0), ChVector3d(-0.8, 1.2, 0.3)};
        for (int i = 0; i < 2; i++) {
            b[i] = chrono_types::make_shared<ChBody>();
            b[i]->SetMass(mass[i]);
            b[i]->SetInertiaXX(inertia[i]);
            b[i]->SetPos(pos[i]);
            b[i]->SetRot(rot[i]);
            b[i]->SetPosDt(vel[i]);
            b[i]->SetAngVelParent(w[i]);
            b[i]->SetPosDt2(ChVector3d(0.4 - i, 0.3, -0.2 * i));
            b[i]->SetAngAccParent(ChVector3d(-0.6, 0.7 * i, 0.9));
            sys.AddBody(b[i]);
        }
        for (int i = 0; i < 9; i++) {
            auto x = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0.3 * i, 0.05 * i * i - 0.1, 0.2 * ((i * 5) % 7)));
            x->SetMass(0.1 + 0.02 * i);
            x->SetPosDt(ChVector3d(0.1 * i, -0.2, 0.05 * i));
            x->SetPosDt2(ChVector3d(0.5, 0.1 * i, -0.3));
            mesh->AddNode(x);
            n.push_back(x);
        }
        sys.Add(mesh);
        auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
        s1 = chrono_types::make_shared<ChContactSurfaceSegmentSet>(mat);
        s1->AddSegment(n[4], n[1], true, true);
        s1->AddSegment(n[1], n[0], false, true);
        s1->AddSegment(n[0], n[6], false, true);
        s2 = chrono_types::make_shared<ChContactSurfaceSegmentSet>(mat);
        s2->AddSegment(n[6], n[2], true, true);
        t1 = chrono_types::make_shared<ChContactSurfaceMesh>(mat);
        auto face = [&](int i, int j, int k) { t1->AddFace(n[i], n[j], n[k], nullptr, nullptr, nullptr, true, true, true, true, true, true); };
        face(3, 5, 1);
        face(5, 3, 7);
        face(8, 5, 7);
    }
    void Couple(TestFsi& fsi, int directions) {
        if (directions == 2) {
            // Exercise the raw interface's empty EXACT data with the stub fluid only.
            // ChFsiSystem cannot transfer exact FEA directions to a real solver.
            fsi.GetFsiInterface().UseNodeDirections(NodeDirectionsMode::EXACT);
        } else {
            fsi.UseNodeDirections(directions == 0 ? NodeDirectionsMode::NONE : NodeDirectionsMode::AVERAGE);
        }
        for (auto& x : b) fsi.AddRigidBody(x, nullptr, false);
        fsi.AddFeaMesh1D(s1, false);
        fsi.AddFeaMesh1D(s2, false);
        fsi.AddFeaMesh2D(t1, false);
        fsi.SetStepSizeCFD(1e-3);
    }
};

template <class M>
static void topology(int dim, int m, const M& mesh, const std::vector<std::vector<std::shared_ptr<ChNodeFEAxyz>>>& e, const std::vector<std::shared_ptr<ChNodeFEAxyz>>& nodes) {
    for (size_t i = 0; i < e.size(); i++) {
        out << "2," << dim << ',' << m << ',' << i;
        for (auto& x : e[i]) out << ',' << mesh.ptr2ind_map.at(x);
        out << '\n';
    }
    for (auto& [i, p] : mesh.ind2ptr_map) out << "3," << dim << ',' << m << ',' << i << ',' << (std::find(nodes.begin(), nodes.end(), p) - nodes.begin()) << '\n';
}

static void bodies(int kind, int dirs, const std::vector<FsiBodyState>& s) {
    for (size_t i = 0; i < s.size(); i++) {
        out << "4," << kind << ',' << dirs << ",0," << i;
        v(s[i].pos), q(s[i].rot), v(s[i].lin_vel), v(s[i].ang_vel), v(s[i].lin_acc), v(s[i].ang_acc);
        out << '\n';
    }
}
static void nodes(int kind, int dirs, int dim, const std::vector<FsiMeshState>& s) {
    for (size_t m = 0; m < s.size(); m++)
        for (size_t j = 0; j < s[m].pos.size(); j++) {
            out << "4," << kind << ',' << dirs << ',' << dim << ',' << m << ',' << j;
            v(s[m].pos[j]), v(s[m].vel[j]), v(s[m].acc[j]);
            if (!s[m].dir.empty()) v(s[m].dir[j]);
            out << '\n';
        }
}

static void interface(int kind, int dirs) {
    Scene c;
    StubFluid fluid;
    TestFsi fsi(&c.sys, &fluid, kind);
    fsi.SetVerbose(kind == 0 && dirs == 0);
    c.Couple(fsi, dirs);
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    fsi.Initialize();
    std::cout.rdbuf(old);
    if (kind == 0 && dirs == 0) {
        out << '9';
        for (unsigned char x : text.str()) out << ',' << int(x);
        out << '\n';
    }
    ChFsiInterface& f = fsi.GetFsiInterface();
    out << "1," << kind << ',' << dirs << ',' << f.GetNumBodies() << ',' << f.GetNumMeshes1D() << ',' << f.GetNumElements1D() << ',' << f.GetNumNodes1D() << ',' << f.GetNumMeshes2D()
        << ',' << f.GetNumElements2D() << ',' << f.GetNumNodes2D() << '\n';
    if (kind == 0 && dirs == 0) {
        int m = 0;
        for (auto& x : f.GetMeshes1D()) {
            std::vector<std::vector<std::shared_ptr<ChNodeFEAxyz>>> e;
            for (auto& s : x->contact_surface->GetSegmentsXYZ()) e.push_back({s->GetNode(0), s->GetNode(1)});
            topology(1, m++, *x, e, c.n);
        }
        m = 0;
        for (auto& x : f.GetMeshes2D()) {
            std::vector<std::vector<std::shared_ptr<ChNodeFEAxyz>>> e;
            for (auto& s : x->contact_surface->GetTrianglesXYZ()) e.push_back({s->GetNode(0), s->GetNode(1), s->GetNode(2)});
            topology(2, m++, *x, e, c.n);
        }
    }
    std::vector<FsiBodyState> b;
    std::vector<FsiMeshState> m1, m2;
    if (kind == 0) {
        f.AllocateStateVectors(b, m1, m2);
        f.StoreSolidStates(b, m1, m2);
    } else {
        f.ExchangeSolidStates();
        const auto& d = *fluid.data.fsiBodyState_D;
        for (size_t i = 0; i < d.pos.size(); i++) {
            FsiBodyState x;
            x.pos = d.pos[i], x.rot = d.rot[i], x.lin_vel = d.lin_vel[i], x.ang_vel = d.ang_vel[i], x.lin_acc = d.lin_acc[i], x.ang_acc = d.ang_acc[i];
            b.push_back(x);
        }
        fluid.Pull();
        m1 = fluid.m1, m2 = fluid.m2;
        for (auto& x : m1) x.dir.clear();
        for (auto& x : m2) x.dir.clear();
    }
    bodies(kind, dirs, b);
    nodes(kind, dirs, 1, m1);
    nodes(kind, dirs, 2, m2);
    if (kind == 1 || dirs != 1) return;
    // One vector of the wrong size at a time (0: all right).
    for (int k = 0; k <= 13; k++) {
        std::vector<FsiBodyState> b;
        std::vector<FsiMeshState> m1, m2;
        std::vector<FsiBodyForce> g;
        std::vector<FsiMeshForce> g1, g2;
        f.AllocateStateVectors(b, m1, m2);
        f.AllocateForceVectors(g, g1, g2);
        if (k == 1) b.pop_back(), g.pop_back();
        if (k == 2) m1.pop_back(), g1.pop_back();
        if (k == 3) m2.pop_back(), g2.pop_back();
        if (k == 4) m1[1].pos.pop_back(), g1[1].force.pop_back();
        if (k == 5) m1[1].vel.pop_back();
        if (k == 6) m1[1].acc.pop_back();
        if (k == 7) m2[0].pos.pop_back(), g2[0].force.pop_back();
        if (k == 8) m2[0].vel.pop_back();
        if (k == 9) m2[0].acc.pop_back();
        if (k == 10) b.emplace_back(), g.emplace_back();
        if (k == 11) m1.emplace_back(), g1.emplace_back();
        if (k == 12) m1[0].dir.pop_back();
        if (k == 13) std::swap(m1[0], m1[1]), std::swap(g1[0], g1[1]);
        int states = f.CheckStateVectors(b, m1, m2), forces = f.CheckForceVectors(g, g1, g2);
        int store = 0, load = 0;
        // Variant 12 passes the check; the store then writes past the short vector, so it is not run.
        if (k != 12) try { f.StoreSolidStates(b, m1, m2); } catch (const std::exception&) { store = 1; }
        try { f.LoadSolidForces(g, g1, g2); } catch (const std::exception&) { load = 1; }
        out << "5," << k << ',' << states << ',' << forces << ',' << store << ',' << load << '\n';
    }
}

static void coupled(int kind, int scheme) {
    Scene c;
    StubFluid fluid;
    TestFsi fsi(&c.sys, &fluid, kind);
    fsi.SetVerbose(false);
    c.Couple(fsi, kind == 0 ? 1 : 0);
    fsi.Scheme(scheme);
    fsi.Initialize();
    ChFsiInterface& f = fsi.GetFsiInterface();
    for (int k = 0; k <= 10; k++) {
        if (k > 0) fsi.DoStepDynamics(1e-3);
        for (int i = 0; i < 2; i++) {
            auto& b = *c.b[i];
            out << "6," << kind << ',' << scheme << ',' << k << ",0," << i;
            v(b.GetPos()), q(b.GetRot()), v(b.GetPosDt()), v(b.GetAngVelParent()), v(b.GetPosDt2()), v(b.GetAngAccParent());
            v(b.GetAccumulatedForce(0)), v(fsi.GetFsiBodyForce(i)), v(fsi.GetFsiBodyTorque(i));
            out << '\n';
        }
        for (size_t i = 0; i < c.n.size(); i++) {
            ChVector3d sum = VNULL;
            auto add = [&](auto& meshes) {
                for (auto& m : meshes)
                    for (auto& [j, p] : m->ind2ptr_map)
                        if (p == c.n[i]) sum += p->GetAccumulatedForce(m->fsi_accumulators[j]);
            };
            add(f.GetMeshes1D());
            add(f.GetMeshes2D());
            out << "6," << kind << ',' << scheme << ',' << k << ",1," << i;
            v(c.n[i]->GetPos()), v(c.n[i]->GetPosDt()), v(c.n[i]->GetPosDt2()), v(sum);
            out << '\n';
        }
    }
}

static void fluid_system() {
    StubFluid f;
    out << "7," << f.GetStepSize();
    f.SetStepSize(0.02);
    out << ',' << f.GetStepSize();
    int threw = 0;
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    try { f.DoStepDynamics(0.1); } catch (const std::exception&) { threw = 1; }
    std::cout.rdbuf(old);
    f.Initialize();
    f.DoStepDynamics(0.1);
    f.DoStepDynamics(0.25);
    double error = f.GetRtf() * 0.25 - f.GetTimerStep();
    out << ',' << threw << ',' << f.GetSimTime() << ',' << (std::abs(error) < 1e-12 ? 0 : 1) << '\n';
}

// The members of ChFsiProblemSPH that its FEA functions use.
struct ChFsiProblemSPH {
    bool m_verbose = true;
    TestFsi* m_sysFSI;
    std::map<std::shared_ptr<ChMesh>, unsigned int> m_fsi_meshes1D, m_fsi_meshes2D;
    std::map<std::shared_ptr<ChContactSurface>, unsigned int> m_fsi_surfaces1D, m_fsi_surfaces2D;
    void AddFeaMesh(std::shared_ptr<fea::ChMesh> mesh, bool check_embedded);
    void AddFeaSurface(std::shared_ptr<fea::ChContactSurfaceSegmentSet> surface, bool check_embedded);
    void AddFeaSurface(std::shared_ptr<fea::ChContactSurfaceMesh> surface, bool check_embedded);
    bool IsFsiSolid(std::shared_ptr<fea::ChMesh> mesh);
    bool IsFsiSolid(std::shared_ptr<fea::ChContactSurface> surface);
};
using std::cout;
using std::endl;
#include "add_mesh.inc"

// AddFeaMesh1D and AddFeaMesh2D of a ChMesh: route 0 a mesh of points without surfaces or elements, 1 a mesh whose
// contact surfaces come in the order 2-D, empty 1-D, s2, s1 (the first with xyz elements is taken), 2 a mesh of two
// cable elements and one tetrahedron without surfaces.
static void routes() {
    std::string printed[3], surfaces[3];
    std::vector<int> solid[3];
    for (int r = 0; r < 3; r++) {
        Scene c;
        StubFluid fluid;
        TestFsi fsi(&c.sys, &fluid, 0);
        fsi.SetVerbose(false);
        auto mesh = c.mesh;
        std::vector<std::shared_ptr<ChNodeFEAxyz>> n = c.n;
        auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
        if (r == 1) {
            mesh->AddContactSurface(c.t1);
            mesh->AddContactSurface(chrono_types::make_shared<ChContactSurfaceSegmentSet>(mat));
            mesh->AddContactSurface(c.s2);
            mesh->AddContactSurface(c.s1);
        }
        if (r == 2) {
            mesh = chrono_types::make_shared<ChMesh>();
            n.clear();
            std::vector<std::shared_ptr<ChNodeFEAxyzD>> d;
            for (int i = 0; i < 3; i++) {
                d.push_back(chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(0.1 * i, 0, 0), ChVector3d(1, 0, 0)));
                n.push_back(d.back());
                mesh->AddNode(d.back());
            }
            for (auto [i, j] : {std::pair<int, int>(2, 1), std::pair<int, int>(1, 0)}) {
                auto e = chrono_types::make_shared<ChElementCableANCF>();
                e->SetNodes(d[i], d[j]);
                mesh->AddElement(e);
            }
            std::vector<std::shared_ptr<ChNodeFEAxyz>> t;
            for (auto p : {ChVector3d(0, 0, 1), ChVector3d(1, 0, 1), ChVector3d(0, 1, 1), ChVector3d(0, 0, 2)}) {
                t.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
                n.push_back(t.back());
                mesh->AddNode(t.back());
            }
            auto e = chrono_types::make_shared<ChElementTetraCorot_4>();
            e->SetNodes(t[0], t[1], t[2], t[3]);
            mesh->AddElement(e);
        }
        {
            StubFluid other;
            TestFsi problem_fsi(&c.sys, &other, 0);
            problem_fsi.SetVerbose(false);
            ChFsiProblemSPH problem;
            problem.m_sysFSI = &problem_fsi;
            mesh->SetName("mesh " + std::to_string(r));
            std::ostringstream text;
            auto* old = std::cout.rdbuf(text.rdbuf());
            auto empty = chrono_types::make_shared<ChContactSurfaceSegmentSet>(mat);
            auto ask = [&] {
                for (bool b : {problem.IsFsiSolid(mesh), problem.IsFsiSolid(std::shared_ptr<ChContactSurface>(c.s1)),
                               problem.IsFsiSolid(std::shared_ptr<ChContactSurface>(c.s2)), problem.IsFsiSolid(std::shared_ptr<ChContactSurface>(c.t1)),
                               problem.IsFsiSolid(std::shared_ptr<ChContactSurface>(empty))})
                    solid[r].push_back(b);
            };
            ask();
            problem.AddFeaMesh(mesh, true);
            printed[r] = text.str();
            text.str("");
            ask();
            problem.AddFeaSurface(c.s1, true);
            ask();
            problem.AddFeaSurface(c.t1, false);
            ask();
            problem.AddFeaSurface(empty, true);
            problem.AddFeaSurface(chrono_types::make_shared<ChContactSurfaceMesh>(mat), true);
            ask();
            std::cout.rdbuf(old);
            surfaces[r] = text.str();
        }
        auto id = [&](std::shared_ptr<ChNodeFEAxyz> p) { return std::find(n.begin(), n.end(), p) - n.begin(); };
        auto m1 = fsi.AddFeaMesh1D(mesh, false);
        out << "8," << 2 * r << ',' << (m1 ? (int)m1->GetNumElements() : -1) << ',' << (m1 ? (int)m1->GetNumNodes() : -1);
        if (m1) for (auto& s : m1->contact_surface->GetSegmentsXYZ()) out << ',' << id(s->GetNode(0)) << ',' << id(s->GetNode(1));
        out << '\n';
        auto m2 = fsi.AddFeaMesh2D(mesh, false);
        out << "8," << 2 * r + 1 << ',' << (m2 ? (int)m2->GetNumElements() : -1) << ',' << (m2 ? (int)m2->GetNumNodes() : -1);
        if (m2) for (auto& s : m2->contact_surface->GetTrianglesXYZ()) out << ',' << id(s->GetNode(0)) << ',' << id(s->GetNode(1)) << ',' << id(s->GetNode(2));
        out << '\n';
    }
    for (int r = 0; r < 3; r++) {
        out << "10," << r;
        for (char ch : printed[r]) out << ',' << int(ch);
        out << '\n';
    }
    for (int r = 0; r < 3; r++) {
        for (int k = 0; k < 5; k++) {
            out << "11," << r << ',' << k;
            for (int j = 0; j < 5; j++) out << ',' << solid[r][5 * k + j];
            out << '\n';
        }
        out << "12," << r;
        for (char ch : surfaces[r]) out << ',' << int(ch);
        out << '\n';
    }
}

int main(int, char** argv) {
    out.open(argv[1]);
    out << std::setprecision(17);
    for (int kind = 0; kind < 2; kind++)
        for (int dirs = 0; dirs < 3; dirs++) interface(kind, dirs);
    for (int kind = 0; kind < 2; kind++)
        for (int scheme = 0; scheme < 2; scheme++) coupled(kind, scheme);
    fluid_system();
    routes();
    return 0;
}
CPP
# The driver adds single segments and faces to the contact surfaces, whose AddSegment and AddFace are private.
jobs=()
for f in "$tmp/main.cpp" "$fsi/ChFsiSystem.cpp" "$fsi/ChFsiInterface.cpp" "$fsi/ChFsiFluidSystem.cpp"; do
    "${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -fno-access-control -DCH_API_COMPILE_FSI -I"$tmp" -I"$root/src" -I"$build" \
        -I"$eigen" -c "$f" -o "$tmp/$(basename "$f").o" &
    jobs+=($!)
done
for j in "${jobs[@]}"; do wait "$j"; done
"${CXX:-$compiler}" "$tmp"/*.o -o "$tmp/fsi" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/fsi" "$out/fsi-interface.csv"
