#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-loaders.sh BUILD OUT (FEA-enabled shared Chrono_core)
# The loaders of ChLoaderU.h, ChLoaderUV.h and ChLoaderUVW.h and the ChLoad that wraps them, on the loadables of
# ChElementCableANCF, ChElementHexaCorot_8, ChHexahedronFace, ChElementTetraCorot_4, ChTetrahedronFace,
# ChElementShellBST, ChNodeFEAxyz, ChNodeFEAxyzD and ChBody. SI units.
# Rows (headerless, 17 significant digits): scene, hook, values. Hooks of a scene of one loader:
#  0 the record: loadable kind (0 body, 1 cable, 2 hexahedron, 3 its face, 4 tetrahedron, 5 its face, 6 BST shell,
#    7 node, 8 node with one gradient), density, area or thickness, mask of the neighbours present, then for a body x 7,
#    w 6, six zeros (accelerations), offset, active; for each node the value and the rate (3 or 6 each), the
#    reference position, the offset and active. Then the loader: rule (0 U distributed, 1 U atomic, 2 and 3 UV, 4 and 5
#    UVW), three orders or coordinates, law (0 field, 1 ChLoaderForceOnSurface, 2 ChLoaderGravity), its parameters
#    (field: c0 6, cu 6, cv 6, cw 6, cww 6, k, d, stiff; force 3; acceleration 3 and density), and 1 when the row was
#    computed by the compiled ChLoaderUVW.cpp, 0 when by a copy whose triangle prism takes Wlroots[iw], not Vlroots[iw]
#  1 Q of ComputeQ(nullptr, nullptr); 2 another state x then w; 3 Q of ComputeQ there
#  4 position, velocity and field coordinates, sub-blocks, IsStiff, SupportsCheckpoint of the load, density, then the
#    offset, size and activity of each sub-block
#  5 K and 6 R (row-major) of ChLoad::ComputeJacobian at the state of the loadable, 7 Q as it leaves it
#  8 LoadIntLoadResidual_F (c 0.7) in a vector of 80 zeros after ComputeQ; 9 LoadIntLoadResidual_Mv (c 0.3) of
#    w_i = 0.1 i - 0.4, only when every block is active (the compiled code reads uninitialised memory otherwise);
#    10 LoadIntLoadLumpedMass_Md (c 0.5) and the error; 11 the KRM block for the factors 0.9, -0.4, 1.3;
#    12 LoadStateIncrement by dw_i = 0.01 (i + 1) (-1)^i into a copy of x (ChNodeFEAxyzD leaves the slope of a fixed
#    node as it is in the target); 13 the states x and w of the load; 14 Q after Update
# Scenes 100 to 102: custom loads with Q_i = i + 1 and M_ij = 1 + i + 0.1 j of any size, hooks 8, 9 and 10: 100 a
# ChLoadCustomMultiple on a fixed body (offset 0) and a free one (offset 6), 101 a ChLoadCustom on the cable of scene 0
# with its first node fixed, 102 the ChLoadCustomMultiple with both bodies free (offsets 0 and 6).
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
cat > "$tmp/loaders.cpp" <<'CPP'
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChHexahedronFace.h"
#include "chrono/fea/ChLoaderGravity.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChTetrahedronFace.h"
#include "chrono/physics/ChLoad.h"
#include "chrono/physics/ChLoaderU.h"
#include "chrono/physics/ChLoaderUV.h"
#include "chrono/physics/ChLoaderUVW.h"
#include "chrono/physics/ChSystemNSC.h"
using namespace chrono;
using namespace chrono::fea;
using V = ChVector3d;
using Vec = std::vector<double>;

static bool compiled = true;

struct Law {
    double c[5][6];
    double k = 0, d = 0;
    bool stiff = false;
    Law(double scale, double k_, double d_, bool stiff_) : k(k_), d(d_), stiff(stiff_) {
        for (int r = 0; r < 5; r++)
            for (int i = 0; i < 6; i++)
                c[r][i] = scale * (1.5 - 0.4 * r + 0.3 * i) * ((r + i) % 3 == 1 ? -1 : 1);
    }
    void F(double u, double v, double w, ChVectorDynamic<>& f, ChVectorDynamic<>* x, ChVectorDynamic<>* dx, ChLoadable& l) const {
        ChState sx(l.GetLoadableNumCoordsPosLevel(), nullptr);
        ChStateDelta sw(l.GetLoadableNumCoordsVelLevel(), nullptr);
        l.LoadableGetStateBlockPosLevel(0, sx);
        l.LoadableGetStateBlockVelLevel(0, sw);
        for (int i = 0; i < f.size() && i < 6; i++) {
            f(i) = c[0][i] + u * c[1][i] + v * c[2][i] + w * c[3][i] + w * w * c[4][i];
            if (i < 3)
                f(i) -= k * (x ? (*x)(i) : sx(i)) + d * (dx ? (*dx)(i) : sw(i));
        }
    }
    void Put(Vec& r) const {
        r.push_back(0);
        for (auto& row : c)
            for (double a : row) r.push_back(a);
        r.push_back(k), r.push_back(d), r.push_back(stiff);
    }
};

using D = ChVectorDynamic<>;
struct UDist : ChLoaderUdistributed {
    Law law; int nu;
    UDist(std::shared_ptr<ChLoadableU> l, Law a, int u) : ChLoaderUdistributed(l), law(a), nu(u) {}
    void ComputeF(const double U, D& F, D* x, D* w) override { law.F(U, 0, 0, F, x, w, *loadable); }
    int GetIntegrationPointsU() override { return nu; }
    bool IsStiff() override { return law.stiff; }
};
struct UAtom : ChLoaderUatomic {
    Law law;
    UAtom(std::shared_ptr<ChLoadableU> l, Law a) : ChLoaderUatomic(l), law(a) {}
    void ComputeF(const double U, D& F, D* x, D* w) override { law.F(U, 0, 0, F, x, w, *loadable); }
    bool IsStiff() override { return law.stiff; }
};
struct UVDist : ChLoaderUVdistributed {
    Law law; int nu, nv;
    UVDist(std::shared_ptr<ChLoadableUV> l, Law a, int u, int v) : ChLoaderUVdistributed(l), law(a), nu(u), nv(v) {}
    void ComputeF(const double U, const double W, D& F, D* x, D* w) override { law.F(U, W, 0, F, x, w, *loadable); }
    int GetIntegrationPointsU() override { return nu; }
    int GetIntegrationPointsV() override { return nv; }
    bool IsStiff() override { return law.stiff; }
};
struct UVAtom : ChLoaderUVatomic {
    Law law;
    UVAtom(std::shared_ptr<ChLoadableUV> l, Law a) : ChLoaderUVatomic(l), law(a) {}
    void ComputeF(const double U, const double W, D& F, D* x, D* w) override { law.F(U, W, 0, F, x, w, *loadable); }
    bool IsStiff() override { return law.stiff; }
};
struct UVWDist : ChLoaderUVWdistributed {
    Law law; int nu, nv, nw;
    UVWDist(std::shared_ptr<ChLoadableUVW> l, Law a, int u, int v, int w) : ChLoaderUVWdistributed(l), law(a), nu(u), nv(v), nw(w) {}
    void ComputeF(const double U, const double W, const double Z, D& F, D* x, D* w) override { law.F(U, W, Z, F, x, w, *loadable); }
    int GetIntegrationPointsU() override { return nu; }
    int GetIntegrationPointsV() override { return nv; }
    int GetIntegrationPointsW() override { return nw; }
    bool IsStiff() override { return law.stiff; }
};
struct UVWAtom : ChLoaderUVWatomic {
    Law law;
    UVWAtom(std::shared_ptr<ChLoadableUVW> l, Law a, double u, double v, double w) : ChLoaderUVWatomic(l, u, v, w), law(a) {}
    void ComputeF(const double U, const double W, const double Z, D& F, D* x, D* w) override { law.F(U, W, Z, F, x, w, *loadable); }
    bool IsStiff() override { return law.stiff; }
};

static void Row(int scene, int hook, const Vec& values) {
    std::cout << scene << ',' << hook;
    for (double v : values) std::cout << ',' << v;
    std::cout << '\n';
}
static Vec Of(const D& v) { return Vec(v.data(), v.data() + v.size()); }
static Vec Of(const ChMatrixDynamic<>& m) {
    Vec out;
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++) out.push_back(m(i, j));
    return out;
}
static const int SIZE = 80;
static D Sys(bool ramp) {
    D v(SIZE);
    for (int i = 0; i < SIZE; i++) v(i) = ramp ? 0.1 * i - 0.4 : 0;
    return v;
}

static void MassRows(int scene, ChLoadBase& load, bool mv_defined) {
    D r = Sys(false);
    load.LoadIntLoadResidual_F(r, 0.7);
    Row(scene, 8, Of(r));
    if (mv_defined) {
        D mv = Sys(false);
        load.LoadIntLoadResidual_Mv(mv, Sys(true), 0.3);
        Row(scene, 9, Of(mv));
    }
    D md = Sys(false);
    double err = 0;
    load.LoadIntLoadLumpedMass_Md(md, err, 0.5);
    auto row = Of(md);
    row.push_back(err);
    Row(scene, 10, row);
}

static int scene = 0;
static void Hooks(Vec record, std::shared_ptr<ChLoader> loader, double density) {
    record.push_back(compiled);
    Row(scene, 0, record);
    auto l = loader->GetLoadable();
    loader->ComputeQ(nullptr, nullptr);
    Row(scene, 1, Of(loader->Q));
    ChLoad load(loader);
    const int nx = load.LoadGetNumCoordsPosLevel(), nw = load.LoadGetNumCoordsVelLevel();
    ChState x(nx, nullptr), y(nx, nullptr), xn(nx, nullptr);
    ChStateDelta w(nw, nullptr), z(nw, nullptr), dw(nw, nullptr);
    load.LoadGetStateBlock_x(x);
    load.LoadGetStateBlock_w(w);
    for (int i = 0; i < nw; i++) dw(i) = 0.013 * (i % 5 - 1.7), z(i) = w(i) + 0.2 * (i % 3) - 0.1;
    load.LoadStateIncrement(x, dw, y);
    Vec s = Of(D(y)), s2 = Of(D(z));
    s.insert(s.end(), s2.begin(), s2.end());
    Row(scene, 2, s);
    loader->ComputeQ(&y, &z);
    Row(scene, 3, Of(loader->Q));
    Vec c = {double(nx), double(nw), double(load.LoadGetNumFieldCoords()), double(l->GetNumSubBlocks()), double(load.IsStiff()),
             double(load.SupportsCheckpoint()), density};
    bool all = true;
    for (unsigned i = 0; i < l->GetNumSubBlocks(); i++) {
        c.push_back(l->GetSubBlockOffset(i)), c.push_back(l->GetSubBlockSize(i)), c.push_back(l->IsSubBlockActive(i));
        all = all && l->IsSubBlockActive(i);
    }
    Row(scene, 4, c);
    load.CreateJacobianMatrices();
    load.ComputeJacobian(&x, &w);
    Row(scene, 5, Of(load.GetJacobians()->K));
    Row(scene, 6, Of(load.GetJacobians()->R));
    Row(scene, 7, Of(loader->Q));
    load.ComputeQ(&x, &w);
    MassRows(scene, load, all);
    load.LoadKRMMatrices(0.9, -0.4, 1.3);
    Row(scene, 11, Of(load.GetJacobians()->KRM.GetMatrix()));
    for (int i = 0; i < nw; i++) dw(i) = 0.01 * (i + 1) * (i % 2 ? -1 : 1);
    xn = x;
    load.LoadStateIncrement(x, dw, xn);
    Row(scene, 12, Of(D(xn)));
    s = Of(D(x)), s2 = Of(D(w));
    s.insert(s.end(), s2.begin(), s2.end());
    Row(scene, 13, s);
    load.Update(0.0, UpdateFlags::UPDATE_ALL);
    Row(scene, 14, Of(loader->Q));
    scene++;
}

static void Put(Vec& r, const V& v) { r.push_back(v.x()), r.push_back(v.y()), r.push_back(v.z()); }

struct Mixed : ChLoadCustomMultiple {
    Mixed(std::shared_ptr<ChBody> a, std::shared_ptr<ChBody> b) : ChLoadCustomMultiple(a, b) {}
    Mixed* Clone() const override { return new Mixed(*this); }
    void ComputeQ(ChState*, ChStateDelta*) override { for (int i = 0; i < load_Q.size(); i++) load_Q(i) = i + 1; }
    void ComputeJacobian(ChState*, ChStateDelta*) override {
        auto& M = m_jacobians->M;
        for (int i = 0; i < M.rows(); i++)
            for (int j = 0; j < M.cols(); j++) M(i, j) = 1 + i + 0.1 * j;
    }
    bool IsStiff() override { return true; }
};
struct Single : ChLoadCustom {
    Single(std::shared_ptr<ChLoadable> a) : ChLoadCustom(a) {}
    Single* Clone() const override { return new Single(*this); }
    void ComputeQ(ChState*, ChStateDelta*) override { for (int i = 0; i < load_Q.size(); i++) load_Q(i) = i + 1; }
    void ComputeJacobian(ChState*, ChStateDelta*) override {
        auto& M = m_jacobians->M;
        for (int i = 0; i < M.rows(); i++)
            for (int j = 0; j < M.cols(); j++) M(i, j) = 1 + i + 0.1 * j;
    }
    bool IsStiff() override { return true; }
};

int main(int argc, char** argv) {
    compiled = argc < 2;
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto Xyz = [&](V p) {
        auto n = chrono_types::make_shared<ChNodeFEAxyz>(p);
        mesh->AddNode(n);
        return n;
    };
    // The elements at their reference positions.
    std::shared_ptr<ChNodeFEAxyzD> cn[2];
    const V cable_ref[2] = {V(0.1, 0.2, -0.1), V(1.3, 0.5, 0.2)};
    for (int i = 0; i < 2; i++) {
        cn[i] = chrono_types::make_shared<ChNodeFEAxyzD>(cable_ref[i], (cable_ref[1] - cable_ref[0]).GetNormalized());
        mesh->AddNode(cn[i]);
    }
    auto section = chrono_types::make_shared<ChBeamSectionCableANCF>();
    section->SetArea(0.02);
    section->SetInertia(1e-4);
    section->SetDensity(700);
    auto cable = chrono_types::make_shared<ChElementCableANCF>();
    cable->SetNodes(cn[0], cn[1]);
    cable->SetSection(section);
    mesh->AddElement(cable);
    auto material = chrono_types::make_shared<ChContinuumElastic>(1e5, 0.3, 900);
    const V hex_ref[8] = {V(0, 0, 0), V(1.1, 0, 0), V(1.2, 0.9, 0.1), V(0, 1, 0), V(0, 0.1, 1.3), V(1, 0, 1.2), V(1.1, 1, 1.4), V(-0.1, 0.9, 1.2)};
    std::vector<std::shared_ptr<ChNodeFEAxyz>> hn, tn, sn;
    for (auto& p : hex_ref) hn.push_back(Xyz(p));
    auto hexa = chrono_types::make_shared<ChElementHexaCorot_8>();
    hexa->SetNodes(hn[0], hn[1], hn[2], hn[3], hn[4], hn[5], hn[6], hn[7]);
    hexa->SetMaterial(material);
    mesh->AddElement(hexa);
    const V tet_ref[4] = {V(0.1, -0.2, 0.3), V(1.2, 0.1, -0.1), V(0.2, 1.1, 0.2), V(0.3, 0.2, 1.4)};
    for (auto& p : tet_ref) tn.push_back(Xyz(p));
    auto tetra = chrono_types::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(tn[0], tn[1], tn[2], tn[3]);
    tetra->SetMaterial(material);
    mesh->AddElement(tetra);
    // A shell without its second neighbour.
    const V bst_ref[5] = {V(0, 0, 0), V(1, 0, 0.05), V(0.3, 0.9, 0), V(1.2, 0.8, 0.1), V(0.5, -0.7, 0.05)};
    for (auto& p : bst_ref) sn.push_back(Xyz(p));
    auto kirchhoff = chrono_types::make_shared<ChMaterialShellKirchhoff>(chrono_types::make_shared<ChElasticityKirchhoffIsothropic>(70, 0.3));
    kirchhoff->SetDensity(1200);
    auto shell = chrono_types::make_shared<ChElementShellBST>();
    shell->SetNodes(sn[0], sn[1], sn[2], sn[3], nullptr, sn[4]);
    shell->AddLayer(0.05, 0, kirchhoff);
    mesh->AddElement(shell);
    auto point = Xyz(V(0.4, -0.3, 0.9));
    auto slope = chrono_types::make_shared<ChNodeFEAxyzD>(V(-0.4, 0.7, 0.2), V(0.6, 0, 0.8));
    mesh->AddNode(slope);
    sys.Add(mesh);
    std::shared_ptr<ChBody> b[2];
    for (int i = 0; i < 2; i++) {
        b[i] = chrono_types::make_shared<ChBody>();
        b[i]->SetPos(V(0.1, 0.2, 0.3) * (1 + i));
        b[i]->SetRot(QuatFromAngleAxis(0.7 - 0.3 * i, V(1, 2, 3 - 4 * i).GetNormalized()));
        b[i]->SetPosDt(V(0.5, -0.2, 0.1) * (1 - 0.7 * i));
        b[i]->SetAngVelLocal(V(1.5, -0.7, 2.2) * (1 + 0.4 * i));
        sys.AddBody(b[i]);
    }
    sys.Setup();
    sys.Update();
    // Move the nodes, and give them shuffled offsets.
    int moved = 0;
    auto Move = [&](ChNodeFEAxyz& n, int offset) {
        moved++;
        n.SetPos(n.GetPos() + V(0.03 * (moved % 4) - 0.04, 0.02 * (moved % 3), -0.015 * (moved % 5)));
        n.SetPosDt(V(0.1 * (moved % 7), 0.3 - 0.05 * (moved % 6), -0.2 + 0.1 * (moved % 4)));
        n.NodeSetOffsetVelLevel(offset);
    };
    for (int i = 0; i < 2; i++) {
        Move(*cn[i], 20 - 13 * i);
        cn[i]->SetSlope1(cn[i]->GetSlope1() + V(0.05, -0.1 * i, 0.07));
        cn[i]->SetSlope1Dt(V(0.2 - 0.3 * i, 0.1, -0.4));
    }
    for (int i = 0; i < 8; i++) Move(*hn[i], 3 * ((i * 3) % 8) + 2);
    for (int i = 0; i < 4; i++) Move(*tn[i], 40 - 5 * i);
    for (int i = 0; i < 5; i++) Move(*sn[i], 11 + 4 * i);
    Move(*point, 33);
    Move(*slope, 50);
    slope->SetSlope1Dt(V(0.3, -0.2, 0.6));

    auto Nodes = [&](double kind, double density, double size, double mask, std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes, const V* ref) {
        Vec r = {kind, density, size, mask};
        for (size_t i = 0; i < nodes.size(); i++) {
            auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(nodes[i]);
            Put(r, nodes[i]->GetPos());
            if (d) Put(r, d->GetSlope1());
            Put(r, nodes[i]->GetPosDt());
            if (d) Put(r, d->GetSlope1Dt());
            Put(r, ref ? ref[i] : nodes[i]->GetPos());
            r.push_back(nodes[i]->NodeGetOffsetVelLevel()), r.push_back(!nodes[i]->IsFixed());
        }
        return r;
    };
    auto Cable = [&] { return Nodes(1, 700, 0.02, 0, {cn[0], cn[1]}, cable_ref); };
    auto Hexa = [&] { return Nodes(2, 900, 0, 0, hn, hex_ref); };
    auto Tetra = [&] { return Nodes(4, 900, 0, 0, tn, tet_ref); };
    auto Shell = [&] { return Nodes(6, 1200, 0.05, 5, sn, bst_ref); };
    auto Body = [&](int i) {
        Vec r = {0, 0, 0, 0};
        ChState x(7, nullptr);
        ChStateDelta w(6, nullptr);
        ChLoadable& l = *b[i];
        l.LoadableGetStateBlockPosLevel(0, x);
        l.LoadableGetStateBlockVelLevel(0, w);
        for (int k = 0; k < 7; k++) r.push_back(x(k));
        for (int k = 0; k < 6; k++) r.push_back(w(k));
        for (int k = 0; k < 6; k++) r.push_back(0);
        r.push_back(l.GetSubBlockOffset(0)), r.push_back(l.IsSubBlockActive(0));
        return r;
    };
    auto With = [](Vec r, double rule, double p, double q, double s, const Law& law) {
        r.push_back(rule), r.push_back(p), r.push_back(q), r.push_back(s);
        law.Put(r);
        return r;
    };
    const Law plain(1, 0, 0, false), stiff(2.5, 30, 4, true);

    auto Prism = [&](int nu, int nw, const Law& law) {
        Hooks(With(Shell(), 4, nu, 1, nw, law), std::make_shared<UVWDist>(shell, law, nu, 1, nw), shell->GetDensity());
    };
    if (!compiled) {
        // Only the triangle prism, with the thickness roots.
        scene = 50;
        for (int nu = 1; nu <= 5; nu++) Prism(nu, nu > 3 ? nu + 3 : 4 - nu, nu % 2 ? plain : stiff);
        return 0;
    }
    // U: the cable.
    for (int nu : {1, 2, 3, 6, 10}) Hooks(With(Cable(), 0, nu, 1, 1, nu == 3 ? stiff : plain), std::make_shared<UDist>(cable, nu == 3 ? stiff : plain, nu), 0);
    {
        auto a = std::make_shared<UAtom>(cable, stiff);
        a->SetApplication(0.35);
        Hooks(With(Cable(), 1, 0.35, 0, 0, stiff), a, 0);
        Hooks(With(Cable(), 1, 0, 0, 0, plain), std::make_shared<UAtom>(cable, plain), 0);
    }
    Hooks(With(Cable(), 4, 3, 2, 4, stiff), std::make_shared<UVWDist>(cable, stiff, 3, 2, 4), cable->GetDensity());
    // UV: the faces and the shell.
    for (int id : {0, 4}) {
        auto face = std::make_shared<ChHexahedronFace>(hexa, char(id));
        std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
        for (int i = 0; i < 4; i++) n.push_back(std::dynamic_pointer_cast<ChNodeFEAxyz>(face->GetNode(i)));
        auto r = Nodes(3, 0, 0, 0, n, nullptr);
        Hooks(With(r, 2, 2, 3, 1, stiff), std::make_shared<UVDist>(face, stiff, 2, 3), 0);
        auto a = std::make_shared<UVAtom>(face, plain);
        a->SetApplication(-0.4, 0.7);
        Hooks(With(r, 3, -0.4, 0.7, 0, plain), a, 0);
        auto f = std::make_shared<ChLoaderForceOnSurface>(face);
        f->SetForce(V(3, -4, 5.5));
        f->SetApplication(0.2, 0.1 * id);
        for (double x : {3.0, 0.2, 0.1 * id, 0.0, 1.0, 3.0, -4.0, 5.5}) r.push_back(x);
        Hooks(r, f, 0);
    }
    for (int nu = 1; nu <= 5; nu++) {
        auto face = std::make_shared<ChTetrahedronFace>(tetra, char(nu % 4));
        std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
        for (int i = 0; i < 3; i++) n.push_back(std::dynamic_pointer_cast<ChNodeFEAxyz>(face->GetNode(i)));
        Hooks(With(Nodes(5, 0, 0, 0, n, nullptr), 2, nu, 7, 1, nu == 4 ? stiff : plain), std::make_shared<UVDist>(face, nu == 4 ? stiff : plain, nu, 7), 0);
    }
    Hooks(With(Shell(), 2, 4, 1, 1, stiff), std::make_shared<UVDist>(shell, stiff, 4, 1), 0);
    // UVW: the volumes, the nodes and the body.
    Hooks(With(Hexa(), 4, 2, 3, 1, plain), std::make_shared<UVWDist>(hexa, plain, 2, 3, 1), hexa->GetDensity());
    Hooks(With(Hexa(), 4, 3, 2, 4, stiff), std::make_shared<UVWDist>(hexa, stiff, 3, 2, 4), hexa->GetDensity());
    Hooks(With(Hexa(), 5, 0.3, -0.6, 0.8, stiff), std::make_shared<UVWAtom>(hexa, stiff, 0.3, -0.6, 0.8), hexa->GetDensity());
    for (int nu = 1; nu <= 5; nu++)
        Hooks(With(Tetra(), 4, nu, 8, 9, nu == 2 ? stiff : plain), std::make_shared<UVWDist>(tetra, nu == 2 ? stiff : plain, nu, 8, 9), tetra->GetDensity());
    // The thickness order stays within the number of triangle points: the compiled loop reads past the table otherwise.
    for (int nu = 1; nu <= 5; nu++) Prism(nu, nu > 3 ? nu + 2 : nu, nu % 2 ? plain : stiff);
    auto Gravity = [&](Vec r, std::shared_ptr<ChLoadableUVW> l, int points, double density) {
        auto g = std::make_shared<ChLoaderGravity>(l, density);
        g->SetNumIntPoints(points);
        g->SetGravitationalAcceleration(V(0.4, -9.81, 1.2));
        for (double x : {4.0, double(points), double(points), double(points), 2.0, 0.4, -9.81, 1.2, density}) r.push_back(x);
        Hooks(r, g, l->GetDensity());
    };
    Gravity(Cable(), cable, 2, -1);
    Gravity(Shell(), shell, 1, -1);
    Gravity(Hexa(), hexa, 2, 350);
    Hooks(With(Nodes(7, 0, 0, 0, {point}, nullptr), 5, 0.3, 0.1, -0.2, stiff), std::make_shared<UVWAtom>(point, stiff, 0.3, 0.1, -0.2), point->GetDensity());
    Hooks(With(Nodes(8, 0, 0, 0, {slope}, nullptr), 5, 0, 0, 0, stiff), std::make_shared<UVWAtom>(slope, stiff, 0, 0, 0), slope->GetDensity());
    Hooks(With(Body(0), 5, 0.6, -0.4, 1.1, stiff), std::make_shared<UVWAtom>(b[0], stiff, 0.6, -0.4, 1.1), 0);
    Hooks(With(Body(1), 5, -0.2, 0.9, 0.3, plain), std::make_shared<UVWAtom>(b[1], plain, -0.2, 0.9, 0.3), 0);
    // An inactive block ahead of active ones.
    cn[0]->SetFixed(true);
    hn[1]->SetFixed(true), hn[4]->SetFixed(true);
    Hooks(With(Cable(), 0, 4, 1, 1, stiff), std::make_shared<UDist>(cable, stiff, 4), 0);
    Hooks(With(Hexa(), 4, 2, 2, 2, plain), std::make_shared<UVWDist>(hexa, plain, 2, 2, 2), hexa->GetDensity());

    auto Custom = [&](int id, ChLoadBase& load) {
        load.CreateJacobianMatrices();
        load.Update(0.0, UpdateFlags::UPDATE_ALL);
        MassRows(id, load, true);
    };
    Single single(cable);
    Custom(101, single);
    // The bodies alone in a system of their own, for the offsets 0 and 6.
    for (bool fixed : {true, false}) {
        ChSystemNSC own;
        std::shared_ptr<ChBody> c[2];
        for (auto& body : c) body = chrono_types::make_shared<ChBody>(), own.AddBody(body);
        own.Setup();
        c[0]->SetFixed(fixed);
        Mixed mixed(c[0], c[1]);
        Custom(fixed ? 100 : 102, mixed);
    }
}
CPP
sed 's/Vlroots\[iw\]/Wlroots[iw]/g' "$root/src/chrono/physics/ChLoaderUVW.cpp" > "$tmp/ChLoaderUVW.cpp"
if [ "$(grep -c 'Wlroots\[iw\]' "$tmp/ChLoaderUVW.cpp")" != 4 ]; then
    echo "ChLoaderUVW.cpp changed" >&2
    exit 1
fi
flags=(-std=c++17 -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen")
"${CXX:-$compiler}" "${flags[@]}" -c "$tmp/loaders.cpp" -o "$tmp/loaders.o" &
"${CXX:-$compiler}" "${flags[@]}" -c "$tmp/ChLoaderUVW.cpp" -o "$tmp/uvw.o"
wait $!
link=(-L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core)
"${CXX:-$compiler}" "$tmp/loaders.o" "${link[@]}" -o "$tmp/compiled"
"${CXX:-$compiler}" "$tmp/loaders.o" "$tmp/uvw.o" "${link[@]}" -o "$tmp/documented"
"$tmp/compiled" > "$out/cpp.csv"
"$tmp/documented" documented >> "$out/cpp.csv"
