#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-elements.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: the queries of the field
# elements of chrono/fea/multiphysics on a distorted tetrahedron and a
# distorted hexahedron (node positions in the generator below).
#  0, element (1 tetrahedron, 2 hexahedron), GetSpatialDimensions,
#     GetManifoldDimensions, GetNumNodes, GetNumFaces,
#     IsTetrahedronIntegrationCompatible, IsTrianglePrismIntegrationCompatible,
#     GetQuadratureOrder, then GetNode (GetTetrahedronNode or
#     GetHexahedronNode) x, y, z of each node, after Update and SetupInitial
#  1, element, face, u, v, GetSpatialDimensions, GetManifoldDimensions,
#     GetNumNodes, IsTriangleIntegrationCompatible, ComputeJ return, J
#     (9, row-major), ComputeNormal (3), ComputeN (3 or 4), the GetNode
#     positions of the face (3 per node), then 1 for each of ComputedNde,
#     ComputeJinv, GetNumQuadraturePointsForOrder and GetMaterialPointWeight
#     that throws (0 if it returns)
#  2, case (1 line, 2 triangle), the fallback ComputeJ of
#     ChFieldElementLine or ChFieldElementSurface on a two-node line or a
#     three-node triangle defined below at eta (0.3, 0.2):
#     GetManifoldDimensions, return, J (9)
#  3, element, loadable (1 volume of the element, 2 surface of its face 1),
#     GetLoadableNumCoordsPosLevel, GetLoadableNumCoordsVelLevel,
#     GetNumFieldCoords, GetDensity (volume; nan for the surface),
#     IsTetrahedronIntegrationNeeded, IsTrianglePrismIntegrationNeeded (0 for
#     the surface, which has neither), IsTriangleIntegrationNeeded (0 for the
#     volume), the size of LoadableGetVariables, GetNumFieldCoords, then
#     LoadableGetStateBlockPosLevel and LoadableGetStateBlockVelLevel at
#     offset 1 of a vector of 1 + n + 1 values starting at −1, and
#     LoadableStateIncrement at offsets 2 and 1 (x = 0.5 i, Dv = 1 − i over
#     the element block, x_new 0) over 2 + n values, on a ChFieldDisplacement3D
#     whose node k has State = k + j/10 and StateDt = −k + j
#  4, the same columns as 3 for the surface wrapper held through a
#     ChLoadableUVwithField (abstract; the class Held below forwards its
#     queries to a ChFieldElementLoadableSurface on the stored field), made
#     with the displacement field and then given with SetField a
#     ChFieldTemperature whose node k has T = 300 + k (the StateDt of the field) and
#     State = k / 2
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/elements.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/fea/multiphysics/ChField.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8Face.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableVolume.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"

using namespace chrono;
using namespace chrono::fea;

using Node = std::shared_ptr<ChNodeFEAfieldXYZ>;

// A two-node line and a three-node triangle that keep the fallback ComputeJ.
class Line2 : public ChFieldElementLine {
  public:
    std::array<Node, 2> n;
    unsigned int GetNumNodes() override { return 2; }
    int GetSpatialDimensions() const override { return 3; }
    std::shared_ptr<ChNodeFEAbase> GetNode(unsigned int i) override { return n[i]; }
    void ComputeN(const ChVector3d eta, ChRowVectorDynamic<>& N) override {
        N(0) = (1 - eta.x()) / 2;
        N(1) = (1 + eta.x()) / 2;
    }
    void ComputedNde(const ChVector3d eta, ChMatrixDynamic<>& dNde) override {
        dNde(0, 0) = -0.5;
        dNde(0, 1) = 0.5;
    }
    int GetNumQuadraturePointsForOrder(const int order) const override { return 1; }
    void GetMaterialPointWeight(const int order, const int i, double& weight, ChVector3d& coords) const override {}
};

class Tri3 : public ChFieldElementSurface {
  public:
    std::array<Node, 3> n;
    unsigned int GetNumNodes() override { return 3; }
    int GetSpatialDimensions() const override { return 3; }
    std::shared_ptr<ChNodeFEAbase> GetNode(unsigned int i) override { return n[i]; }
    void ComputeN(const ChVector3d eta, ChRowVectorDynamic<>& N) override {}
    // The fallback sizes dNde with one row; this element resizes it to two.
    void ComputedNde(const ChVector3d eta, ChMatrixDynamic<>& dNde) override {
        dNde.resize(2, 3);
        dNde << -1, 1, 0, -1, 0, 1;
    }
    int GetNumQuadraturePointsForOrder(const int order) const override { return 1; }
    void GetMaterialPointWeight(const int order, const int i, double& weight, ChVector3d& coords) const override {}
    bool IsTriangleIntegrationCompatible() const override { return true; }
    ChVector3d ComputeNormal(const double U, const double V) override { return VECT_Z; }
};

void PutJ(const ChMatrix33d& J) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            std::cout << ',' << J(i, j);
}

void PutV(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

template <class F>
int Throws(F f) {
    try {
        f();
    } catch (const std::logic_error&) {
        return 1;
    }
    return 0;
}

void Face(int id, std::shared_ptr<ChFieldElementSurface> face, int fid, double u, double v) {
    ChMatrix33d J;
    double r = face->ComputeJ(ChVector3d(u, v, 0), J);
    std::cout << 1 << ',' << id << ',' << fid << ',' << u << ',' << v << ',' << face->GetSpatialDimensions() << ','
              << face->GetManifoldDimensions() << ',' << face->GetNumNodes() << ','
              << face->IsTriangleIntegrationCompatible() << ',' << r;
    PutJ(J);
    PutV(face->ComputeNormal(u, v));
    ChRowVectorDynamic<> N(face->GetNumNodes());
    face->ComputeN(ChVector3d(u, v, 0), N);
    for (int i = 0; i < N.size(); ++i)
        std::cout << ',' << N(i);
    for (unsigned int i = 0; i < face->GetNumNodes(); ++i)
        PutV(*std::static_pointer_cast<ChNodeFEAfieldXYZ>(face->GetNode(i)));
    ChMatrixDynamic<> dNde(2, face->GetNumNodes());
    ChMatrix33d Jinv;
    double w;
    ChVector3d c;
    std::cout << ',' << Throws([&] { face->ComputedNde(ChVector3d(u, v, 0), dNde); }) << ','
              << Throws([&] { face->ComputeJinv(ChVector3d(u, v, 0), Jinv); }) << ','
              << Throws([&] { face->GetNumQuadraturePointsForOrder(1); }) << ','
              << Throws([&] { face->GetMaterialPointWeight(1, 0, w, c); }) << '\n';
}

// ChLoadableUVwithField stores a field and nothing reads it: Held asks the
// surface wrapper of its face on the stored field.
class Held : public ChLoadableUVwithField {
  public:
    std::shared_ptr<ChFieldElementSurface> face;
    Held(std::shared_ptr<ChFieldElementSurface> f, std::shared_ptr<ChFieldBase> field)
        : ChLoadableUVwithField(field), face(f) {}
    ChFieldElementLoadableSurface on() { return ChFieldElementLoadableSurface(face, m_field); }
    unsigned int GetLoadableNumCoordsPosLevel() override { return on().GetLoadableNumCoordsPosLevel(); }
    unsigned int GetLoadableNumCoordsVelLevel() override { return on().GetLoadableNumCoordsVelLevel(); }
    void LoadableGetStateBlockPosLevel(int o, ChState& x) override { on().LoadableGetStateBlockPosLevel(o, x); }
    void LoadableGetStateBlockVelLevel(int o, ChStateDelta& w) override { on().LoadableGetStateBlockVelLevel(o, w); }
    void LoadableStateIncrement(const unsigned int ox, ChState& xn, const ChState& x, const unsigned int ov,
                                const ChStateDelta& dv) override {
        on().LoadableStateIncrement(ox, xn, x, ov, dv);
    }
    unsigned int GetNumFieldCoords() override { return on().GetNumFieldCoords(); }
    unsigned int GetNumSubBlocks() override { return on().GetNumSubBlocks(); }
    unsigned int GetSubBlockOffset(unsigned int b) override { return on().GetSubBlockOffset(b); }
    unsigned int GetSubBlockSize(unsigned int b) override { return on().GetSubBlockSize(b); }
    bool IsSubBlockActive(unsigned int b) const override { return const_cast<Held*>(this)->on().IsSubBlockActive(b); }
    void LoadableGetVariables(std::vector<ChVariables*>& v) override { on().LoadableGetVariables(v); }
    void ComputeNF(const double U, const double V, ChVectorDynamic<>& Qi, double& detJ, const ChVectorDynamic<>& F,
                   ChVectorDynamic<>* x, ChVectorDynamic<>* w) override {
        on().ComputeNF(U, V, Qi, detJ, F, x, w);
    }
    ChVector3d ComputeNormal(const double U, const double V) override { return on().ComputeNormal(U, V); }
    bool IsTriangleIntegrationNeeded() override { return on().IsTriangleIntegrationNeeded(); }
};

template <class L>
void Loadable(int row, int id, int kind, L& l, double density, bool tet, bool prism, bool tri) {
    unsigned int n = l.GetLoadableNumCoordsPosLevel();
    std::vector<ChVariables*> vars;
    l.LoadableGetVariables(vars);
    std::cout << row << ',' << id << ',' << kind << ',' << n << ',' << l.GetLoadableNumCoordsVelLevel() << ','
              << density << ',' << tet << ',' << prism << ',' << tri << ',' << vars.size() << ','
              << l.GetNumFieldCoords();
    ChState x(n + 2, nullptr);
    ChStateDelta v(n + 2, nullptr);
    x.setConstant(-1);
    v.setConstant(-1);
    l.LoadableGetStateBlockPosLevel(1, x);
    l.LoadableGetStateBlockVelLevel(1, v);
    for (unsigned int i = 0; i < n + 2; ++i)
        std::cout << ',' << x(i);
    for (unsigned int i = 0; i < n + 2; ++i)
        std::cout << ',' << v(i);
    ChState xa(n + 2, nullptr), xn(n + 2, nullptr);
    ChStateDelta dv(n + 2, nullptr);
    xa.setConstant(0);
    xn.setConstant(0);
    dv.setConstant(0);
    for (unsigned int i = 0; i < n; ++i) {
        xa(2 + i) = 0.5 * i;
        dv(1 + i) = 1.0 - i;
    }
    l.LoadableStateIncrement(2, xn, xa, 1, dv);
    for (unsigned int i = 0; i < n + 2; ++i)
        std::cout << ',' << xn(i);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<ChVector3d> tx = {{0.1, 0, 0}, {1.2, 0.1, -0.1}, {0.2, 0.9, 0.1}, {-0.1, 0.2, 1.1}};
    std::vector<ChVector3d> hx = {{-1, -1, -1}, {1.1, -0.9, -1}, {1, 1.2, -0.9}, {-1, 1, -1.1},
                                  {-0.9, -1, 1},  {1, -1.1, 1.2}, {1.2, 1, 1},   {-1, 0.9, 1}};
    std::vector<Node> tn, hn;
    for (auto& p : tx)
        tn.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(p));
    for (auto& p : hx)
        hn.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(p));
    auto tet = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    tet->SetNodes(tn[0], tn[1], tn[2], tn[3]);
    auto hex = chrono_types::make_shared<ChFieldElementHexahedron8>();
    hex->SetNodes({hn[0], hn[1], hn[2], hn[3], hn[4], hn[5], hn[6], hn[7]});
    tet->Update();
    std::static_pointer_cast<ChFieldElement>(tet)->SetupInitial(nullptr);
    hex->Update();
    std::static_pointer_cast<ChFieldElement>(hex)->SetupInitial(nullptr);
    std::cout << 0 << ',' << 1 << ',' << tet->GetSpatialDimensions() << ',' << tet->GetManifoldDimensions() << ','
              << tet->GetNumNodes() << ',' << tet->GetNumFaces() << ',' << tet->IsTetrahedronIntegrationCompatible()
              << ',' << tet->IsTrianglePrismIntegrationCompatible() << ',' << tet->GetQuadratureOrder();
    for (int i = 0; i < 4; ++i)
        PutV(*tet->GetTetrahedronNode(i));
    std::cout << '\n';
    std::cout << 0 << ',' << 2 << ',' << hex->GetSpatialDimensions() << ',' << hex->GetManifoldDimensions() << ','
              << hex->GetNumNodes() << ',' << hex->GetNumFaces() << ',' << hex->IsTetrahedronIntegrationCompatible()
              << ',' << hex->IsTrianglePrismIntegrationCompatible() << ',' << hex->GetQuadratureOrder();
    for (int i = 0; i < 8; ++i)
        PutV(*hex->GetHexahedronNode(i));
    std::cout << '\n';
    for (int f = 0; f < 4; ++f)
        Face(1, tet->BuildFace(f, tet), f, 0.2, 0.3);
    for (int f = 0; f < 6; ++f) {
        Face(2, hex->BuildFace(f, hex), f, -0.3, 0.6);
        Face(2, hex->BuildFace(f, hex), f, 0.5, -0.8);
    }
    // Fallback Jacobians.
    Line2 line;
    line.n = {chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0.5, 1, -1)),
              chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(2, 1.5, 0))};
    ChMatrix33d J;
    double r = line.ComputeJ(ChVector3d(0.3, 0.2, 0), J);
    std::cout << 2 << ',' << 1 << ',' << line.GetManifoldDimensions() << ',' << r;
    PutJ(J);
    std::cout << '\n';
    Tri3 tri;
    tri.n = {chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, 0.5)),
             chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(2, 0.5, 0)),
             chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0.5, 1.5, 1))};
    r = tri.ComputeJ(ChVector3d(0.3, 0.2, 0), J);
    std::cout << 2 << ',' << 2 << ',' << tri.GetManifoldDimensions() << ',' << r;
    PutJ(J);
    std::cout << '\n';
    // Loadable wrappers on a displacement field.
    for (int id : {1, 2}) {
        auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
        auto& nodes = id == 1 ? tn : hn;
        for (size_t k = 0; k < nodes.size(); ++k) {
            field->AddNode(nodes[k]);
            for (int j = 0; j < 3; ++j) {
                field->GetNodeDataPointer(nodes[k])->State()(j) = k + j / 10.0;
                field->GetNodeDataPointer(nodes[k])->StateDt()(j) = -(double)k + j;
            }
        }
        std::shared_ptr<ChFieldElementVolume> element = id == 1 ? std::static_pointer_cast<ChFieldElementVolume>(tet)
                                                                : std::static_pointer_cast<ChFieldElementVolume>(hex);
        ChFieldElementLoadableVolume volume(element, field);
        Loadable(3, id, 1, volume, volume.GetDensity(), volume.IsTetrahedronIntegrationNeeded(),
                 volume.IsTrianglePrismIntegrationNeeded(), false);
        ChFieldElementLoadableSurface surface(element->BuildFace(1, element), field);
        Loadable(3, id, 2, surface, std::nan(""), false, false, surface.IsTriangleIntegrationNeeded());
        auto heat = chrono_types::make_shared<ChFieldTemperature>();
        for (size_t k = 0; k < nodes.size(); ++k) {
            heat->AddNode(nodes[k]);
            heat->NodeData(nodes[k]).T() = 300.0 + k;
            heat->GetNodeDataPointer(nodes[k])->State()(0) = 0.5 * k;
        }
        Held held(element->BuildFace(1, element), field);
        held.SetField(heat);
        Loadable(4, id, 2, held, std::nan(""), false, false, held.IsTriangleIntegrationNeeded());
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/elements.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/elements"
"$out/elements" > "$out/cpp.csv"
