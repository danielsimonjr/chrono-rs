#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-mesh.sh BUILD OUT (shared Chrono_core with FEA)
# ChFfrfReduction::Build (xyz and xyzrot boundaries) and BuildWithRotations of ChFfrfReduction.h on compiled meshes.
# Cases: 0 linear tetrahedra with nodal masses, a force on a boundary node and a load on another; 1 two quadratic
# tetrahedra; 2 two linear hexahedra; 3 one quadratic hexahedron; 4 a truss of ChElementBar given by its element
# matrices; 5 a frame of Euler beams between rotated nodes with nodal masses and inertias, translation boundaries;
# 6 the same frame with one boundary node of six coordinates, a torque on it and a load; 7 case 0 without modes and
# gravity shapes; 8 a straight chain of rectangular Euler beams with rotational boundaries.
# Headerless OUT/fea-ffrf-mesh.csv, 17 significant digits: case,code,values. Codes of the input: 0 nodes (18 each:
# rotational, position, rotation wxyz, mass, inertia 9), 1 solid elements (index, node count, nodes, E, nu, density),
# 2 element matrices (index, node a, node b, K 36, M 36), 3 beams (index, node a, node b, up), 4 boundary, 5 settings
# (modes, gravity, rotations). Codes of the result: 6 reference center, 7 reference positions, 8 reference rotations,
# 9 offsets, 10 counts, 11 eigenvalues, 12 M and 13 K (row, column, value), 14 Psi, 15 Mbar, 16 Kbar, 17 Gamma, 18 M0,
# 19 C and 20 H (cases 0 and 6), 21 boundary reference, 22 boundary rotations, 23 surface, 24 solid recovery (index, nodes, stress 72),
# 25 beam recovery (index, nodes, reference rotation, stiffness 144).
# OUT/fea-ffrf-mesh.txt: one rejection per line, "label<TAB>what()" of the compiled exception.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-mesh.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/mesh.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementHexaCorot_20.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"
#include "chrono/fea/ChLoadsBeam.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;
using namespace chrono::fea;
using Points = std::vector<std::shared_ptr<ChNodeFEAxyz>>;
using Frames = std::vector<std::shared_ptr<ChNodeFEAxyzrot>>;

std::ofstream text;

void Put(int c, int code, const std::vector<double>& v) {
    std::cout << c << ',' << code;
    for (double x : v)
        std::cout << ',' << x;
    std::cout << '\n';
}
template <class M>
std::vector<double> Flat(const M& m) {
    std::vector<double> v;
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j)
            v.push_back(m(i, j));
    return v;
}
void Add(std::vector<double>& v, const std::vector<double>& w) { v.insert(v.end(), w.begin(), w.end()); }
std::vector<double> Quat(const ChQuaternion<>& q) { return {q.e0(), q.e1(), q.e2(), q.e3()}; }
std::vector<double> Sparse(const ChSparseMatrix& a) {
    std::vector<double> v;
    for (int o = 0; o < a.outerSize(); ++o)
        for (ChSparseMatrix::InnerIterator e(a, o); e; ++e)
            Add(v, {double(e.row()), double(e.col()), e.value()});
    return v;
}

// A bar whose matrices or force can be spoiled.
struct Spoiled : ChElementBar {
    double force = 0, stiffness = 0;
    void ComputeInternalForces(ChVectorDynamic<>& f) override {
        ChElementBar::ComputeInternalForces(f);
        f[0] += force;
    }
    void ComputeKRMmatricesGlobal(ChMatrixRef h, double k, double r, double m) override {
        ChElementBar::ComputeKRMmatricesGlobal(h, k, r, m);
        h(1, 1) += k * stiffness;
    }
};

struct Model {
    ChSystemSMC sys;
    std::shared_ptr<ChMesh> mesh = chrono_types::make_shared<ChMesh>();
    Points points;
    Frames frames;
    std::vector<std::vector<double>> elements;  // code, then the row of the input
    std::map<ChNodeFEAbase*, int> index;
    std::vector<int> List(std::shared_ptr<ChElementBase> e) {
        std::vector<int> ids;
        for (unsigned i = 0; i < e->GetNumNodes(); ++i)
            ids.push_back(index.at(e->GetNode(i).get()));
        return ids;
    }
    void Point(const ChVector3d& p, double mass = 0) {
        points.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        points.back()->SetMass(mass);
        index[points.back().get()] = int(index.size());
        mesh->AddNode(points.back());
    }
    void Frame(const ChVector3d& p, const ChQuaternion<>& q, double mass, const ChMatrix33<>& j) {
        frames.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p, q)));
        frames.back()->SetMass(mass);
        frames.back()->GetInertia() = j;
        index[frames.back().get()] = int(index.size());
        mesh->AddNode(frames.back());
    }
    template <class E>
    void Solid(const std::vector<int>& n, double young, double nu, double rho) {
        auto e = chrono_types::make_shared<E>();
        if constexpr (std::is_same_v<E, ChElementTetraCorot_4>)
            e->SetNodes(points[n[0]], points[n[1]], points[n[2]], points[n[3]]);
        else if constexpr (std::is_same_v<E, ChElementTetraCorot_10>)
            e->SetNodes(points[n[0]], points[n[1]], points[n[2]], points[n[3]], points[n[4]], points[n[5]], points[n[6]], points[n[7]], points[n[8]], points[n[9]]);
        else if constexpr (std::is_same_v<E, ChElementHexaCorot_8>)
            e->SetNodes(points[n[0]], points[n[1]], points[n[2]], points[n[3]], points[n[4]], points[n[5]], points[n[6]], points[n[7]]);
        else
            e->SetNodes(points[n[0]], points[n[1]], points[n[2]], points[n[3]], points[n[4]], points[n[5]], points[n[6]], points[n[7]], points[n[8]], points[n[9]],
                        points[n[10]], points[n[11]], points[n[12]], points[n[13]], points[n[14]], points[n[15]], points[n[16]], points[n[17]], points[n[18]], points[n[19]]);
        e->SetMaterial(chrono_types::make_shared<ChContinuumElastic>(young, nu, rho));
        std::vector<double> row{1, double(mesh->GetNumElements()), double(n.size())};
        for (int i : n)
            row.push_back(i);
        Add(row, {young, nu, rho});
        elements.push_back(row);
        mesh->AddElement(e);
    }
    std::shared_ptr<Spoiled> Bar(int a, int b) {
        auto e = chrono_types::make_shared<Spoiled>();
        e->SetNodes(points[a], points[b]);
        e->SetArea(3e-4);
        e->SetYoungModulus(2e8);
        e->SetDensity(2700);
        mesh->AddElement(e);
        return e;
    }
    void Beam(std::shared_ptr<ChBeamSectionEuler> section, int a, int b, const ChVector3d& up) {
        elements.push_back({3, double(mesh->GetNumElements()), double(a), double(b), up.x(), up.y(), up.z()});
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 1, frames[a], frames[b], up);
    }
    void Setup() {
        sys.Add(mesh);
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    }
    // Setup at the present poses, which are the reference ones.
    void Print(int c) {
        std::vector<double> v;
        for (auto& base : mesh->GetNodes()) {
            if (auto p = std::dynamic_pointer_cast<ChNodeFEAxyz>(base)) {
                Add(v, {0, p->GetX0().x(), p->GetX0().y(), p->GetX0().z(), 1, 0, 0, 0, p->GetMass()});
                Add(v, std::vector<double>(9, 0));
            } else {
                auto f = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(base);
                auto x = f->GetX0().GetPos();
                Add(v, {1, x.x(), x.y(), x.z()});
                Add(v, Quat(f->GetX0().GetRot()));
                Add(v, {f->GetMass()});
                Add(v, Flat(f->GetInertia()));
            }
        }
        Put(c, 0, v);
        for (auto& e : elements)
            Put(c, int(e[0]), std::vector<double>(e.begin() + 1, e.end()));
        for (unsigned i = 0; i < mesh->GetNumElements(); ++i)
            if (auto bar = std::dynamic_pointer_cast<ChElementBar>(mesh->GetElement(i))) {
                ChVectorDynamic<> f(6);
                ChMatrixDynamic<> k(6, 6), m(6, 6);
                bar->ComputeInternalForces(f);
                bar->ComputeKRMmatricesGlobal(k, 1, 0, 0);
                bar->ComputeKRMmatricesGlobal(m, 0, 0, 1);
                auto n = List(bar);
                std::vector<double> row{double(i), double(n[0]), double(n[1])};
                Add(row, Flat(k));
                Add(row, Flat(m));
                Put(c, 2, row);
            }
    }
    ChFfrfReductionResult Run(const std::vector<int>& boundary, unsigned modes, bool gravity, bool rotations) {
        if (frames.empty()) {
            Points b;
            for (int i : boundary)
                b.push_back(i < 0 ? nullptr : points[i]);
            return ChFfrfReduction::Build(*mesh, b, modes, gravity);
        }
        Frames b;
        for (int i : boundary)
            b.push_back(frames[i]);
        return rotations ? ChFfrfReduction::BuildWithRotations(*mesh, b, modes, gravity) : ChFfrfReduction::Build(*mesh, b, modes, gravity);
    }
};

void Case(int c, Model& in, const std::vector<int>& boundary, unsigned modes, bool gravity, bool rotations) {
    in.Print(c);
    Put(c, 4, std::vector<double>(boundary.begin(), boundary.end()));
    Put(c, 5, {double(modes), double(gravity), double(rotations)});
    auto r = in.Run(boundary, modes, gravity, rotations);
    auto quats = [](const std::vector<ChQuaternion<>>& q) {
        std::vector<double> v;
        for (auto& x : q)
            Add(v, Quat(x));
        return v;
    };
    Put(c, 6, {r.reference_center.x(), r.reference_center.y(), r.reference_center.z()});
    Put(c, 7, Flat(r.reference_positions));
    Put(c, 8, quats(r.reference_rotations));
    Put(c, 9, std::vector<double>(r.node_dof_offsets.begin(), r.node_dof_offsets.end()));
    Put(c, 10, {double(r.num_requested_modes), double(r.num_dynamic_modes), double(r.num_gravity_shapes)});
    Put(c, 11, Flat(r.fixed_interface_eigenvalues));
    Put(c, 12, Sparse(r.M));
    Put(c, 13, Sparse(r.K));
    Put(c, 14, Flat(r.Psi));
    Put(c, 15, Flat(r.model.Mbar));
    Put(c, 16, Flat(r.model.Kbar));
    Put(c, 17, Flat(r.model.Gamma));
    Put(c, 18, Flat(r.model.M0));
    if (c == 0 || c == 6) {
        Put(c, 19, Flat(r.model.C));
        Put(c, 20, Flat(r.model.H));
    }
    Put(c, 21, Flat(r.model.boundary_reference));
    Put(c, 22, quats(r.model.boundary_rotations));
    std::vector<double> v;
    for (auto& f : r.surface)
        Add(v, {double(f[0]), double(f[1]), double(f[2])});
    Put(c, 23, v);
    for (auto& s : r.solid_recovery) {
        std::vector<double> row{double(s.element_index), double(s.nodes[0]), double(s.nodes[1]), double(s.nodes[2]), double(s.nodes[3])};
        Add(row, Flat(s.stress));
        Put(c, 24, row);
    }
    for (auto& b : r.beam_recovery) {
        std::vector<double> row{double(b.element_index), double(b.node_a), double(b.node_b)};
        Add(row, Quat(b.reference_rotation));
        Add(row, Flat(b.stiffness));
        Put(c, 25, row);
    }
}

ChVector3d Corner(int i, int j, int k) {
    const double n = i + 2 * j + 4 * k;
    return ChVector3d(1.3 * i + 0.05 * std::sin(1.1 * n), 0.9 * j + 0.04 * std::cos(0.7 * n), 0.7 * k + 0.03 * std::sin(0.3 * n + 1));
}

// Two cells of five tetrahedra; the second has the mirrored split, so that the faces between the cells match.
void Tets(Model& m) {
    for (int k = 0; k < 2; ++k)
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 3; ++i)
                m.Point(Corner(i, j, k), i == 2 ? 0.4 + 0.1 * j : 0.);
    auto id = [](int i, int j, int k) { return 6 * k + 3 * j + i; };
    for (int i = 0; i < 2; ++i) {
        std::vector<int> c{id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 1, 0), id(i, 1, 0), id(i, 0, 1), id(i + 1, 0, 1), id(i + 1, 1, 1), id(i, 1, 1)};
        const std::vector<std::vector<int>> split[2] = {{{0, 1, 3, 4}, {1, 2, 3, 6}, {1, 4, 5, 6}, {3, 6, 7, 4}, {1, 3, 4, 6}},
                                                        {{0, 1, 2, 5}, {0, 2, 3, 7}, {0, 5, 7, 4}, {2, 5, 6, 7}, {0, 2, 7, 5}}};
        for (auto& t : split[i])
            m.Solid<ChElementTetraCorot_4>({c[t[0]], c[t[1]], c[t[2]], c[t[3]]}, 2.1e5 * (1 + i), 0.27, 7.8e-1);
    }
}

void Truss(Model& m) {
    m.Point({0, 0, 0}, .3);
    m.Point({1, .1, 0}, .2);
    m.Point({.4, .9, .1});
    m.Point({.5, .3, .8}, .5);
    m.Point({1.3, 1.1, .9});
    const int bars[9][2] = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}, {4, 1}, {4, 2}, {4, 3}};
    for (auto& b : bars)
        m.Bar(b[0], b[1]);
}

std::shared_ptr<ChBeamSectionEuler> Generic(double my = 0) {
    auto s = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>(18000., 1.2, 1.35, 2.5, .37, .004, -.007, -.01, .003, 1.125, .0004, my, 0.);
    s->SetRayleighDamping(.004, .5);
    return s;
}

std::shared_ptr<ChBeamSectionEuler> Rectangle() {
    auto s = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(.04, .025, 2e7, 8e6, 1250.);
    return s;
}

// Three legs from a hub and a ring segment, between nodes of other orientations.
void Frame(Model& m, std::shared_ptr<ChBeamSectionEuler> section = Generic()) {
    ChMatrix33<> j;
    j << 3e-3, 2e-4, -1e-4, 2e-4, 2e-3, 3e-4, -1e-4, 3e-4, 4e-3;
    const ChQuaternion<> tilt = QuatFromAngleAxis(.2, ChVector3d(1, 2, -1).GetNormalized());
    m.Frame({0, 0, 0}, tilt, .3, j);
    m.Frame({.5, 0, .1}, QUNIT, 0, ChMatrix33<>(0.));
    m.Frame({-.1, .6, 0}, tilt, 0, ChMatrix33<>(0.));
    m.Frame({.1, -.2, .7}, QuatFromAngleZ(.5), .1, ChMatrix33<>(1e-3));
    m.Frame({.4, .5, .5}, QUNIT, 0, ChMatrix33<>(0.));
    const int beams[5][2] = {{0, 1}, {0, 2}, {0, 3}, {1, 4}, {2, 4}};
    for (auto& b : beams)
        m.Beam(section, b[0], b[1], ChVector3d(0, 0, 1) + (b[1] == 3 ? ChVector3d(0, 3, 0) : VNULL));
}

void Chain(Model& m) {
    // The nodes have a frame along the chain. Unequal lengths, since in a symmetric mode two nodes share the largest
    // entry, which fixes the sign of the mode, and rounding would choose it.
    const double at[4] = {0, .2, .45, .6};
    const ChVector3d a(.1, .2, -.1), d = ChVector3d(3, 2, 1).GetNormalized();
    ChMatrix33<> axes;
    axes.SetFromAxisX(d, VECT_Y);
    for (int i = 0; i < 4; ++i)
        m.Frame(a + d * at[i], axes.GetQuaternion(), 0, ChMatrix33<>(0.));
    for (int i = 0; i < 3; ++i)
        m.Beam(Rectangle(), i, i + 1, axes.GetAxisY());
}

void Reject(const std::string& label, const std::function<void(Model&)>& make, const std::function<void(Model&)>& edit, const std::vector<int>& boundary, unsigned modes = 0, bool rotations = false) {
    Model m;
    make(m);
    m.Setup();
    try {
        edit(m);
        m.Run(boundary, modes, false, rotations);
        text << label << "\tno exception\n";
    } catch (const std::exception& e) {
        text << label << '\t' << e.what() << '\n';
    }
}

template <class L, class... A>
void Load(Model& m, A&&... args) {
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    m.sys.Add(loads);
    loads->Add(chrono_types::make_shared<L>(args...));
}

int main() {
    std::cout << std::setprecision(17);
    text.open(OUT_TXT);
    {
        Model m;
        Tets(m);
        m.points[2]->SetForce({1, 2, 3});
        m.Setup();
        Load<ChLoadNodeXYZ>(m, m.points[9], ChVector3d(3, 0, 1));
        Case(0, m, {0, 2, 9, 10}, 4, true, false);
        Case(7, m, {9, 2, 0}, 0, false, false);
    }
    {
        Model m;
        const std::vector<ChVector3d> p{{0, 0, 0}, {1.1, .1, 0}, {.2, .9, .1}, {.1, .2, 1.2}, {1, 1.1, .9}};
        for (auto& x : p)
            m.Point(x);
        std::map<std::pair<int, int>, int> mid;
        auto middle = [&](int a, int b) {
            auto key = std::minmax(a, b);
            auto it = mid.find(key);
            if (it != mid.end())
                return it->second;
            m.Point((p[a] + p[b]) * .5);
            return mid[key] = int(m.points.size()) - 1;
        };
        const int t[2][4] = {{0, 1, 2, 3}, {1, 4, 2, 3}};
        for (auto& c : t)
            m.Solid<ChElementTetraCorot_10>({c[0], c[1], c[2], c[3], middle(c[0], c[1]), middle(c[1], c[2]), middle(c[2], c[0]), middle(c[0], c[3]), middle(c[1], c[3]), middle(c[2], c[3])},
                                            1.5e5, .3, .8);
        m.Setup();
        Case(1, m, {0, 1, 3, 4}, 3, true, false);
    }
    {
        Model m;
        for (int k = 0; k < 2; ++k)
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 3; ++i)
                    m.Point(Corner(i, j, k));
        for (int i = 0; i < 2; ++i)
            m.Solid<ChElementHexaCorot_8>({i, i + 1, i + 4, i + 3, i + 6, i + 7, i + 10, i + 9}, 1.5e5, .3, .8);
        m.Setup();
        Case(2, m, {0, 3, 6, 11}, 3, true, false);
    }
    {
        Model m;
        const double s[20][3] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}, {0, -1, -1}, {1, 0, -1},
                                 {0, 1, -1},   {-1, 0, -1}, {0, -1, 1}, {1, 0, 1}, {0, 1, 1}, {-1, 0, 1}, {-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
        for (auto& x : s)
            m.Point({.6 * x[0] + .05 * x[1], .4 * x[1], .3 * x[2] + .04 * x[0]});
        std::vector<int> n(20);
        for (int i = 0; i < 20; ++i)
            n[i] = i;
        m.Solid<ChElementHexaCorot_20>(n, 1.5e5, .3, .8);
        m.Setup();
        Case(3, m, {0, 1, 2, 7}, 2, true, false);
    }
    {
        Model m;
        Truss(m);
        m.Setup();
        Case(4, m, {0, 1, 2}, 2, true, false);
    }
    {
        Model m;
        Frame(m);
        m.Setup();
        Case(5, m, {1, 3, 4}, 4, true, false);
        m.frames[3]->SetTorque({.1, .2, .3});
        m.frames[3]->SetForce({1, 0, 0});
        Case(6, m, {3}, 3, true, true);
    }
    {
        Model m;
        Chain(m);
        m.Setup();
        Case(8, m, {0, 3}, 2, true, true);
    }
    auto none = [](Model&) {};
    auto frame = [](Model& m) { Frame(m); };
    Reject("few_boundary", Tets, none, {0, 2});
    Reject("no_rotational_boundary", frame, none, {}, 0, true);
    Reject("fixed_node", Tets, [](Model& m) { m.points[4]->SetFixed(true); }, {0, 2, 9});
    Reject("nonfinite_node", Tets, [](Model& m) { m.points[4]->SetPos({NAN, 0, 0}); }, {0, 2, 9});
    Reject("moved_node", Tets, [](Model& m) { m.points[4]->SetPos(m.points[4]->GetPos() + ChVector3d(1e-6, 0, 0)); }, {0, 2, 9});
    Reject("turned_node", frame, [](Model& m) { m.frames[2]->SetRot(m.frames[2]->GetRot() * QuatFromAngleX(1e-6)); }, {1, 3, 4});
    Reject("unlisted_node", Tets, [](Model& m) {
        auto e = chrono_types::make_shared<ChElementTetraCorot_4>();
        e->SetNodes(m.points[0], m.points[1], chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 5, 0)), m.points[7]);
        m.mesh->AddElement(e);
    }, {0, 2, 9});
    Reject("coordinates", [](Model& m) {
        Truss(m);
        auto a = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(3, 0, 0)), b = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(4, 0, 0));
        m.mesh->AddNode(a);
        m.mesh->AddNode(b);
        auto e = chrono_types::make_shared<ChElementCableANCF>();
        e->SetNodes(a, b);
        auto s = chrono_types::make_shared<ChBeamSectionCableANCF>();
        s->SetDiameter(.01);
        e->SetSection(s);
        m.mesh->AddElement(e);
    }, none, {0, 1, 2});
    Reject("reference_force", Truss, [](Model& m) { std::dynamic_pointer_cast<Spoiled>(m.mesh->GetElement(4))->force = .5; }, {0, 1, 2});
    Reject("nonfinite_operators", Truss, [](Model& m) { std::dynamic_pointer_cast<Spoiled>(m.mesh->GetElement(4))->stiffness = INFINITY; }, {0, 1, 2});
    Reject("element_rigid", Truss, [](Model& m) { std::dynamic_pointer_cast<Spoiled>(m.mesh->GetElement(3))->stiffness = 7; }, {0, 1, 2});
    Reject("offset_mass", [](Model& m) { Frame(m, Generic(.007)); }, none, {1, 3, 4});
    Reject("boundary_null", Tets, none, {0, 2, -1});
    Reject("boundary_duplicate", Tets, none, {0, 2, 9, 2});
    Reject("applied_force", Tets, [](Model& m) { m.points[4]->SetForce({0, 1, 0}); }, {0, 2, 9});
    Reject("applied_frame_force", frame, [](Model& m) { m.frames[2]->SetForce({0, 1, 0}); }, {1, 3, 4});
    Reject("applied_torque", frame, [](Model& m) { m.frames[2]->SetTorque({0, 1, 0}); }, {1, 3, 4});
    Reject("applied_boundary_torque", frame, [](Model& m) { m.frames[3]->SetTorque({0, 1, 0}); }, {1, 3, 4});
    Reject("applied_boundary_force", frame, [](Model& m) { m.frames[3]->SetForce({0, 1, 0}); }, {1, 3, 4});
    Reject("load", Tets, [](Model& m) {
        auto loads = chrono_types::make_shared<ChLoadContainer>();
        m.sys.Add(loads);
        loads->Add(chrono_types::make_shared<ChLoadNodeXYZ>(m.points[0], VNULL));
        loads->Add(chrono_types::make_shared<ChLoadNodeXYZ>(m.points[5], VNULL));
    }, {0, 2, 9});
    Reject("load_on_rotations", frame, [](Model& m) {
        Load<ChLoadBeamWrench>(m, std::dynamic_pointer_cast<ChLoadableU>(m.mesh->GetElement(3)));
    }, {1, 3, 4});
    Reject("contact", Tets, [](Model& m) {
        auto cloud = chrono_types::make_shared<ChContactSurfaceNodeCloud>(chrono_types::make_shared<ChContactMaterialSMC>());
        m.mesh->AddContactSurface(chrono_types::make_shared<ChContactSurfaceNodeCloud>(chrono_types::make_shared<ChContactMaterialSMC>()));
        m.mesh->AddContactSurface(cloud);
        cloud->AddNode(m.points[2], .01);
        cloud->AddNode(m.points[8], .01);
    }, {0, 2, 9});
    auto link = [](Model& m, int node) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetFixed(true);
        m.sys.AddBody(body);
        auto l = chrono_types::make_shared<ChLinkNodeFrame>();
        l->Initialize(m.points[node], body);
        m.sys.Add(l);
        m.sys.Setup();
        m.sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    };
    Reject("constraint", Tets, [&](Model& m) { link(m, 0); link(m, 7); }, {0, 2, 9});
    Reject("boundary_constraint", Tets, [&](Model& m) { link(m, 0); }, {0, 2, 9});
    Reject("too_many_modes", Tets, none, {0, 2, 9}, 28);
}
CPP
"$compiler" -std=c++17 -O1 -DOUT_TXT="\"$out/fea-ffrf-mesh.txt\"" -I"$root/src" -I"$build" -I"$eigen" \
    ${CPATH:+-I"$CPATH"} "$tmp/mesh.cpp" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/mesh"
"$tmp/mesh" > "$out/fea-ffrf-mesh.csv"
