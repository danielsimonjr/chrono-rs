#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-reduction.sh BUILD OUT (shared Chrono_core)
# ChFfrfReduction::BuildFromMatrices (ChFfrfReduction.h) on compiled matrices, SetRayleighDamping, SetModalDamping and
# ChFfrfReductionResult::Recover.
# Cases: 0 and 1 are linear-tetrahedron blocks whose M and K come from ChFfrfReduction::Build on the compiled mesh
# (case 0: 96 internal coordinates, above the dense limit of 64, so the C++ uses its Lanczos path; case 1: 27).
# Case 2 is case 1 without modes and gravity shapes. Cases 3 and 4 are X-braced spring lattices, symmetric under a
# quarter turn, whose requested cutoff falls inside a repeated pair: 42 internal coordinates (dense) and 69 (Lanczos).
# Headerless OUT/fea-ffrf-reduction.csv, one field per row, 17 significant digits:
#   case,code,rows,cols,values (row-major)      for dense data
#   case,code,size,nnz,(row,col,value)...       for the input M and K (codes 1 and 2)
# Field codes, in order from 0: positions, M, K, boundary, settings, tetrahedra, reference_center, reference_positions, Psi, eigenvalues, counts, Mbar, Kbar, Gamma, M0, C, H, boundary_reference, surface, solid_stress, rayleigh, modal, recover_q, recover_frame, recovered_nodes, recovered_solids.
# Inputs: positions (absolute), M, K, boundary, settings (num_modes, gravity_shapes), tetrahedra (nodes, E, nu).
# Results: reference_center, reference_positions, Psi, eigenvalues, counts (requested, dynamic, gravity), Mbar, Kbar,
# Gamma, M0, C, H, boundary_reference, surface, solid_stress (one 6 x 12 block per tetrahedron), rayleigh (alpha,
# beta then Rbar), modal (ratio then Rbar), recover_q, recover_frame (pos, quat), recovered_nodes (pos, quat per
# node), recovered_solids.
# OUT/fea-ffrf-reduction.txt: one rejection per line, "label<TAB>what()" of the compiled exception.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-reduction.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reduction.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <vector>
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using namespace chrono::fea;

std::ofstream text;
const std::vector<std::string> names{"positions", "M", "K", "boundary", "settings", "tetrahedra", "reference_center", "reference_positions", "Psi", "eigenvalues", "counts", "Mbar", "Kbar", "Gamma", "M0", "C", "H", "boundary_reference", "surface", "solid_stress", "rayleigh", "modal", "recover_q", "recover_frame", "recovered_nodes", "recovered_solids"};
int Code(const char* name) { return int(std::find(names.begin(), names.end(), name) - names.begin()); }

template <class M>
void Dense(int c, const char* name, const M& m) {
    std::cout << c << ',' << Code(name) << ',' << m.rows() << ',' << m.cols();
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j)
            std::cout << ',' << m(i, j);
    std::cout << '\n';
}

void Sparse(int c, const char* name, const ChSparseMatrix& a) {
    std::cout << c << ',' << Code(name) << ',' << a.rows() << ',' << a.nonZeros();
    for (int o = 0; o < a.outerSize(); ++o)
        for (ChSparseMatrix::InnerIterator e(a, o); e; ++e)
            std::cout << ',' << e.row() << ',' << e.col() << ',' << e.value();
    std::cout << '\n';
}

void List(int c, const char* name, const std::vector<double>& v) {
    Dense(c, name, Eigen::Map<const Eigen::RowVectorXd>(v.data(), v.size()));
}

void Reject(const std::string& label, const std::function<void()>& f) {
    try {
        f();
        text << label << "\tno exception\n";
    } catch (const std::exception& e) {
        text << label << '\t' << e.what() << '\n';
    }
}

struct Matrices {
    ChMatrixDynamic<> positions;
    ChSparseMatrix M, K;
    std::vector<ChFfrfTetrahedron> tets;
};

// A block of nx x ny x nz cells, five tetrahedra per cell, jittered nodes; M and K assembled by the compiled mesh path.
Matrices TetBlock(int nx, int ny, int nz, std::vector<unsigned int> boundary) {
    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChContinuumElastic>(2.1e5, 0.27, 7.8e-3);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    auto id = [&](int i, int j, int k) { return (k * (ny + 1) + j) * (nx + 1) + i; };
    for (int k = 0; k <= nz; ++k)
        for (int j = 0; j <= ny; ++j)
            for (int i = 0; i <= nx; ++i) {
                const int n = id(i, j, k);
                ChVector3d p(1.3 * i + 0.05 * std::sin(1.1 * n), 0.9 * j + 0.04 * std::cos(0.7 * n), 0.7 * k + 0.03 * std::sin(0.3 * n + 1));
                nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
                mesh->AddNode(nodes.back());
            }
    Matrices out;
    for (int k = 0; k < nz; ++k)
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                int c[8] = {id(i, j, k), id(i + 1, j, k), id(i + 1, j + 1, k), id(i, j + 1, k),
                            id(i, j, k + 1), id(i + 1, j, k + 1), id(i + 1, j + 1, k + 1), id(i, j + 1, k + 1)};
                int t[5][4] = {{0, 1, 3, 4}, {1, 2, 3, 6}, {1, 4, 5, 6}, {3, 6, 7, 4}, {1, 3, 4, 6}};
                for (auto& q : t) {
                    auto e = chrono_types::make_shared<ChElementTetraCorot_4>();
                    e->SetNodes(nodes[c[q[0]]], nodes[c[q[1]]], nodes[c[q[2]]], nodes[c[q[3]]]);
                    e->SetMaterial(material);
                    mesh->AddElement(e);
                    out.tets.push_back({{unsigned(c[q[0]]), unsigned(c[q[1]]), unsigned(c[q[2]]), unsigned(c[q[3]])}, 2.1e5, 0.27});
                }
            }
    sys.Add(mesh);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> b;
    for (auto i : boundary)
        b.push_back(nodes[i]);
    auto r = ChFfrfReduction::Build(*mesh, b, 0, false);
    out.positions = r.reference_positions;
    out.positions.rowwise() += r.reference_center.eigen().transpose();
    out.M = r.M;
    out.K = r.K;
    return out;
}

// An X-braced spring lattice of n x n x layers nodes, unit spacing, lumped mass m per node.
Matrices Lattice(int n, int layers) {
    Matrices out;
    const int count = n * n * layers;
    out.positions.resize(count, 3);
    auto id = [&](int i, int j, int k) { return (k * n + j) * n + i; };
    for (int k = 0; k < layers; ++k)
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                out.positions.row(id(i, j, k)) << i - 0.5 * (n - 1), j - 0.5 * (n - 1), 0.8 * k;
    std::vector<Eigen::Triplet<double>> m, s;
    for (int i = 0; i < 3 * count; ++i)
        m.emplace_back(i, i, 2.5);
    auto bar = [&](int a, int b, double k) {
        Eigen::Vector3d e = (out.positions.row(b) - out.positions.row(a)).transpose();
        e.normalize();
        const Eigen::Matrix3d blk = k * e * e.transpose();
        for (int x = 0; x < 3; ++x)
            for (int y = 0; y < 3; ++y) {
                s.emplace_back(3 * a + x, 3 * a + y, blk(x, y));
                s.emplace_back(3 * b + x, 3 * b + y, blk(x, y));
                s.emplace_back(3 * a + x, 3 * b + y, -blk(x, y));
                s.emplace_back(3 * b + x, 3 * a + y, -blk(x, y));
            }
    };
    for (int k = 0; k < layers; ++k)
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const int a = id(i, j, k);
                if (i + 1 < n) bar(a, id(i + 1, j, k), 100);
                if (j + 1 < n) bar(a, id(i, j + 1, k), 100);
                if (i + 1 < n && j + 1 < n) {
                    bar(a, id(i + 1, j + 1, k), 40);
                    bar(id(i + 1, j, k), id(i, j + 1, k), 40);
                }
                if (k + 1 < layers) {
                    bar(a, id(i, j, k + 1), 70);
                    if (i + 1 < n) {
                        bar(a, id(i + 1, j, k + 1), 30);
                        bar(id(i + 1, j, k), id(i, j, k + 1), 30);
                    }
                    if (j + 1 < n) {
                        bar(a, id(i, j + 1, k + 1), 30);
                        bar(id(i, j + 1, k), id(i, j, k + 1), 30);
                    }
                }
            }
    out.M.resize(3 * count, 3 * count);
    out.K.resize(3 * count, 3 * count);
    out.M.setFromTriplets(m.begin(), m.end());
    out.K.setFromTriplets(s.begin(), s.end());
    return out;
}

void Case(int c, const Matrices& in, const std::vector<unsigned int>& boundary, unsigned int modes, bool gravity, bool extra) {
    Dense(c, "positions", in.positions);
    Sparse(c, "M", in.M);
    Sparse(c, "K", in.K);
    List(c, "boundary", std::vector<double>(boundary.begin(), boundary.end()));
    List(c, "settings", {double(modes), double(gravity)});
    std::vector<double> t;
    for (auto& e : in.tets)
        t.insert(t.end(), {double(e.nodes[0]), double(e.nodes[1]), double(e.nodes[2]), double(e.nodes[3]), e.young_modulus, e.poisson_ratio});
    List(c, "tetrahedra", t);
    auto r = ChFfrfReduction::BuildFromMatrices(in.positions, in.M, in.K, boundary, modes, gravity, in.tets);
    List(c, "reference_center", {r.reference_center.x(), r.reference_center.y(), r.reference_center.z()});
    Dense(c, "reference_positions", r.reference_positions);
    Dense(c, "Psi", r.Psi);
    Dense(c, "eigenvalues", r.fixed_interface_eigenvalues.transpose());
    List(c, "counts", {double(r.num_requested_modes), double(r.num_dynamic_modes), double(r.num_gravity_shapes)});
    auto& m = r.model;
    Dense(c, "Mbar", m.Mbar);
    Dense(c, "Kbar", m.Kbar);
    Dense(c, "Gamma", m.Gamma);
    Dense(c, "M0", m.M0);
    Dense(c, "C", m.C);
    Dense(c, "H", m.H);
    Dense(c, "boundary_reference", m.boundary_reference);
    std::vector<double> s;
    for (auto& f : r.surface)
        s.insert(s.end(), {double(f[0]), double(f[1]), double(f[2])});
    List(c, "surface", s);
    std::vector<double> stress;
    for (auto& e : r.solid_recovery)
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 12; ++j)
                stress.push_back(e.stress(i, j));
    List(c, "solid_stress", stress);
    if (!extra)
        return;
    auto damped = m;
    ChFfrfReduction::SetRayleighDamping(damped, 0.7, 2e-4);
    Dense(c, "rayleigh", damped.Rbar);
    ChFfrfReduction::SetModalDamping(damped, 0.03);
    Dense(c, "modal", damped.Rbar);
    ChVectorDynamic<> q(r.Psi.cols());
    for (int i = 0; i < q.size(); ++i)
        q[i] = 1e-3 * std::sin(0.9 * i + 0.4);
    ChFrame<> frame(ChVector3d(0.3, -1.2, 2.0), QuatFromAngleAxis(0.7, ChVector3d(1, 2, -0.5).GetNormalized()));
    Dense(c, "recover_q", q.transpose());
    List(c, "recover_frame", {frame.GetPos().x(), frame.GetPos().y(), frame.GetPos().z(), frame.GetRot().e0(), frame.GetRot().e1(), frame.GetRot().e2(), frame.GetRot().e3()});
    auto state = r.Recover(frame, q);
    std::vector<double> nodes, solids;
    for (auto& f : state.nodes)
        nodes.insert(nodes.end(), {f.GetPos().x(), f.GetPos().y(), f.GetPos().z(), f.GetRot().e0(), f.GetRot().e1(), f.GetRot().e2(), f.GetRot().e3()});
    for (auto& v : state.solids)
        solids.insert(solids.end(), v.data(), v.data() + 6);
    List(c, "recovered_nodes", nodes);
    List(c, "recovered_solids", solids);
    Reject("recover_incomplete", [&] { r.Recover(frame, q.head(q.size() - 1)); });
    Reject("rayleigh_negative", [&] { ChFfrfReduction::SetRayleighDamping(damped, -1, 0); });
    Reject("modal_negative", [&] { ChFfrfReduction::SetModalDamping(damped, -0.1); });
    auto bad = m;
    bad.Gamma.col(2).setZero();
    Reject("modal_axis", [&] { ChFfrfReduction::SetModalDamping(bad, 0.1); });
}

int main() {
    std::cout << std::setprecision(17);
    text.open(OUT_TXT);
    text << std::setprecision(17);
    const auto big = TetBlock(3, 2, 2, {0, 3, 12, 35});
    Case(0, big, {0, 3, 12, 35}, 5, true, false);
    const auto small = TetBlock(2, 1, 1, {0, 2, 9});
    Case(1, small, {0, 2, 9}, 4, true, true);
    Case(2, small, {0, 2, 9}, 0, false, false);
    const auto l2 = Lattice(3, 2);
    Case(3, l2, {0, 2, 6, 8}, 2, true, false);
    const auto l3 = Lattice(3, 3);
    Case(4, l3, {0, 2, 6, 8}, 5, false, false);
    // Rejections of BuildFromMatrices, each from the small block with one defect.
    auto with = [&](std::function<void(Matrices&)> edit, std::vector<unsigned int> b, unsigned modes) {
        Matrices m = small;
        edit(m);
        ChFfrfReduction::BuildFromMatrices(m.positions, m.M, m.K, b, modes, true, m.tets);
    };
    auto none = [](Matrices&) {};
    Reject("two_boundary", [&] { with(none, {0, 2}, 0); });
    Reject("nonfinite_position", [&] { with([](Matrices& m) { m.positions(3, 1) = NAN; }, {0, 2, 9}, 0); });
    Reject("mass_size", [&] { with([](Matrices& m) { m.M.conservativeResize(m.M.rows() - 3, m.M.cols() - 3); }, {0, 2, 9}, 0); });
    Reject("rigid_motion", [&] { with([](Matrices& m) { m.K.coeffRef(4, 4) += 1e3; }, {0, 2, 9}, 0); });
    Reject("nonsymmetric_mass", [&] { with([](Matrices& m) { m.M.coeffRef(4, 7) += 1e-3; }, {0, 2, 9}, 0); });
    Reject("anisotropic_mass", [&] {
        with([](Matrices& m) { m.M.coeffRef(4, 4) *= 1.5; }, {0, 2, 9}, 0);
    });
    Reject("indefinite_mass", [&] {
        with([](Matrices& m) { for (int k = 3; k < 6; ++k) m.M.coeffRef(k, k) = -m.M.coeff(k, k); }, {0, 2, 9}, 0);
    });
    Reject("too_many_modes", [&] { with(none, {0, 2, 9}, 28); });
    Reject("boundary_range", [&] { with(none, {0, 2, 12}, 0); });
    Reject("boundary_duplicate", [&] { with(none, {0, 2, 2}, 0); });
    Reject("degenerate_tet", [&] { with([](Matrices& m) { m.tets[0].nodes[1] = m.tets[0].nodes[0]; }, {0, 2, 9}, 0); });
    Reject("tet_material", [&] { with([](Matrices& m) { m.tets[1].poisson_ratio = 0.5; }, {0, 2, 9}, 0); });
    Reject("tet_node", [&] { with([](Matrices& m) { m.tets[2].nodes[3] = 99; }, {0, 2, 9}, 0); });
    Reject("collinear_boundary", [&] {
        Matrices m = l2;
        ChFfrfReduction::BuildFromMatrices(m.positions, m.M, m.K, {0, 1, 2}, 0, false);
    });
    Reject("sparse_end", [&] {
        Matrices m = l3;
        ChFfrfReduction::BuildFromMatrices(m.positions, m.M, m.K, {0, 2, 6, 8}, 68, false);
    });
    Reject("sparse_cutoff_end", [&] {
        Matrices m = l3;
        ChFfrfReduction::BuildFromMatrices(m.positions, m.M, m.K, {0, 2, 6, 8}, 67, false);
    });
}
CPP
"$compiler" -std=c++17 -O2 -DOUT_TXT="\"$out/fea-ffrf-reduction.txt\"" -I"$root/src" -I"$build" -I"$eigen" \
    ${CPATH:+-I"$CPATH"} "$tmp/reduction.cpp" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/reduction"
"$tmp/reduction" > "$out/fea-ffrf-reduction.csv"
