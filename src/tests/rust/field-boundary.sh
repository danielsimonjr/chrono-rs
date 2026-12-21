#!/usr/bin/env bash
# Usage: bash field-boundary.sh BUILD OUT [chrono_rs.wasm]
# Chrono's ten-node tetrahedron is structural. The reference below assembles
# scalar diffusion from the original shape functions, thermal constitutive
# law, surface extraction and quadrature, then solves independently in Eigen.
# Rows 0/1 = flat/bowed face, 6 IDs, reference normal xyz, 27 nodal powers.
# Rows 2 = thermal solve, step, heat, conductivity energy, power[27], T[27],
# reaction[27]. Step 0 uses all faces, steps 1..8 heat one top patch, and
# step 9 is the steady limit for that patch.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/field-boundary.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChQuadrature.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChMeshSurface.h"
#include "chrono/fea/ChTetrahedronFace.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

using namespace chrono;
using namespace chrono::fea;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using Eigen::Vector3d;
using Cell = ChElementTetraCorot_10;
using IDs = std::array<int, 10>;
using Face = std::array<int, 6>;

Cell::ShapeVector shape(Cell& cell, Vector3d r) {
    Cell::ShapeVector n;
    cell.ShapeFunctions(n, r[0], r[1], r[2]);
    return n;
}

// A centered difference differentiates these quadratic polynomials exactly
// in exact arithmetic. The step of 1/4 limits subtractive cancellation.
MatrixXd derivative(Cell& cell, Vector3d r) {
    MatrixXd d(3, 10);
    for (int j = 0; j < 3; ++j) {
        Vector3d h = Vector3d::Unit(j) * 0.25;
        d.row(j) = 2 * (shape(cell, r+h) - shape(cell, r-h));
    }
    return d;
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::ifstream inp(argv[1]);
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    ChMaterial3DThermalLinear material;
    material.SetDensity(4);
    material.SetSpecificHeatCapacity(6);
    material.SetThermalConductivity(6);
    ChVector3d heat_flux;
    material.ComputeHeatFlux(heat_flux, ChVector3d(2,-3,5), 20, nullptr, nullptr);
    const Vector3d q = heat_flux.eigen();

    // Read the supplied unit cube fixture, preserving zero-based node IDs.
    ChMesh mesh;
    std::map<ChNodeFEAxyz*, int> indices;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    std::map<std::pair<int,int>, int> mids;
    std::vector<IDs> cells;
    std::string line;
    bool elements = false;
    while (std::getline(inp, line)) {
        if (line.rfind("*NSET", 0) == 0) break;
        if (line.rfind("*ELEMENT", 0) == 0) elements = true;
        if (line.empty() || line[0] == '*') continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        int id;
        row >> id;
        if (!elements) {
            double x,y,z;
            if (!(row >> x >> y >> z) || id != nodes.size()+1) return 2;
            auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(x,y,z));
            indices[node.get()] = id - 1;
            nodes.push_back(node);
            mesh.AddNode(node);
        } else {
            IDs ids;
            for (int& index : ids) {
                if (!(row >> index)) return 3;
                --index;
            }
            // Chrono's ChTetrahedronFace requires negative corner orientation
            // for outward normals. Exchange corners 0 and 1 with their edges.
            std::swap(ids[0], ids[1]);
            std::swap(ids[5], ids[6]);
            std::swap(ids[7], ids[8]);
            constexpr int edge[6][2] = {{0,1},{1,2},{2,0},{0,3},{1,3},{2,3}};
            for (int i = 0; i < 6; ++i) {
                auto key = std::minmax(ids[edge[i][0]], ids[edge[i][1]]);
                mids[key] = ids[4+i];
            }
            auto c = chrono_types::make_shared<Cell>();
            auto at = [&](int i) { return nodes.at(ids[i]); };
            c->SetNodes(at(0),at(1),at(2),at(3),at(4),at(5),at(6),at(7),at(8),at(9));
            mesh.AddElement(c);
            cells.push_back(ids);
        }
    }
    if (nodes.size() != 27 || cells.size() != 6) return 4;
    ChMeshSurface skin(&mesh);
    skin.AddFacesFromBoundary();
    if (skin.GetFaces().size() != 12) throw std::runtime_error("incorrect exterior");
    auto cell = std::dynamic_pointer_cast<Cell>(mesh.GetElement(0));
    auto print = [&](const VectorXd& v) {
        for (int i = 0; i < v.size(); ++i) csv << ',' << v[i];
    };
    VectorXd all = VectorXd::Zero(27), patch = all;
    const auto& tri = *ChQuadrature::GetStaticTablesTriangle();
    for (int bowed : {0,1}) {
        for (auto& surface : skin.GetFaces()) {
            auto face = std::dynamic_pointer_cast<ChTetrahedronFace>(surface);
            Face ids;
            for (int i = 0; i < 3; ++i) ids[i] = indices.at(face->GetNode(i).get());
            auto end = ids.begin()+3;
            std::rotate(ids.begin(), std::min_element(ids.begin(), end), end);
            for (int i = 0; i < 3; ++i) ids[3+i] = mids.at(std::minmax(ids[i],ids[(i+1)%3]));
            Vector3d normal = face->ComputeNormal(0.25,0.25).eigen();
            // Restrict the original tetrahedral shape to t=0, with its
            // three midsides. Bow the shared top diagonal for the second run.
            constexpr int map[] = {0,1,2,4,5,6};
            MatrixXd p = MatrixXd::Zero(3,10);
            for (int j = 0; j < 6; ++j) {
                p.col(map[j]) = nodes[ids[j]]->GetPos().eigen();
                if (bowed && ids[j] == 22) p(2,map[j]) += 0.125;
            }
            if ((p.col(0)-Vector3d::Constant(0.5)).dot(normal) < 0.49)
                throw std::runtime_error("inward corner winding");
            VectorXd Q = VectorXd::Zero(27);
            for (int k = 0; k < tri.Weight[4].size(); ++k) {
                Vector3d r(tri.LrootsU[4][k],tri.LrootsV[4][k],0);
                auto N = shape(*cell,r);
                MatrixXd d = derivative(*cell,r);
                Vector3d a = p*d.row(0).transpose(), b = p*d.row(1).transpose();
                Vector3d area = a.cross(b);
                if (area.dot(normal) <= 0) throw std::runtime_error("folded boundary");
                double power = -0.5 * tri.Weight[4][k] * q.dot(area);
                for (int i = 0; i < 6; ++i) Q[ids[i]] += N[map[i]] * power;
            }
            csv << bowed;
            for (int id : ids) csv << ',' << id;
            print(normal);
            print(Q);
            csv << '\n';
            if (!bowed) {
                all += Q;
                if (ids[0] == 18 && ids[1] == 20) patch = Q;
            }
        }
    }
    if (std::abs(all.sum()) > 1e-10 || std::abs(patch.sum()-15) > 1e-10)
        throw std::runtime_error("incorrect signed heat input");

    // On the flat cube all six volume mappings are affine. Chrono's degree
    // four rule integrates the consistent capacity and conductivity exactly.
    const auto& tet = *ChQuadrature::GetStaticTablesTetrahedron();
    MatrixXd K = MatrixXd::Zero(27,27), C = K;
    for (const auto& ids : cells) {
        MatrixXd p(3,10);
        for (int j = 0; j < 10; ++j) p.col(j) = nodes[ids[j]]->GetPos().eigen();
        for (int k = 0; k < tet.Weight[3].size(); ++k) {
            Vector3d r(tet.LrootsU[3][k],tet.LrootsV[3][k],tet.LrootsW[3][k]);
            auto N = shape(*cell,r);
            MatrixXd d = derivative(*cell,r);
            Eigen::Matrix3d J = p * d.transpose();
            MatrixXd G = J.inverse().transpose() * d;
            double w = std::abs(J.determinant()) * tet.Weight[3][k] / 6;
            MatrixXd stiffness = w * G.transpose() * material.GetConductivityMatrix() * G;
            for (int i = 0; i < 10; ++i) for (int j = 0; j < 10; ++j) {
                K(ids[i],ids[j]) += stiffness(i,j);
                C(ids[i],ids[j]) += w * material.Get_DtMultiplier() * N[i] * N[j];
            }
        }
    }
    VectorXd T = VectorXd::Constant(27,20);
    for (int step = 0; step <= 9; ++step) {
        if (step == 1) T.setConstant(20);
        const VectorXd old = T;
        const int free = step == 0 ? 26 : 18;
        const double rate = step == 0 || step == 9 ? 0 : 8;
        const VectorXd& Q = step == 0 ? all : patch;
        MatrixXd A = K + rate * C;
        VectorXd rhs = Q - K * T;
        T.tail(free) += A.bottomRightCorner(free,free).llt().solve(rhs.tail(free));
        VectorXd reaction = K*T + rate*C*(T-old) - Q;
        if (!T.allFinite() || reaction.tail(free).norm() > 1e-10)
            throw std::runtime_error("heat equation residual");
        csv << 2 << ',' << step << ',' << (C*T).sum() << ',' << 0.5*T.dot(K*T);
        print(Q);
        print(T);
        print(reaction);
        csv << '\n';
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
rust=$(realpath "$(dirname "$0")/../../../rust")
"$tmp/reference" "$rust/web/quadratic.inp" "$out/field-boundary.csv"
if [[ -n ${3:-} ]]; then
    node "$rust/tests/field_boundary.mjs" "$3" "$out/field-boundary.csv"
fi
