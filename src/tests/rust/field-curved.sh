#!/usr/bin/env bash
# Usage: bash field-curved.sh BUILD OUT [chrono_rs.wasm]
# Chrono's ten-node tetrahedron is structural. Assemble scalar conduction
# independently with its shape functions, the original thermal law, and
# Chrono's order-six Gauss tables. Dense Eigen solve, curved graded meshes.
# Each row is n, stage, stored heat, conductivity energy, nodal power,
# temperature, nodal reaction (each array length (2n+1)^3), and outward
# Fourier flow per exterior face (12n², sorted by unordered corner IDs).
# Stages 0,1 are steady polynomial fields, 2,3 heat and 4,5 cool from stage 3.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/field-curved.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChQuadrature.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>

using namespace chrono;
using namespace chrono::fea;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using Eigen::Vector3d;
using Cell = ChElementTetraCorot_10;
using IDs = std::array<int, 10>;
using Face = std::array<int, 3>;

Cell::ShapeVector shape(Cell& cell, Vector3d r) {
    Cell::ShapeVector n;
    cell.ShapeFunctions(n, r[0], r[1], r[2]);
    return n;
}

MatrixXd derivative(Cell& cell, Vector3d r) {
    // Centered differences differentiate quadratic polynomials exactly in
    // exact arithmetic. Use a wide step to limit roundoff.
    MatrixXd d(3, 10);
    for (int j = 0; j < 3; ++j) {
        Vector3d h = Vector3d::Unit(j) * 0.25;
        d.row(j) = 2 * (shape(cell, r+h) - shape(cell, r-h));
    }
    return d;
}

void run(int n) {
    Cell cell;
    ChMaterial3DThermalLinear material;
    material.SetDensity(4);
    material.SetSpecificHeatCapacity(6);
    material.SetThermalConductivity(6);
    // Subdivide each cube into six tetrahedra. Grade the x subdivisions
    // and bend the volume by Z = z + xy/4, with exact quadratic geometry.
    const int m = 2*n + 1, count = m*m*m;
    MatrixXd points(3, count);
    auto grid = [=](int i) {
        double r = double(i) / (2*n);
        return (r + r*r)/2;
    };
    std::vector<int> free;
    std::vector<IDs> cells;
    for (int k = 0; k < m; ++k) for (int j = 0; j < m; ++j) for (int i = 0; i < m; ++i) {
        const int a = i + m*(j + m*k);
        double x = i%2 ? (grid(i-1) + grid(i+1))/2 : grid(i);
        double y = double(j)/(2*n);
        points.col(a) << x, y, double(k)/(2*n) + x*y/4;
        if (i && j && k && i < 2*n && j < 2*n && k < 2*n) free.push_back(a);
        if (i%2 || j%2 || k%2 || i == 2*n || j == 2*n || k == 2*n) continue;
        std::array<int,3> strides{2, 2*m, 2*m*m};
        do {
            int b = a + strides[0], c = b + strides[1], d = c + strides[2];
            cells.push_back({a,b,c,d,(a+b)/2,(b+c)/2,(c+a)/2,(a+d)/2,(b+d)/2,(c+d)/2});
        } while (std::next_permutation(strides.begin(), strides.end()));
    }
    struct Owner { IDs ids; int opposite; };
    std::map<Face,Owner> exterior;
    MatrixXd K = MatrixXd::Zero(count,count), C = K;
    VectorXd source = VectorXd::Zero(count), uniform = source;
    ChQuadratureTables gauss(6,6);
    std::vector<std::pair<double,double>> rule;
    for (int k = 0; k < 6; ++k)
        rule.emplace_back((1 + gauss.Lroots[0][k])/2, gauss.Weight[0][k]/2);
    for (auto ids : cells) {
        for (int i = 0; i < 4; ++i) {
            Face f{ids[(i+1)%4],ids[(i+2)%4],ids[(i+3)%4]};
            std::sort(f.begin(), f.end());
            if (!exterior.erase(f)) exterior[f] = {ids,i};
        }
        MatrixXd p(3,10);
        for (int j = 0; j < 10; ++j) p.col(j) = points.col(ids[j]);
        for (auto [u,wu] : rule) for (auto [v,wv] : rule) for (auto [w,ww] : rule) {
            Vector3d r(u, (1-u)*v, (1-u)*(1-v)*w);
            auto N = shape(cell,r);
            MatrixXd d = derivative(cell,r);
            Eigen::Matrix3d J = p*d.transpose();
            MatrixXd G = J.inverse().transpose()*d;
            double weight = std::abs(J.determinant())*wu*wv*ww*(1-u)*(1-u)*(1-v);
            MatrixXd local = weight * G.transpose() * material.GetConductivityMatrix() * G;
            double x = p.row(0).dot(N);
            for (int i = 0; i < 10; ++i) {
                source[ids[i]] += weight * N[i] * 72*x*x;
                uniform[ids[i]] += weight * N[i] * 12;
                for (int j = 0; j < 10; ++j) {
                    K(ids[i],ids[j]) += local(i,j);
                    C(ids[i],ids[j]) += weight * material.Get_DtMultiplier() * N[i]*N[j];
                }
            }
        }
    }
    if (std::abs(source.sum()-24) > 1e-10 || std::abs(uniform.sum()-12) > 1e-10 ||
        std::abs(C.sum()-24) > 1e-10 || exterior.size() != 12*n*n)
        throw std::runtime_error("unexpected volume, power or face count");

    // Form the physical surface tangents directly at each point. Precompute
    // the outward Fourier flux integral for every local basis function.
    MatrixXd F = MatrixXd::Zero(exterior.size(),count);
    const Vector3d ref[4] = {Vector3d::Zero(),Vector3d::UnitX(),Vector3d::UnitY(),Vector3d::UnitZ()};
    int row = 0;
    for (auto& [f, owner] : exterior) {
        auto& ids = owner.ids;
        int o = owner.opposite;
        MatrixXd p(3,10);
        for (int j = 0; j < 10; ++j) p.col(j) = points.col(ids[j]);
        Vector3d origin = ref[(o+1)%4];
        Vector3d db = ref[(o+2)%4] - origin, dc = ref[(o+3)%4] - origin;
        for (auto [u,wu] : rule) for (auto [v,wv] : rule) {
            MatrixXd d = derivative(cell, origin + u*db + (1-u)*v*dc);
            Eigen::Matrix3d J = p*d.transpose();
            MatrixXd G = J.inverse().transpose()*d;
            Vector3d area = (J*db).cross(J*dc);
            if (area.dot(J*(ref[o]-origin)) > 0) area = -area;
            for (int i = 0; i < 10; ++i) {
                ChVector3d q;
                material.ComputeHeatFlux(q, ChVector3d(G(0,i),G(1,i),G(2,i)), 20, nullptr, nullptr);
                F(row,ids[i]) += q.eigen().dot(area)*wu*wv*(1-u);
            }
        }
        ++row;
    }
    auto print = [](const VectorXd& y) {
        if (!y.allFinite()) throw std::runtime_error("non-finite result");
        for (int j = 0; j < y.size(); ++j) std::cout << ',' << y[j];
    };
    VectorXd T = VectorXd::Constant(count,20);
    for (int stage = 0; stage < 6; ++stage) {
        if (stage <= 2) T.setConstant(20);
        // Manufactured steady fields 20+x−x² and 20+x−x⁴. Then keep the
        // boundary at 20, apply 72x² for two steps and release for two.
        if (stage < 2) for (int i = 0; i < count; ++i) {
            double x = points(0,i);
            T[i] += x - std::pow(x, stage == 0 ? 2 : 4);
        }
        const VectorXd old = T;
        VectorXd Q = stage == 0 ? uniform : source;
        if (stage > 3) Q.setZero();
        double rate = stage < 2 ? 0 : 16;
        MatrixXd A(free.size(),free.size());
        VectorXd rhs = Q - K*T;
        VectorXd R(free.size());
        for (int i = 0; i < free.size(); ++i) {
            R[i] = rhs[free[i]];
            for (int j = 0; j < free.size(); ++j)
                A(i,j) = K(free[i],free[j]) + rate*C(free[i],free[j]);
        }
        VectorXd delta = A.llt().solve(R);
        for (int i = 0; i < free.size(); ++i) T[free[i]] += delta[i];
        VectorXd reaction = K*T + rate*C*(T-old) - Q;
        VectorXd flows = F*T;
        if (std::abs(reaction.sum()+Q.sum()-rate*(C*(T-old)).sum()) > 1e-9 ||
            (stage == 0 && std::abs(flows.sum()-12) > 1e-9))
            throw std::runtime_error("heat balance");
        std::cout << n << ',' << stage << ',' << (C*T).sum() << ',' << T.dot(K*T)/2;
        print(Q);
        print(T);
        print(reaction);
        print(flows);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int n : {1,2,4}) run(n);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$tmp/field-curved.csv"
cp "$tmp/field-curved.csv" "$out/"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/field_curved.mjs" "$3" "$out/field-curved.csv"
fi
