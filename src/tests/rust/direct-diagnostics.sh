#!/usr/bin/env bash
# Usage: bash direct-diagnostics.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Chrono_core SparseLU only. No vendor MUMPS or PardisoMKL is required.
# Each line: id, n, nnz, null_count, null_columns..., triplets..., RHS,
# [solution, residual infinity norm, normwise backward error] if nonsingular.
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
demo="$root/src/demos/fea/demo_FEA_abaqus_wheel.cpp"
# Keep the rolling wheel, rim constraints, pressure and ground of the demo.
# Omit graphics, random obstacles, and replace MKL with the core SparseLU.
sed -n '/^#include "chrono\//p; /^using namespace/p' "$demo" > "$tmp/wheel.cpp"
cat >>"$tmp/wheel.cpp" <<'CPP'
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/fea/ChElementBase.h"
#include <fstream>
#include <iomanip>
#include <set>
#include <stdexcept>
using Vec = ChVectorDynamic<>;
std::ofstream out;
void emit(const Vec& x) {
    for (int i=0;i<x.size();++i) out << ',' << x[i];
}
void reference(int id, ChSparseMatrix& a, const Vec& b, ChSolverSparseLU& locked, bool analyze) {
    locked.A() = a;
    locked.b() = b;
    bool ok = locked.SetupCurrent(analyze);
    const bool singular = id == 1;
    if (ok == singular)
        throw std::runtime_error("unexpected SparseLU status");
    out << id << ',' << a.rows() << ',' << a.nonZeros() << ',' << singular;
    if (singular) {
        // demo_MUMPS_MumpsEngine.cpp has exactly one zero diagonal entry.
        // Identify it directly. Core SparseLU only reports factorization failure.
        for (int i=0;i<a.rows();++i) if (a.coeff(i,i)==0) out << ',' << i;
    }
    double norm=0;
    for (int i=0;i<a.rows();++i) {
        double sum=0;
        for (ChSparseMatrix::InnerIterator e(a,i);e;++e) {
            out << ',' << i << ',' << e.col() << ',' << e.value();
            sum+=std::abs(e.value());
        }
        norm=std::max(norm,sum);
    }
    emit(b);
    if (ok) {
        ChSolverSparseLU fresh;
        fresh.A()=a;
        fresh.b()=b;
        if (!locked.SolveCurrent() || !fresh.SetupCurrent() || !fresh.SolveCurrent() ||
            !fresh.x().isApprox(locked.x(),1e-12))
            throw std::runtime_error("locked/fresh disagreement");
        const auto& x=locked.x();
        emit(x);
        double residual=(b-a*x).lpNorm<Eigen::Infinity>();
        out << ',' << residual << ',' << residual/(norm*x.lpNorm<Eigen::Infinity>()+b.lpNorm<Eigen::Infinity>());
    }
    out << '\n';
}
class CheckedLU : public ChSolverSparseLU {
  public:
    bool Setup(ChSystemDescriptor& d, bool analyze) override {
        if (!ChSolverSparseLU::Setup(d,analyze))
            throw std::runtime_error("global factorization failed");
        return true;
    }
};
int main(int argc, char** argv) {
    out.open(argv[2]);
    out << std::setprecision(17);
    for (int id=0;id<2;++id) {
        ChSparseMatrix a(3,3);
        a.SetElement(0,0,1.3);
        a.SetElement(1,1,2.7);
        a.SetElement(2,2,id?0.:3.9);
        a.makeCompressed();
        Vec b(3);
        b << 2,1,3;
        ChSolverSparseLU solver;
        reference(id,a,b,solver,true);
    }
CPP
sed -n '/Global parameter for tire:/,/sys.Add(mfloor);/p; /FINIT[E] ELEMENT MESH/,/Visualization of the FEM mesh/p' "$demo" |
    sed -e '/SetTexture/d' -e '/auto mobjmesh/,/AddVisualShape(mobjmesh)/d' \
        -e 's/sys.SetNumThreads(.*);/sys.SetNumThreads(1,1,1);/' \
        -e 's@GetChronoDataFile("models/tractor_wheel/tractor_wheel_coarse.INP").c_str()@argv[1]@' \
        -e 's/return 0;/return 1;/' >> "$tmp/wheel.cpp"
cat >>"$tmp/wheel.cpp" <<'CPP'
    auto solver=std::make_shared<CheckedLU>();
    solver->LockSparsityPattern(true);
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    ChSolverSparseLU patch;
    for (int step=0;step<2;++step) {
        sys.DoStepDynamics(.001);
        const auto& global=solver->A();
        const auto& solution=solver->x();
        if (global.rows()<1000 || !solution.allFinite())
            throw std::runtime_error("invalid wheel solve");
        // Select the first two tetrahedra. Move external column contributions
        // to the RHS using the actual solution of the global constrained system.
        std::set<int> selected;
        for (int e=0;e<2;++e) {
            auto element=my_mesh->GetElement(e);
            for(int j=0;j<4;++j) {
                auto node=std::dynamic_pointer_cast<ChNodeFEAxyz>(element->GetNode(j));
                for (int axis=0;axis<3;++axis)
                    selected.insert(node->Variables().GetOffset()+axis);
            }
        }
        std::vector<int> ids(selected.begin(),selected.end());
        int n=ids.size();
        ChSparseMatrix a(n,n);
        Vec b(n), expected(n);
        for (int i=0;i<n;++i) {
            expected[i]=solution[ids[i]];
            b[i]=solver->b()[ids[i]];
            for(ChSparseMatrix::InnerIterator e(global,ids[i]);e;++e) {
                auto j=std::find(ids.begin(),ids.end(),e.col());
                if(j==ids.end()) b[i]-=e.value()*solution[e.col()];
                else a.insert(i,j-ids.begin())=e.value();
            }
        }
        a.makeCompressed();
        reference(2+step,a,b,patch,step==0);
        if(!expected.isApprox(patch.x(),1e-9))
            throw std::runtime_error("patch does not reproduce global solution");
        std::cerr << global.rows() << " DOFs, patch " << n << " DOFs\n";
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/wheel.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/wheel"
# ChMeshFileLoader reduces C3D10 elements to four corners but retains
# midside nodes referenced by sets. Exclude these zero-mass, disconnected
# DOFs from the sets. All element connectivity stays intact.
python3 - "$root/data/models/tractor_wheel/tractor_wheel_coarse.INP" > "$tmp/wheel.INP" <<'PYTHON'
import sys
corners = set()
section = ""
for line in open(sys.argv[1]):
    if line.startswith("*"):
        section = line.upper()
    elif section.startswith("*ELEMENT"):
        corners.update(line.strip().split(",")[1:5])
    elif section.startswith("*NSET"):
        ids = [k for k in line.strip().split(",") if k in corners]
        if ids:
            print(",".join(ids))
        continue
    print(line, end="")
PYTHON
"$tmp/wheel" "$tmp/wheel.INP" "$out/cpp.csv"
