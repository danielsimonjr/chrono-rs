#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-node-rot.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv for ChNodeFEAxyzrot: operation code, argument count,
# arguments, then the outputs. The operation codes and the state dump are listed
# in rust/tests/fea_node_rot.rs. OUT/fea-node-rot.json is the archive of the
# node at the archive row.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rot.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/input_output/ChCheckpointBlock.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChSystemDescriptor.h"

using namespace chrono;
using namespace chrono::fea;
using Args = std::vector<double>;

ChNodeFEAxyzrot node(ChFrame<>(ChVector3d(1, -2, 0.5), QuatFromAngleAxis(0.7, ChVector3d(1, 2, -1).GetNormalized())));
std::string dir;

void Put(std::vector<double>& o, const ChVector3d& v) {
    o.insert(o.end(), {v.x(), v.y(), v.z()});
}
void Put(std::vector<double>& o, const ChQuaterniond& q) {
    o.insert(o.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
}
ChVector3d V3(const Args& a, size_t i) { return ChVector3d(a[i], a[i + 1], a[i + 2]); }
ChQuaterniond Q4(const Args& a, size_t i) { return ChQuaterniond(a[i], a[i + 1], a[i + 2], a[i + 3]); }
ChVectorDynamic<> Fill(size_t n, double base, double step) {
    ChVectorDynamic<> v(n);
    for (size_t i = 0; i < n; i++) v(i) = base + step * i;
    return v;
}
ChVectorDynamic<> Vec(const Args& a, size_t i, size_t n) {
    ChVectorDynamic<> v(n);
    for (size_t j = 0; j < n; j++) v(j) = a[i + j];
    return v;
}

std::vector<double> Dump() {
    std::vector<double> o;
    Put(o, node.GetPos());
    Put(o, node.GetRot());
    Put(o, node.GetPosDt());
    Put(o, node.GetRotDt());
    Put(o, node.GetPosDt2());
    Put(o, node.GetRotDt2());
    Put(o, node.GetAngVelLocal());
    Put(o, node.GetAngAccLocal());
    auto& v = node.Variables();
    for (int i = 0; i < 6; i++) o.push_back(v.State()(i));
    for (int i = 0; i < 6; i++) o.push_back(v.Force()(i));
    o.push_back(v.IsDisabled());
    o.push_back(node.GetMass());
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) o.push_back(node.GetInertia()(i, j));
    Put(o, node.GetX0().GetPos());
    Put(o, node.GetX0().GetRot());
    Put(o, node.GetX0ref().GetPos());
    Put(o, node.GetForce());
    Put(o, node.GetTorque());
    o.push_back(node.IsFixed());
    return o;
}

void Run(int op, Args a) {
    std::vector<double> o;
    auto out = [&](const ChVectorDynamic<>& v) {
        for (int i = 0; i < v.size(); i++) o.push_back(v(i));
    };
    double t = 0;
    switch (op) {
        case 1: {
            ChState x(Fill((size_t)a[2], -9, 0), nullptr);
            ChStateDelta v(Fill((size_t)a[3], -9, 0), nullptr);
            node.NodeIntStateGather((unsigned)a[0], x, (unsigned)a[1], v, t);
            out(x);
            out(v);
            break;
        }
        case 2: {
            size_t nx = (size_t)a[2], nv = (size_t)a[3];
            ChState x(Vec(a, 4, nx), nullptr);
            ChStateDelta v(Vec(a, 4 + nx, nv), nullptr);
            node.NodeIntStateScatter((unsigned)a[0], x, (unsigned)a[1], v, t);
            break;
        }
        case 3: {
            ChStateDelta v(Fill((size_t)a[1], -9, 0), nullptr);
            node.NodeIntStateGatherAcceleration((unsigned)a[0], v);
            out(v);
            break;
        }
        case 4: {
            ChStateDelta v(Vec(a, 2, (size_t)a[1]), nullptr);
            node.NodeIntStateScatterAcceleration((unsigned)a[0], v);
            break;
        }
        case 5:
        case 34: {
            size_t nx = (size_t)a[2], nv = (size_t)a[3];
            ChState x(Vec(a, 4, nx), nullptr), xn(Fill(nx, -9, 0), nullptr);
            ChStateDelta dv(Vec(a, 4 + nx, nv), nullptr);
            if (op == 5) node.NodeIntStateIncrement((unsigned)a[0], xn, x, (unsigned)a[1], dv);
            else node.LoadableStateIncrement((unsigned)a[0], xn, x, (unsigned)a[1], dv);
            out(xn);
            break;
        }
        case 6: {
            size_t nx = (size_t)a[2], nv = (size_t)a[3];
            ChState xn(Vec(a, 4, nx), nullptr), x(Vec(a, 4 + nx, nx), nullptr);
            ChStateDelta dv(Fill(nv, -9, 0), nullptr);
            node.NodeIntStateGetIncrement((unsigned)a[0], xn, x, (unsigned)a[1], dv);
            out(dv);
            break;
        }
        case 7:
        case 8: {
            ChVectorDynamic<> r = Fill((size_t)a[1], 0.5, 1);
            if (op == 7) node.NodeIntLoadResidual_F((unsigned)a[0], r, a[2]);
            else node.NodeIntLoadResidual_F_applied((unsigned)a[0], r, a[2]);
            out(r);
            break;
        }
        case 9: {
            size_t n = (size_t)a[1];
            ChVectorDynamic<> r = Fill(n, 0.5, 1), w = Vec(a, 3, n);
            node.NodeIntLoadResidual_Mv((unsigned)a[0], r, w, a[2]);
            out(r);
            break;
        }
        case 10: {
            ChVectorDynamic<> md = Fill((size_t)a[1], 0, 0.25);
            double error = 0.125;
            node.NodeIntLoadLumpedMass_Md((unsigned)a[0], md, error, a[2]);
            out(md);
            o.push_back(error);
            break;
        }
        case 11: {
            size_t n = (size_t)a[1];
            ChStateDelta v(Vec(a, 2, n), nullptr);
            node.NodeIntToDescriptor((unsigned)a[0], v, Vec(a, 2 + n, n));
            break;
        }
        case 12: {
            ChStateDelta v(Fill((size_t)a[1], -9, 0), nullptr);
            node.NodeIntFromDescriptor((unsigned)a[0], v);
            out(v);
            break;
        }
        case 13: node.VariablesFbReset(); break;
        case 14: node.VariablesFbLoadForces(a[0]); break;
        case 15: node.VariablesQbLoadSpeed(); break;
        case 16: node.VariablesQbSetSpeed(a[0]); break;
        case 17: node.VariablesFbIncrementMq(); break;
        case 18: node.VariablesQbIncrementPosition(a[0]); break;
        case 19: node.SetFixed(a[0] != 0); break;
        case 21: node.SetPos(V3(a, 0)); break;
        case 22: node.SetPosDt(V3(a, 0)); break;
        case 23: node.SetPosDt2(V3(a, 0)); break;
        case 24: node.SetMass(a[0]); break;
        case 25:
            for (int i = 0; i < 9; i++) node.GetInertia()(i / 3, i % 3) = a[i];
            break;
        case 26: node.SetX0(ChFrame<>(V3(a, 0), Q4(a, 3))); break;
        case 27: node.SetForce(V3(a, 0)); break;
        case 28: node.Relax(); break;
        case 29: node.ForceToRest(); break;
        case 31:
            o = {(double)node.GetNumCoordsPosLevel(), (double)node.GetNumCoordsVelLevel(),
                 (double)node.GetNumCoordsPosLevelActive(), (double)node.GetNumCoordsVelLevelActive(),
                 (double)node.GetLoadableNumCoordsPosLevel(), (double)node.GetLoadableNumCoordsVelLevel(),
                 (double)node.GetNumFieldCoords(), (double)node.GetNumSubBlocks(), (double)node.GetSubBlockOffset(0),
                 (double)node.GetSubBlockSize(0), (double)node.IsSubBlockActive(0), node.GetDensity(),
                 (double)node.IsFixed(), (double)node.IsAllCoordsActive()};
            break;
        case 32: {
            ChState s(Fill((size_t)a[1], -9, 0), nullptr);
            node.LoadableGetStateBlockPosLevel((int)a[0], s);
            out(s);
            break;
        }
        case 33: {
            ChStateDelta s(Fill((size_t)a[1], -9, 0), nullptr);
            node.LoadableGetStateBlockVelLevel((int)a[0], s);
            out(s);
            break;
        }
        case 35: {
            // U, V, W, F (6), state flag, state (7).
            ChVectorDynamic<> q = Fill(6, -9, 0), f = Vec(a, 3, 6), sx = Vec(a, 10, 7);
            double det = -9;
            node.ComputeNF(a[0], a[1], a[2], q, det, f, a[9] != 0 ? &sx : nullptr, nullptr);
            out(q);
            o.push_back(det);
            break;
        }
        case 36: o = {(double)node.AddAccumulator()}; break;
        case 37: node.AccumulateForce((unsigned)a[0], V3(a, 1), node.GetPos(), false); break;
        case 38: node.EmptyAccumulator((unsigned)a[0]); break;
        case 41: {
            std::vector<ChVariables*> vars;
            node.LoadableGetVariables(vars);
            o.push_back((double)vars.size());
            for (auto v : vars) o.push_back(v->GetDOF());
            break;
        }
        case 42: {
            ChSystemDescriptor d;
            node.InjectVariables(d);
            o.push_back((double)d.GetVariables().size());
            for (auto v : d.GetVariables()) o.push_back(v->GetDOF());
            break;
        }
        case 43: node.NodeSetOffsetPosLevel((unsigned)a[0]); node.NodeSetOffsetVelLevel((unsigned)a[1]); break;
        case 44: o = {(double)node.SupportsCheckpoint()}; break;
        case 45: {
            const std::string path = dir + "/fea-node-rot.json";
            {
                std::ofstream f(path);
                ChArchiveOutJSON archive(f);
                archive << CHNVP(node, "node");
            }
            node.SetPos(ChVector3d(9, 9, 9));
            node.SetForce(ChVector3d(9, 9, 9));
            std::ifstream f(path);
            ChArchiveInJSON archive(f);
            archive >> CHNVP(node, "node");
            break;
        }
        case 46: {
            // SaveInternalState, then LoadInternalState of the saved entries after a change.
            ChCheckpointWriter writer;
            node.SaveInternalState(writer);
            for (auto& e : writer.GetEntries()) o.push_back(e.value);
            node.SetRotDt(ChQuaterniond(9, 9, 9, 9));
            node.SetRotDt2(ChQuaterniond(9, 9, 9, 9));
            ChCheckpointReader reader(writer.GetEntries());
            node.LoadInternalState(reader);
            auto d = Dump();
            o.insert(o.end(), d.begin(), d.end());
            break;
        }
        case 50: node.SetRot(Q4(a, 0)); break;
        case 51: node.SetRotDt(Q4(a, 0)); break;
        case 52: node.SetRotDt2(Q4(a, 0)); break;
        case 53: node.SetAngVelLocal(V3(a, 0)); break;
        case 54: node.SetAngAccLocal(V3(a, 0)); break;
        case 55: node.SetTorque(V3(a, 0)); break;
        case 56: node.AccumulateTorque((unsigned)a[0], V3(a, 1), true); break;
        case 40: node.SetIndex((unsigned)a[0]); o = {(double)node.GetIndex()}; break;
    }
    if (o.empty() && op != 36) o = Dump();
    std::cout << op << ',' << a.size();
    for (double x : a) std::cout << ',' << x;
    for (double x : o) std::cout << ',' << x;
    std::cout << '\n';
}

// The state hooks at offsets 2 and 1, scaled by s.
void Hooks(double s) {
    Run(1, {2, 1, 11, 9});
    Args sc = {2, 1, 11, 9};
    const double q[4] = {0.5, 0.5, -0.5, 0.5};
    for (int i = 0; i < 11; i++) sc.push_back(i >= 5 && i < 9 ? q[i - 5] : s * (0.3 * i - 1.1));
    for (int i = 0; i < 9; i++) sc.push_back(s * (0.7 - 0.2 * i));
    Run(2, sc);
    Run(1, {0, 0, 7, 6});
    Run(3, {1, 8});
    Args sa = {1, 8};
    for (int i = 0; i < 8; i++) sa.push_back(s * (0.05 * i * i - 0.4));
    Run(4, sa);
    Run(3, {0, 6});
    Args inc = {1, 2, 9, 9};
    const double qq[4] = {0.8, 0.0, 0.6, 0.0};
    for (int i = 0; i < 9; i++) inc.push_back(i >= 4 && i < 8 ? qq[i - 4] : 1.5 - 0.25 * i);
    for (int i = 0; i < 9; i++) inc.push_back(s * (0.125 * i - 0.3));
    Run(5, inc);
    Run(34, inc);
    Args gi = {1, 2, 9, 9};
    for (int i = 0; i < 9; i++) gi.push_back(inc[4 + i]);
    Run(5, inc);
    // The new state of the increment row above against the old state.
    Args xn = {1, 2, 9, 9, -9, 1.25, 1.75, 1.1};
    const double qn[4] = {0.6, 0.8 * s, 0.0, 0.0};
    for (int i = 0; i < 4; i++) xn.push_back(qn[i]);
    xn.push_back(-0.5);
    for (int i = 0; i < 9; i++) xn.push_back(inc[4 + i]);
    Run(6, xn);
    Run(7, {1, 8, -1.75});
    Run(8, {2, 9, 0.5});
    Args mv = {1, 8, 2.5};
    for (int i = 0; i < 8; i++) mv.push_back(s * (0.6 - 0.15 * i));
    Run(9, mv);
    Run(10, {2, 9, -3});
    Args td = {1, 7};
    for (int i = 0; i < 7; i++) td.push_back(s * (0.2 * i - 0.5));
    for (int i = 0; i < 7; i++) td.push_back(s * (1 - 0.3 * i));
    Run(11, td);
    Run(12, {0, 6});
    Run(12, {2, 8});
    Run(17, {});
    Run(14, {-0.5});
    Run(18, {0.01});
    Run(16, {0.02});
    Run(16, {0});
    Run(15, {});
    Run(18, {0.1});
    Run(13, {});
    Run(31, {});
    Run(42, {});
    Run(41, {});
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    dir = argv[1];
    std::cout << std::setprecision(17);
    Run(0, {});
    Run(31, {});
    Run(44, {});
    Run(40, {11});
    Run(22, {0.1, -0.3, 0.2});
    Run(53, {0.4, -0.2, 0.9});
    Run(23, {-0.7, 0.03, 0.4});
    Run(54, {0.2, 0.5, -0.1});
    Run(24, {2.5});
    Run(25, {0.5, 0.01, -0.02, 0.01, 0.7, 0.03, -0.02, 0.03, 0.9});
    Run(26, {0.9, -0.8, 0.7, 0.6, 0, 0.8, 0});
    Run(27, {4, -5, 6});
    Run(55, {-1, 0.5, 2});
    Run(43, {5, 4});
    Run(46, {});
    Hooks(1);
    Run(53, {0.4, -0.2, 0.9});
    Run(45, {});
    Run(36, {});
    Run(36, {});
    Run(37, {1, 0.5, -1, 2});
    Run(56, {1, 0.25, 0, -1});
    Run(37, {0, -3, 1, 0.25});
    Run(7, {1, 8, 2});
    Run(8, {0, 6, -1});
    Run(14, {1.5});
    Run(38, {1});
    Run(7, {1, 8, 2});
    Run(32, {1, 9});
    Run(33, {2, 8});
    Run(35, {0.1, 0.2, 0.3, 1, 2, -3, 0.5, -0.25, 1, 0, 0, 0, 0, 1, 0, 0, 0});
    Run(35, {2, -1, 0.5, 1, 2, -3, 0.5, -0.25, 1, 1, 0.5, 0.5, 0.5, 0.6, 0.8, 0, 0});
    Run(19, {1});
    Run(31, {});
    Hooks(-0.5);
    Run(19, {0});
    Run(31, {});
    Run(50, {0.6, 0, 0.8, 0});
    Run(51, {0.1, 0.2, -0.3, 0.4});
    Run(52, {-0.1, 0.05, 0.3, 0.2});
    Run(46, {});
    Run(29, {});
    Run(28, {});
    Run(0, {});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/rot.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/rot"
"$out/rot" "$out" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//' "$out/fea-node-rot.json"
