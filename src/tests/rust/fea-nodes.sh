#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-nodes.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv: case, operation code, argument count, arguments,
# then the outputs of the operation. Cases 0 to 5 are ChNodeFEAxyz,
# ChNodeFEAxyzD, ChNodeFEAxyzDD, ChNodeFEAxyzDDD, ChNodeFEAxyzP and
# ChNodeFEAcurv. The operation codes and the state dump are listed in
# rust/src/fea/elements/node.rs (Op and FeaNode::dump).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/nodes.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChNodeFEAcurv.h"
#include "chrono/fea/ChNodeFEAxyzDDD.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include <fstream>
#include <string>

using namespace chrono;
using namespace chrono::fea;
using Args = std::vector<double>;

// The protected rates of the curvature node.
struct Curv : public ChNodeFEAcurv {
    using ChNodeFEAcurv::ChNodeFEAcurv;
    ChVector3d Dt2(int k) const { return k == 0 ? m_rxx_dtdt : k == 1 ? m_ryy_dtdt : m_rzz_dtdt; }
    void SetDt2(int k, const ChVector3d& v) { (k == 0 ? m_rxx_dtdt : k == 1 ? m_ryy_dtdt : m_rzz_dtdt) = v; }
};

void Put(std::vector<double>& o, const ChVector3d& v) {
    o.push_back(v.x());
    o.push_back(v.y());
    o.push_back(v.z());
}
void PutVar(std::vector<double>& o, ChVariables& v) {
    for (unsigned int i = 0; i < v.GetDOF(); i++) o.push_back(v.State()(i));
    for (unsigned int i = 0; i < v.GetDOF(); i++) o.push_back(v.Force()(i));
    o.push_back(v.IsDisabled());
}
ChVector3d V3(const Args& a, size_t i) { return ChVector3d(a[i], a[i + 1], a[i + 2]); }

// One adapter per node class. Each operation returns its outputs.
struct Node {
    virtual ~Node() {}
    virtual ChNodeFEAbase& Base() = 0;
    virtual ChNodeBase& Plain() = 0;
    virtual std::vector<double> Dump() = 0;
    virtual void SetValue(int k, const Args& a, size_t i) = 0;
    virtual void SetDt(int k, const Args& a, size_t i) = 0;
    virtual void SetDt2(int k, const Args& a, size_t i) = 0;
    virtual void SetBlockFixed(int k, bool b) = 0;
    virtual void SetMass(double m) = 0;
    virtual void SetBlockMass(int k, const Args& a, size_t i) = 0;
    virtual void SetX0(const Args& a, size_t i) = 0;
    virtual void SetForce(const Args& a, size_t i) = 0;
    virtual std::vector<double> Counts() = 0;
    virtual ChLoadableUVW* Loadable() { return nullptr; }
    virtual void LoadableVariables(std::vector<ChVariables*>& v) {}
    virtual std::vector<double> Accumulators(int op, const Args& a) { return {}; }
    // ChArchiveOutJSON of the node object under the name "node".
    virtual void Archive(std::ostream& out) = 0;
    virtual void Restore(std::istream& in) = 0;
};

template <class T>
struct Slope : public Node {
    std::shared_ptr<T> n;
    int blocks;
    Slope(std::shared_ptr<T> node, int b) : n(node), blocks(b) {}
    ChNodeFEAbase& Base() override { return *n; }
    ChNodeBase& Plain() override { return *n; }
    ChLoadableUVW* Loadable() override { return n.get(); }
    void LoadableVariables(std::vector<ChVariables*>& v) override { n->LoadableGetVariables(v); }
    ChVector3d Value(int k) {
        if (k == 0) return n->GetPos();
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) return n->GetSlope1();
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) return n->GetSlope2();
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) return n->GetSlope3();
        return VNULL;
    }
    ChVector3d Dt(int k) {
        if (k == 0) return n->GetPosDt();
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) return n->GetSlope1Dt();
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) return n->GetSlope2Dt();
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) return n->GetSlope3Dt();
        return VNULL;
    }
    ChVector3d Dt2(int k) {
        if (k == 0) return n->GetPosDt2();
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) return n->GetSlope1Dt2();
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) return n->GetSlope2Dt2();
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) return n->GetSlope3Dt2();
        return VNULL;
    }
    ChVariables* Var(int k) {
        if (k == 0) return &n->Variables();
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) return &n->VariablesSlope1();
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) return &n->VariablesSlope2();
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) return &n->VariablesSlope3();
        return nullptr;
    }
    std::vector<double> Dump() override {
        std::vector<double> o;
        for (int k = 0; k < blocks; k++) {
            Put(o, Value(k));
            Put(o, Dt(k));
            Put(o, Dt2(k));
            PutVar(o, *Var(k));
            if (k == 0) {
                o.push_back(n->GetMass());
            } else {
                auto& m = static_cast<ChVariablesGenericDiagonalMass*>(Var(k))->GetMassDiagonal();
                o.push_back(m(0));
                o.push_back(m(1));
                o.push_back(m(2));
            }
        }
        Put(o, n->GetX0());
        Put(o, n->GetForce());
        o.push_back(n->IsFixed());
        o.push_back(n->GetNumCoordsPosLevelActive());
        return o;
    }
    void SetValue(int k, const Args& a, size_t i) override {
        if (k == 0) n->SetPos(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) n->SetSlope1(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) n->SetSlope2(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) n->SetSlope3(V3(a, i));
    }
    void SetDt(int k, const Args& a, size_t i) override {
        if (k == 0) n->SetPosDt(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) n->SetSlope1Dt(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) n->SetSlope2Dt(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) n->SetSlope3Dt(V3(a, i));
    }
    void SetDt2(int k, const Args& a, size_t i) override {
        if (k == 0) n->SetPosDt2(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) n->SetSlope1Dt2(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) n->SetSlope2Dt2(V3(a, i));
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) n->SetSlope3Dt2(V3(a, i));
    }
    void SetBlockFixed(int k, bool b) override {
        if constexpr (std::is_base_of<ChNodeFEAxyzD, T>::value) if (k == 1) n->SetSlope1Fixed(b);
        if constexpr (std::is_base_of<ChNodeFEAxyzDD, T>::value) if (k == 2) n->SetSlope2Fixed(b);
        if constexpr (std::is_base_of<ChNodeFEAxyzDDD, T>::value) if (k == 3) n->SetSlope3Fixed(b);
    }
    void Archive(std::ostream& out) override {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(*n, "node");
    }
    void Restore(std::istream& in) override {
        ChArchiveInJSON archive(in);
        archive >> CHNVP(*n, "node");
    }
    void SetMass(double m) override { n->SetMass(m); }
    void SetBlockMass(int k, const Args& a, size_t i) override {
        auto& m = static_cast<ChVariablesGenericDiagonalMass*>(Var(k))->GetMassDiagonal();
        m(0) = a[i];
        m(1) = a[i + 1];
        m(2) = a[i + 2];
    }
    void SetX0(const Args& a, size_t i) override { n->SetX0(V3(a, i)); }
    void SetForce(const Args& a, size_t i) override { n->SetForce(V3(a, i)); }
    std::vector<double> Counts() override {
        return {(double)n->GetNumCoordsPosLevel(), (double)n->GetNumCoordsVelLevel(),
                (double)n->GetNumCoordsPosLevelActive(), (double)n->GetNumCoordsVelLevelActive(),
                (double)n->GetLoadableNumCoordsPosLevel(), (double)n->GetLoadableNumCoordsVelLevel(),
                (double)n->GetNumFieldCoords(), (double)n->GetNumSubBlocks(), (double)n->GetSubBlockOffset(0),
                (double)n->GetSubBlockSize(0), (double)n->IsSubBlockActive(0), n->GetDensity(),
                (double)n->IsFixed(), (double)n->IsAllCoordsActive()};
    }
    std::vector<double> Accumulators(int op, const Args& a) override {
        if (op == 36) return {(double)n->AddAccumulator()};
        if (op == 37) n->AccumulateForce((unsigned int)a[0], V3(a, 1));
        if (op == 38) n->EmptyAccumulator((unsigned int)a[0]);
        if (op == 39) {
            std::vector<double> o;
            Put(o, n->GetAccumulatedForce((unsigned int)a[0]));
            return o;
        }
        return Dump();
    }
};

struct Field : public Node {
    std::shared_ptr<ChNodeFEAxyzP> n = std::make_shared<ChNodeFEAxyzP>(ChVector3d(0.5, -1, 2));
    ChNodeFEAbase& Base() override { return *n; }
    ChNodeBase& Plain() override { return *n; }
    std::vector<double> Dump() override {
        std::vector<double> o = {n->GetFieldVal(), n->GetFieldValDt(), n->GetLoad(), n->GetMass()};
        PutVar(o, n->Variables());
        Put(o, n->GetPos());
        o.push_back(n->IsFixed());
        return o;
    }
    void SetValue(int k, const Args& a, size_t i) override { n->SetFieldVal(a[i]); }
    void SetDt(int k, const Args& a, size_t i) override { n->SetFieldValDt(a[i]); }
    void SetDt2(int, const Args&, size_t) override {}
    void Archive(std::ostream& out) override {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(*n, "node");
    }
    void Restore(std::istream& in) override {
        ChArchiveInJSON archive(in);
        archive >> CHNVP(*n, "node");
    }
    void SetBlockFixed(int, bool) override {}
    void SetMass(double m) override { n->SetMass(m); }
    void SetBlockMass(int, const Args&, size_t) override {}
    void SetX0(const Args& a, size_t i) override { n->SetPos(V3(a, i)); }
    void SetForce(const Args& a, size_t i) override { n->SetLoad(a[i]); }
    std::vector<double> Counts() override {
        return {(double)n->GetNumCoordsPosLevel(), (double)n->GetNumCoordsVelLevel(),
                (double)n->GetNumCoordsPosLevelActive(), (double)n->GetNumCoordsVelLevelActive(), (double)n->IsFixed()};
    }
};

struct Curvature : public Node {
    std::shared_ptr<Curv> n = std::make_shared<Curv>(ChVector3d(0.1, 0.2, 0.3), ChVector3d(-0.4, 0.5, 0.6),
                                                     ChVector3d(0.7, -0.8, 0.9));
    ChNodeFEAbase& Base() override { return *n; }
    ChNodeBase& Plain() override { return *n; }
    std::vector<double> Dump() override {
        std::vector<double> o;
        Put(o, n->GetCurvatureXX());
        Put(o, n->GetCurvatureYY());
        Put(o, n->GetCurvatureZZ());
        Put(o, n->GetCurvatureXX_dt());
        Put(o, n->GetCurvatureYY_dt());
        Put(o, n->GetCurvatureZZ_dt());
        for (int k = 0; k < 3; k++) Put(o, n->Dt2(k));
        PutVar(o, n->Variables());
        for (int i = 0; i < 9; i++) o.push_back(n->GetMassDiagonal()(i));
        o.push_back(n->IsFixed());
        return o;
    }
    void SetValue(int k, const Args& a, size_t i) override {
        if (k == 0) n->SetCurvatureXX(V3(a, i));
        if (k == 1) n->SetCurvatureYY(V3(a, i));
        if (k == 2) n->SetCurvatureZZ(V3(a, i));
    }
    void SetDt(int k, const Args& a, size_t i) override {
        if (k == 0) n->SetCurvatureXX_dt(V3(a, i));
        if (k == 1) n->SetCurvatureYY_dt(V3(a, i));
        if (k == 2) n->SetCurvatureZZ_dt(V3(a, i));
    }
    void SetDt2(int k, const Args& a, size_t i) override { n->SetDt2(k, V3(a, i)); }
    void Archive(std::ostream& out) override {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(*n, "node");
    }
    void Restore(std::istream& in) override {
        ChArchiveInJSON archive(in);
        archive >> CHNVP(*n, "node");
    }
    void SetBlockFixed(int, bool) override {}
    void SetMass(double m) override { n->SetMass(m); }
    void SetBlockMass(int k, const Args& a, size_t i) override {
        for (int j = 0; j < 3; j++) n->GetMassDiagonal()(3 * k + j) = a[i + j];
    }
    void SetX0(const Args&, size_t) override {}
    void SetForce(const Args&, size_t) override {}
    std::vector<double> Counts() override {
        return {(double)n->GetNumCoordsPosLevel(), (double)n->GetNumCoordsVelLevel(),
                (double)n->GetNumCoordsPosLevelActive(), (double)n->GetNumCoordsVelLevelActive(), (double)n->IsFixed()};
    }
};

std::vector<std::unique_ptr<Node>> nodes;
std::string dir;

ChVectorDynamic<> Fill(size_t n, double base, double step) {
    ChVectorDynamic<> v(n);
    for (size_t i = 0; i < n; i++) v(i) = base + step * i;
    return v;
}

void Run(int c, int op, Args a) {
    Node& node = *nodes[c];
    ChNodeFEAbase& b = node.Base();
    ChNodeBase& p = node.Plain();
    std::vector<double> o;
    auto vec = [](const Args& a, size_t i, size_t n) {
        ChVectorDynamic<> v(n);
        for (size_t j = 0; j < n; j++) v(j) = a[i + j];
        return v;
    };
    auto out = [&](const ChVectorDynamic<>& v) {
        for (int i = 0; i < v.size(); i++) o.push_back(v(i));
    };
    double t = 0;
    switch (op) {
        case 1: {
            ChState x(Fill((size_t)a[2], -9, 0), nullptr);
            ChStateDelta v(Fill((size_t)a[3], -9, 0), nullptr);
            p.NodeIntStateGather((unsigned)a[0], x, (unsigned)a[1], v, t);
            out(x);
            out(v);
            break;
        }
        case 2: {
            ChState x(vec(a, 4, (size_t)a[2]), nullptr);
            ChStateDelta v(vec(a, 4 + (size_t)a[2], (size_t)a[3]), nullptr);
            p.NodeIntStateScatter((unsigned)a[0], x, (unsigned)a[1], v, t);
            break;
        }
        case 3: {
            ChStateDelta v(Fill((size_t)a[1], -9, 0), nullptr);
            p.NodeIntStateGatherAcceleration((unsigned)a[0], v);
            out(v);
            break;
        }
        case 4: {
            ChStateDelta v(vec(a, 2, (size_t)a[1]), nullptr);
            p.NodeIntStateScatterAcceleration((unsigned)a[0], v);
            break;
        }
        case 5:
        case 34: {
            size_t n = (size_t)a[2];
            ChState x(vec(a, 3, n), nullptr), xn(Fill(n, -9, 0), nullptr);
            ChStateDelta dv(vec(a, 3 + n, n), nullptr);
            if (op == 5) p.NodeIntStateIncrement((unsigned)a[0], xn, x, (unsigned)a[1], dv);
            else node.Loadable()->LoadableStateIncrement((unsigned)a[0], xn, x, (unsigned)a[1], dv);
            out(xn);
            break;
        }
        case 6: {
            size_t n = (size_t)a[2];
            ChState xn(vec(a, 3, n), nullptr), x(vec(a, 3 + n, n), nullptr);
            ChStateDelta dv(Fill(n, -9, 0), nullptr);
            p.NodeIntStateGetIncrement((unsigned)a[0], xn, x, (unsigned)a[1], dv);
            out(dv);
            break;
        }
        case 7:
        case 8: {
            ChVectorDynamic<> r = Fill((size_t)a[1], 0.5, 1);
            if (op == 7) p.NodeIntLoadResidual_F((unsigned)a[0], r, a[2]);
            else p.NodeIntLoadResidual_F_applied((unsigned)a[0], r, a[2]);
            out(r);
            break;
        }
        case 9: {
            size_t n = (size_t)a[1];
            ChVectorDynamic<> r = Fill(n, 0.5, 1), w = vec(a, 3, n);
            p.NodeIntLoadResidual_Mv((unsigned)a[0], r, w, a[2]);
            out(r);
            break;
        }
        case 10: {
            size_t n = (size_t)a[1];
            ChVectorDynamic<> md = Fill(n, 0, 0.25);
            double error = 0.125;
            p.NodeIntLoadLumpedMass_Md((unsigned)a[0], md, error, a[2]);
            out(md);
            o.push_back(error);
            break;
        }
        case 11: {
            size_t n = (size_t)a[1];
            ChStateDelta v(vec(a, 2, n), nullptr);
            ChVectorDynamic<> r = vec(a, 2 + n, n);
            p.NodeIntToDescriptor((unsigned)a[0], v, r);
            break;
        }
        case 12: {
            ChStateDelta v(Fill((size_t)a[1], -9, 0), nullptr);
            p.NodeIntFromDescriptor((unsigned)a[0], v);
            out(v);
            break;
        }
        case 13: p.VariablesFbReset(); break;
        case 14: p.VariablesFbLoadForces(a[0]); break;
        case 15: p.VariablesQbLoadSpeed(); break;
        case 16: p.VariablesQbSetSpeed(a[0]); break;
        case 17: p.VariablesFbIncrementMq(); break;
        case 18: p.VariablesQbIncrementPosition(a[0]); break;
        case 19: b.SetFixed(a[0] != 0); break;
        case 20: node.SetBlockFixed((int)a[0], a[1] != 0); break;
        case 21: node.SetValue((int)a[0], a, 1); break;
        case 22: node.SetDt((int)a[0], a, 1); break;
        case 23: node.SetDt2((int)a[0], a, 1); break;
        case 24: node.SetMass(a[0]); break;
        case 25: node.SetBlockMass((int)a[0], a, 1); break;
        case 26: node.SetX0(a, 0); break;
        case 27: node.SetForce(a, 0); break;
        case 28: b.Relax(); break;
        case 29: b.ForceToRest(); break;
        case 30: b.SetupInitial(nullptr); break;
        case 31: o = node.Counts(); break;
        case 32:
        case 33: {
            ChState s(Fill((size_t)a[1], -9, 0), nullptr);
            ChStateDelta sv(Fill((size_t)a[1], -9, 0), nullptr);
            if (op == 32) {
                node.Loadable()->LoadableGetStateBlockPosLevel((int)a[0], s);
                out(s);
            } else {
                node.Loadable()->LoadableGetStateBlockVelLevel((int)a[0], sv);
                out(sv);
            }
            break;
        }
        case 35: {
            size_t n = (size_t)a[3];
            ChVectorDynamic<> q = Fill(n, -9, 0), f = vec(a, 4, n);
            double det = -9;
            node.Loadable()->ComputeNF(a[0], a[1], a[2], q, det, f, nullptr, nullptr);
            out(q);
            o.push_back(det);
            break;
        }
        case 36:
        case 37:
        case 38:
        case 39: o = node.Accumulators(op, a); break;
        case 40: b.SetIndex((unsigned)a[0]); o = {(double)b.GetIndex()}; break;
        case 41: {
            std::vector<ChVariables*> vars;
            node.LoadableVariables(vars);
            o.push_back((double)vars.size());
            for (auto v : vars) o.push_back(v->GetDOF());
            break;
        }
        case 42: {
            ChSystemDescriptor d;
            p.InjectVariables(d);
            o.push_back((double)d.GetVariables().size());
            for (auto v : d.GetVariables()) o.push_back(v->GetDOF());
            break;
        }
        case 43: p.NodeSetOffsetPosLevel((unsigned)a[0]); p.NodeSetOffsetVelLevel((unsigned)a[1]); break;
        case 44: o = {(double)b.SupportsCheckpoint()}; break;
        case 45: {
            // Write the archive, change the node, then read the archive back.
            const std::string path = dir + "/fea-nodes-" + std::to_string(c) + ".json";
            {
                std::ofstream out(path);
                node.Archive(out);
            }
            Args z = {0, 9, 9, 9};
            node.SetValue(0, z, 1);
            node.SetDt(0, z, 1);
            std::ifstream in(path);
            node.Restore(in);
            break;
        }
    }
    if (op != 0 && o.empty() && op != 36) o = node.Dump();
    if (op == 0) o = node.Dump();
    std::cout << c << ',' << op << ',' << a.size();
    for (double x : a) std::cout << ',' << x;
    for (double x : o) std::cout << ',' << x;
    std::cout << '\n';
}

// The state hooks of a node with n coordinates at offsets 2 and 1.
void Hooks(int c, int n, double s) {
    const int L = n + 4;
    Run(c, 1, {2, 1, (double)L, (double)L});
    Args sc = {2, 1, (double)L, (double)L};
    for (int i = 0; i < L; i++) sc.push_back(s * (0.3 * i - 1.1));
    for (int i = 0; i < L; i++) sc.push_back(s * (0.7 - 0.2 * i));
    Run(c, 2, sc);
    Run(c, 1, {0, 0, (double)n, (double)n});
    Run(c, 3, {1, (double)(n + 1)});
    Args sa = {1, (double)(n + 2)};
    for (int i = 0; i < n + 2; i++) sa.push_back(s * (0.05 * i * i - 0.4));
    Run(c, 4, sa);
    Run(c, 3, {0, (double)n});
    Args inc = {1, 2, (double)(n + 3)};
    for (int i = 0; i < n + 3; i++) inc.push_back(1.5 - 0.25 * i);
    for (int i = 0; i < n + 3; i++) inc.push_back(s * (0.125 * i - 0.3));
    Run(c, 5, inc);
    Run(c, 6, inc);
    Run(c, 7, {1, (double)(n + 2), -1.75});
    Run(c, 8, {2, (double)(n + 3), 0.5});
    Args mv = {1, (double)(n + 2), 2.5};
    for (int i = 0; i < n + 2; i++) mv.push_back(s * (0.6 - 0.15 * i));
    Run(c, 9, mv);
    Run(c, 10, {2, (double)(n + 3), -3});
    Args td = {1, (double)(n + 1)};
    for (int i = 0; i < n + 1; i++) td.push_back(s * (0.2 * i - 0.5));
    for (int i = 0; i < n + 1; i++) td.push_back(s * (1 - 0.3 * i));
    Run(c, 11, td);
    Run(c, 12, {0, (double)n});
    Run(c, 12, {2, (double)(n + 2)});
    Run(c, 17, {});
    Run(c, 14, {-0.5});
    Run(c, 18, {0.01});
    Run(c, 16, {0.02});
    Run(c, 16, {0});
    Run(c, 15, {});
    Run(c, 13, {});
    Run(c, 31, {});
    Run(c, 42, {});
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    dir = argv[1];
    std::cout << std::setprecision(17);
    nodes.emplace_back(new Slope<ChNodeFEAxyz>(std::make_shared<ChNodeFEAxyz>(ChVector3d(1, 2, 3)), 1));
    nodes.emplace_back(new Slope<ChNodeFEAxyzD>(
        std::make_shared<ChNodeFEAxyzD>(ChVector3d(-1, 0.5, 2), ChVector3d(0.6, 0.8, 0)), 2));
    nodes.emplace_back(new Slope<ChNodeFEAxyzDD>(
        std::make_shared<ChNodeFEAxyzDD>(ChVector3d(0.25, -2, 1), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1)), 3));
    nodes.emplace_back(new Slope<ChNodeFEAxyzDDD>(std::make_shared<ChNodeFEAxyzDDD>(ChVector3d(3, 1, -1)), 4));
    nodes.emplace_back(new Field());
    nodes.emplace_back(new Curvature());
    const int coords[] = {3, 6, 9, 12, 1, 9};
    for (int c = 0; c < 6; c++) {
        const int nb = c < 4 ? c + 1 : c == 4 ? 1 : 3;
        const int n = coords[c];
        Run(c, 0, {});
        Run(c, 31, {});
        Run(c, 44, {});
        Run(c, 40, {(double)(7 + c)});
        // Values, rates and masses of every block.
        for (int k = 0; k < nb; k++) {
            Run(c, 21, {(double)k, 0.5 + k, -0.25 * k, 1.5 - k});
            Run(c, 22, {(double)k, 0.1 * k - 0.3, 0.2, -0.05 * k});
            Run(c, 23, {(double)k, -0.7, 0.03 * k, 0.4});
            if (c != 4 && k > 0) Run(c, 25, {(double)k, 0.5 * k, 1.5, 2.0 + k});
        }
        if (c == 5) Run(c, 25, {0, 0.75, 1.25, 1.75});
        Run(c, 24, {2.5});
        Run(c, 26, {0.9, -0.8, 0.7});
        Run(c, 27, {4, -5, 6});
        Run(c, 43, {(double)(5 + c), (double)(4 + c)});
        Hooks(c, n, 1);
        Run(c, 45, {});
        if (c < 4) {
            // Accumulated forces, loads and the slope locks.
            Run(c, 36, {});
            Run(c, 36, {});
            Run(c, 37, {1, 0.5, -1, 2});
            Run(c, 37, {0, -3, 1, 0.25});
            Run(c, 37, {1, 1, 1, 1});
            Run(c, 39, {1});
            Run(c, 7, {1, (double)(n + 2), 2});
            Run(c, 14, {1.5});
            Run(c, 38, {1});
            Run(c, 39, {1});
            Run(c, 8, {0, (double)n, -1});
            Run(c, 32, {1, (double)(n + 2)});
            Run(c, 33, {2, (double)(n + 2)});
            Args nf = {0.1, 0.2, 0.3, (double)n};
            for (int i = 0; i < n; i++) nf.push_back(1.0 + 0.5 * i);
            Run(c, 35, nf);
            Run(c, 41, {});
            for (int k = 1; k < nb; k++) {
                Run(c, 20, {(double)k, 1});
                Run(c, 31, {});
                Hooks(c, n, -0.5);
                Args nf2 = {0, 0, 0, (double)n};
                for (int i = 0; i < n; i++) nf2.push_back(2.0 - 0.25 * i);
                Run(c, 35, nf2);
                Run(c, 41, {});
                Args li = {0, 1, (double)(n + 1)};
                for (int i = 0; i < n + 1; i++) li.push_back(0.1 * i);
                for (int i = 0; i < n + 1; i++) li.push_back(1 - 0.1 * i);
                Run(c, 34, li);
                Run(c, 32, {0, (double)n});
            }
            Run(c, 30, {});
            Run(c, 31, {});
            Run(c, 19, {1});
            Run(c, 31, {});
            Hooks(c, n, 0.25);
            Run(c, 41, {});
            Run(c, 19, {0});
            Run(c, 31, {});
            for (int k = 1; k < nb; k++) Run(c, 20, {(double)k, 0});
            Run(c, 31, {});
            Run(c, 30, {});
            Run(c, 31, {});
            // Only the first gradient fixed: SetupInitial of xyzDD and xyzDDD frees it again.
            if (nb > 1) {
                Run(c, 20, {1, 1});
                Run(c, 30, {});
                Run(c, 31, {});
                Run(c, 20, {1, 0});
            }
        } else {
            Run(c, 19, {1});
            Hooks(c, n, 0.25);
            Run(c, 19, {0});
            Run(c, 31, {});
        }
        // Relax of a moving node, then ForceToRest and Relax of a node at rest.
        Run(c, 22, {0, 0.3, -0.2, 0.1});
        Run(c, 28, {});
        Run(c, 0, {});
        Run(c, 29, {});
        Run(c, 28, {});
        Run(c, 0, {});
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/nodes.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/nodes"
"$out/nodes" "$out" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//' "$out"/fea-nodes-?.json
