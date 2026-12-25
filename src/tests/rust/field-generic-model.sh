#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-generic-model.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: the calls of ChFEModelImpl on
# models derived from ChFEModelGeneric and ChFEModelIntegrating of
# chrono/fea/multiphysics/ChFEModel.h, with states at the material points.
# Per case one input row and one row per result:
#   1, case, fields, (kind, size) per field, states per point, (kind, size)
#     per state, 1 when the element data is ChElementDataKRM, law (1 for
#     element matrices, 2 for point coefficients), nodes, per node its
#     position and per field fixed, State, StateDt; elements, per element
#     node count, node indices, quadrature order, for law 1 the row-major K, R and M; for law
#     2 per field k, r, m; per element, point and state fixed, mass, State,
#     StateDt, Load and acceleration; per field the offsets x and w; the
#     offsets of the model; time, c, the K, R and M factors, sizes nx and
#     nv, x, x2 [nx], v, w, a, dv [nv]. Kinds: 1 scalar, 2 vector, 3
#     temperature, 5 displacement, 6 generic.
#   2, case, GetNumCoordsPosLevel, GetNumCoordsVelLevel, then the offsets of
#     every point state after Setup;
#   3, case, x, v, T of IntStateGather over copies of x and v;
#   4, case, IntStateGatherAcceleration over a copy of a;
#   5, case, IntStateIncrement of x and dv into zeros;
#   6, case, IntStateGetIncrement of x2 and x into zeros;
#   7, case, IntLoadResidual_F(c) into zeros, with the node offsets in
#     node order;
#   8, case, IntLoadResidual_Mv(w, c) into zeros;
#   9, case, IntLoadLumpedMass_Md(c) into zeros, then the error;
#   10, case, element, Md_i and error of ElementIntLoadLumpedMass_Md;
#   11, case, element, 1 when GetKRM of its element data is not null, then
#     the variables (field * nodes + node) and the matrix after
#     LoadKRMMatrices;
#   12, case, per point state the variables q and f after
#     IntToDescriptor(v, w), then IntFromDescriptor into zeros;
#   13, case, GetChTime after IntStateScatter(x2, w, time + 1),
#     IntStateScatterAcceleration(a) and ForceToRest, then per point state
#     State, StateDt and, for a displacement, the acceleration;
#   14, case, the sizes of matpoints_data, matpoints_data_aux and nodes_data
#     of DataPerElement() and DataPerElement(3, 4), then per element those
#     of matpoints_data and nodes_data after SetupInitial.
# Law 1: Fi = -(K S + R dS/dt). Law 2, per field and component:
#   Fi_a = -s sum_b (k dN_a . dN_b S_b + r N_a N_b dS_b/dt), with the
#   matching K, R and M (m N_a N_b).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/model.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include "chrono/fea/multiphysics/ChFEModel.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChVariablesNode.h"

using namespace chrono;
using namespace chrono::fea;

typedef std::vector<double> Row;

// Repeatable values between -1.5 and 1.5.
static double value() {
    static unsigned int seed = 7;
    seed = (seed * 1103515245u + 12345u) & 0x7fffffffu;
    return (seed % 3001) / 1000.0 - 1.5;
}

static std::unique_ptr<ChFieldData> make_state(int kind, int n) {
    if (kind == 5)
        return std::make_unique<ChFieldDataPos3D>();
    if (n == 2)
        return std::make_unique<ChFieldDataGeneric<2>>();
    return std::make_unique<ChFieldDataGeneric<3>>();
}

// The states of a point: the first is nested one level deeper than the
// others and a stateless datum stands between them.
class Compound : public ChFieldDataStateless {
  public:
    std::vector<std::unique_ptr<ChFieldData>> parts;
    ChFieldData* GetNthSubData(int n) override { return n < (int)parts.size() ? parts[n].get() : nullptr; }
};

class PointStates : public ChMaterial {
  public:
    std::vector<std::pair<int, int>> kinds;
    std::unique_ptr<ChFieldData> CreateMaterialPointData() const override {
        if (kinds.empty())
            return nullptr;
        auto all = std::make_unique<Compound>();
        auto inner = std::make_unique<Compound>();
        inner->parts.push_back(make_state(kinds[0].first, kinds[0].second));
        all->parts.push_back(std::move(inner));
        all->parts.push_back(std::make_unique<ChFieldDataStateless>());
        for (size_t i = 1; i < kinds.size(); ++i)
            all->parts.push_back(make_state(kinds[i].first, kinds[i].second));
        return all;
    }
};

struct Law {
    std::map<ChFieldElement*, std::array<ChMatrixDynamic<>, 3>> matrices;
    std::vector<std::array<double, 3>> coefficients;
};

template <class Fields, class Data>
class ByElement : public ChFEModelGeneric<Fields, ChFieldDataNONE, Data> {
  public:
    using Base = ChFEModelGeneric<Fields, ChFieldDataNONE, Data>;
    using DataPerElement = typename Base::DataPerElement;
    static constexpr int law_kind = 1;
    Law law;
    std::shared_ptr<PointStates> material = std::make_shared<PointStates>();
    ByElement(typename tuple_as_sharedptr<Fields>::type f) : Base(f) {}
    std::shared_ptr<ChMaterial> GetMaterial() override { return material; }
    void ElementComputeInternalLoads(std::shared_ptr<ChFieldElement> e, DataPerElement&, ChVectorDynamic<>& Fi) override {
        int size = this->GetNumPerNodeCoordsVelLevel() * e->GetNumNodes();
        ChVectorDynamic<> S(size), V(size), part;
        int at = 0;
        for (int f = 0; f < this->GetNumFields(); ++f) {
            this->GetFieldStateBlock(e, part, f);
            S.segment(at, part.size()) = part;
            this->GetFieldStateBlockDt(e, part, f);
            V.segment(at, part.size()) = part;
            at += (int)part.size();
        }
        auto& m = law.matrices.at(e.get());
        Fi = -(m[0] * S + m[1] * V);
    }
    void ElementComputeKRMmatrices(std::shared_ptr<ChFieldElement> e, DataPerElement&, ChMatrixRef H, double K, double R,
                                   double M) override {
        auto& m = law.matrices.at(e.get());
        H = K * m[0] + R * m[1] + M * m[2];
    }
};

template <class Fields, class Data>
class ByPoint : public ChFEModelIntegrating<Fields, ChFieldDataNONE, Data> {
  public:
    using Base = ChFEModelIntegrating<Fields, ChFieldDataNONE, Data>;
    using DataPerElement = typename Base::DataPerElement;
    static constexpr int law_kind = 2;
    Law law;
    std::shared_ptr<PointStates> material = std::make_shared<PointStates>();
    ByPoint(typename tuple_as_sharedptr<Fields>::type f) : Base(f) {}
    std::shared_ptr<ChMaterial> GetMaterial() override { return material; }
    void PointComputeInternalLoads(std::shared_ptr<ChFieldElement> e, DataPerElement& data, const int, ChVector3d& eta,
                                   const double s, ChVectorDynamic<>& Fi) override {
        ChMatrixDynamic<> dNdX, S, V;
        ChRowVectorDynamic<> N;
        e->ComputedNdX(eta, dNdX);
        e->ComputeN(eta, N);
        int nodes = e->GetNumNodes(), at = 0;
        for (int f = 0; f < this->GetNumFields(); ++f) {
            this->GetFieldPackedStateBlock(e, data, S, f);
            this->GetFieldPackedStateBlockDt(e, data, V, f);
            int n = (int)S.rows();
            for (int a = 0; a < nodes; ++a)
                for (int b = 0; b < nodes; ++b)
                    for (int i = 0; i < n; ++i)
                        Fi(at + a * n + i) -= s * (law.coefficients[f][0] * dNdX.col(a).dot(dNdX.col(b)) * S(i, b) +
                                                   law.coefficients[f][1] * N(a) * N(b) * V(i, b));
            at += n * nodes;
        }
    }
    void PointComputeKRMmatrices(std::shared_ptr<ChFieldElement> e, DataPerElement&, const int, ChVector3d& eta,
                                 ChMatrixRef H, double K, double R, double M) override {
        ChMatrixDynamic<> dNdX;
        ChRowVectorDynamic<> N;
        e->ComputedNdX(eta, dNdX);
        e->ComputeN(eta, N);
        int nodes = e->GetNumNodes(), at = 0;
        for (int f = 0; f < this->GetNumFields(); ++f) {
            int n = this->GetField(f)->GetNumFieldCoordsVelLevel();
            for (int a = 0; a < nodes; ++a)
                for (int b = 0; b < nodes; ++b)
                    for (int i = 0; i < n; ++i)
                        H(at + a * n + i, at + b * n + i) +=
                            K * law.coefficients[f][0] * dNdX.col(a).dot(dNdX.col(b)) +
                            (R * law.coefficients[f][1] + M * law.coefficients[f][2]) * N(a) * N(b);
            at += n * nodes;
        }
    }
};

static void print(int kind, int id, const Row& row) {
    std::cout << kind << ',' << id;
    for (double v : row)
        std::cout << ',' << v;
    std::cout << '\n';
}

template <class V>
static void append(Row& row, const V& v) {
    for (int i = 0; i < v.size(); ++i)
        row.push_back(v(i));
}

template <class Model>
struct Open : Model {
    using Model::Model;
    using Model::element_datamap;
};

typedef std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> Nodes;

static void set_nodes(ChFieldElementHexahedron8& e, const Nodes& nodes, const std::vector<int>& ids) {
    std::array<std::shared_ptr<ChNodeFEAfieldXYZ>, 8> list;
    for (int i = 0; i < 8; ++i)
        list[i] = nodes[ids[i]];
    e.SetNodes(list);
}

static void set_nodes(ChFieldElementTetrahedron4& e, const Nodes& nodes, const std::vector<int>& ids) {
    e.SetNodes(nodes[ids[0]], nodes[ids[1]], nodes[ids[2]], nodes[ids[3]]);
}

template <class M, class Element, class Fields>
static void run(int id, Fields fields, std::vector<std::pair<int, int>> kinds, std::vector<std::pair<int, int>> states,
                std::vector<ChVector3d> positions, std::vector<std::vector<int>> connectivity,
                std::vector<int> orders = {}) {
    typedef Open<M> Model;
    ChSystemNSC sys;
    auto model = std::make_shared<Model>(fields);
    sys.Add(model);
    model->material->kinds = states;
    int per_node = 0;
    Row in = {(double)kinds.size()};
    for (auto& k : kinds) {
        in.insert(in.end(), {(double)k.first, (double)k.second});
        per_node += k.second;
    }
    in.push_back((double)states.size());
    for (auto& k : states)
        in.insert(in.end(), {(double)k.first, (double)k.second});

    // The map of the model has no fixed order: the elements take their
    // nodes in the order in which the model walks them.
    std::vector<std::shared_ptr<Element>> elements;
    for (size_t e = 0; e < connectivity.size(); ++e)
        model->AddElement(chrono_types::make_shared<Element>());
    for (auto it = model->CreateIteratorOnElements(); !it->is_end(); it->next())
        elements.push_back(std::dynamic_pointer_cast<Element>(it->get_element()));

    Nodes nodes;
    for (auto& p : positions)
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(p));
    for (auto& n : nodes)
        for (int f = 0; f < model->GetNumFields(); ++f)
            model->GetField(f)->AddNode(n);
    for (size_t e = 0; e < elements.size(); ++e)
        set_nodes(*elements[e], nodes, connectivity[e]);
    for (size_t e = 0; e < orders.size(); ++e)
        elements[e]->SetQuadratureOrder(orders[e]);

    bool krm = model->ElementData(elements[0]).element_data.GetKRM() != nullptr;
    in.insert(in.end(), {krm ? 1. : 0., (double)Model::law_kind, (double)nodes.size()});
    int count = 0;
    for (size_t n = 0; n < nodes.size(); ++n) {
        in.insert(in.end(), {positions[n].x(), positions[n].y(), positions[n].z()});
        for (int f = 0; f < model->GetNumFields(); ++f) {
            auto* d = model->GetField(f)->GetNodeDataPointer(nodes[n]);
            bool fixed = count++ % 5 == 1;
            for (int i = 0; i < kinds[f].second; ++i) {
                d->State()(i) = value();
                d->StateDt()(i) = value();
            }
            d->SetFixed(fixed);
            in.push_back(fixed);
            append(in, d->State());
            append(in, d->StateDt());
        }
    }
    in.push_back((double)elements.size());
    for (size_t e = 0; e < elements.size(); ++e) {
        in.push_back((double)connectivity[e].size());
        for (int n : connectivity[e])
            in.push_back(n);
        in.push_back(elements[e]->GetQuadratureOrder());
        if (Model::law_kind == 1) {
            int size = per_node * (int)connectivity[e].size();
            for (int k = 0; k < 3; ++k) {
                ChMatrixDynamic<> m(size, size);
                for (int i = 0; i < size; ++i)
                    for (int j = 0; j < size; ++j) {
                        m(i, j) = value() + (k == 2 && i == j ? 4 : 0);
                        in.push_back(m(i, j));
                    }
                model->law.matrices[elements[e].get()][k] = m;
            }
        }
    }
    if (Model::law_kind == 2)
        for (size_t f = 0; f < kinds.size(); ++f) {
            std::array<double, 3> c = {2 + value(), 1.75 + value(), 3 + value()};
            model->law.coefficients.push_back(c);
            in.insert(in.end(), c.begin(), c.end());
        }

    model->SetupInitial();
    std::vector<ChFieldDataState*> all;
    std::vector<int> kind_of;
    for (auto it = model->CreateIteratorOnElements(); !it->is_end(); it->next())
        for (int p = 0; p < it->get_element()->GetNumMaterialPoints(); ++p) {
            size_t k = 0;
            if (auto* data = it->get_data_per_matpoint(p))
                data->ForEach([&](ChFieldData* d) {
                    if (auto* s = dynamic_cast<ChFieldDataState*>(d)) {
                        kind_of.push_back(states[k++].first);
                        all.push_back(s);
                    }
                });
        }
    for (size_t s = 0; s < all.size(); ++s) {
        ChVectorDynamic<> a(all[s]->GetNumCoordsVelLevel());
        for (int i = 0; i < a.size(); ++i) {
            all[s]->State()(i) = value();
            all[s]->StateDt()(i) = value();
            all[s]->Load()(i) = value();
            a(i) = value();
        }
        bool fixed = s % 4 == 2;
        double mass = 0;
        if (auto* d = dynamic_cast<ChFieldDataPos3D*>(all[s])) {
            mass = 2 + value();
            static_cast<ChVariablesNode&>(d->GetVariable()).SetNodeMass(mass);
            d->SetPosDt2(ChVector3d(a(0), a(1), a(2)));
        }
        all[s]->SetFixed(fixed);
        in.insert(in.end(), {fixed ? 1. : 0., mass});
        append(in, all[s]->State());
        append(in, all[s]->StateDt());
        append(in, all[s]->Load());
        append(in, a);
    }

    // The points first in the system vectors, then the fields.
    unsigned int off_x = 2, off_w = 3;
    model->SetOffset_x(off_x);
    model->SetOffset_w(off_w);
    model->Setup();
    unsigned int nx = off_x + model->GetNumCoordsPosLevel() + 1, nv = off_w + model->GetNumCoordsVelLevel() + 2;
    for (int f = 0; f < model->GetNumFields(); ++f) {
        auto field = model->GetField(f);
        field->SetOffset_x(nx);
        field->SetOffset_w(nv);
        in.insert(in.end(), {(double)nx, (double)nv});
        field->Setup();
        // The map of the field has no fixed order: the nodes take their
        // offsets in the order of the input.
        unsigned int at = 0;
        for (auto& n : nodes) {
            auto* d = field->GetNodeDataPointer(n);
            d->DataSetOffsetPosLevel(nx + at);
            d->DataSetOffsetVelLevel(nv + at);
            if (!d->IsFixed())
                at += d->GetNumCoordsVelLevel();
        }
        nx += field->GetNumCoordsPosLevel();
        nv += field->GetNumCoordsVelLevel();
    }
    double time = 0.75, c = -1.25, K = 2, R = 0.5, Mf = 3;
    in.insert(in.end(), {(double)off_x, (double)off_w, time, c, K, R, Mf, (double)nx, (double)nv});
    auto state = [&](unsigned int n) {
        ChState s(n, nullptr);
        for (unsigned int i = 0; i < n; ++i)
            s(i) = value();
        append(in, s);
        return s;
    };
    auto delta = [&](unsigned int n) {
        ChStateDelta s(n, nullptr);
        for (unsigned int i = 0; i < n; ++i)
            s(i) = value();
        append(in, s);
        return s;
    };
    ChState x = state(nx), x2 = state(nx);
    ChStateDelta v = delta(nv), w = delta(nv), a = delta(nv), dv = delta(nv);
    print(1, id, in);

    Row out = {(double)model->GetNumCoordsPosLevel(), (double)model->GetNumCoordsVelLevel()};
    for (auto* s : all)
        out.insert(out.end(), {(double)s->DataGetOffsetPosLevel(), (double)s->DataGetOffsetVelLevel()});
    print(2, id, out);

    model->Update(time, UpdateFlags::UPDATE_ALL);
    ChState gx = x;
    ChStateDelta gv = v, ga = a;
    double T = -1;
    model->IntStateGather(off_x, gx, off_w, gv, T);
    out.clear();
    append(out, gx);
    append(out, gv);
    out.push_back(T);
    print(3, id, out);
    model->IntStateGatherAcceleration(off_w, ga);
    out.clear();
    append(out, ga);
    print(4, id, out);
    ChState xn(nx, nullptr);
    xn.setZero(nx, nullptr);
    model->IntStateIncrement(off_x, xn, x, off_w, dv);
    out.clear();
    append(out, xn);
    print(5, id, out);
    ChStateDelta dn(nv, nullptr);
    dn.setZero(nv, nullptr);
    model->IntStateGetIncrement(off_x, x2, x, off_w, dn);
    out.clear();
    append(out, dn);
    print(6, id, out);
    ChVectorDynamic<> r = ChVectorDynamic<>::Zero(nv);
    model->IntLoadResidual_F(off_w, r, c);
    out.clear();
    append(out, r);
    print(7, id, out);
    r.setZero();
    model->IntLoadResidual_Mv(off_w, r, w, c);
    out.clear();
    append(out, r);
    print(8, id, out);
    r.setZero();
    double error = 0;
    model->IntLoadLumpedMass_Md(off_w, r, error, c);
    out.clear();
    append(out, r);
    out.push_back(error);
    print(9, id, out);
    for (size_t e = 0; e < elements.size(); ++e) {
        ChVectorDynamic<> md;
        error = 0;
        model->ElementIntLoadLumpedMass_Md(elements[e], model->ElementData(elements[e]), md, error);
        out = {(double)e};
        append(out, md);
        out.push_back(error);
        print(10, id, out);
    }
    std::map<ChVariables*, int> variables;
    for (int f = 0; f < model->GetNumFields(); ++f)
        for (size_t n = 0; n < nodes.size(); ++n)
            variables[&model->GetField(f)->GetNodeDataPointer(nodes[n])->GetVariable()] = (int)(f * nodes.size() + n);
    model->LoadKRMMatrices(K, R, Mf);
    for (size_t e = 0; e < elements.size(); ++e) {
        auto* block = model->ElementData(elements[e]).element_data.GetKRM();
        out = {(double)e, block ? 1. : 0.};
        if (block) {
            for (unsigned int i = 0; i < block->GetNumVariables(); ++i)
                out.push_back(variables.at(block->GetVariable(i)));
            for (int i = 0; i < block->GetMatrix().rows(); ++i)
                for (int j = 0; j < block->GetMatrix().cols(); ++j)
                    out.push_back(block->GetMatrix()(i, j));
        }
        print(11, id, out);
    }
    ChVectorDynamic<> force = w, none;
    for (auto* s : all) {
        s->GetVariable().State().setZero();
        s->GetVariable().Force().setZero();
    }
    model->IntToDescriptor(off_w, v, force, 0, none, none);
    out.clear();
    for (auto* s : all) {
        append(out, s->GetVariable().State());
        append(out, s->GetVariable().Force());
    }
    ChStateDelta back(nv, nullptr);
    back.setZero(nv, nullptr);
    model->IntFromDescriptor(off_w, back, 0, none);
    append(out, back);
    print(12, id, out);
    model->IntStateScatter(off_x, x2, off_w, w, time + 1, UpdateFlags::UPDATE_ALL);
    model->IntStateScatterAcceleration(off_w, a);
    model->ForceToRest();
    out = {model->GetChTime()};
    for (size_t s = 0; s < all.size(); ++s) {
        append(out, all[s]->State());
        append(out, all[s]->StateDt());
        if (kind_of[s] == 5) {
            auto d = static_cast<ChFieldDataPos3D*>(all[s])->GetPosDt2();
            out.insert(out.end(), {d.x(), d.y(), d.z()});
        }
    }
    print(13, id, out);
    typename Model::DataPerElement empty, sized(3, 4);
    out = {(double)empty.matpoints_data.size(), (double)empty.matpoints_data_aux.size(), (double)empty.nodes_data.size(),
           (double)sized.matpoints_data.size(), (double)sized.matpoints_data_aux.size(), (double)sized.nodes_data.size()};
    for (auto& e : elements) {
        auto& data = model->ElementData(e);
        out.insert(out.end(), {(double)data.matpoints_data.size(), (double)data.nodes_data.size()});
    }
    print(14, id, out);
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<ChVector3d> bar;
    for (int i = 0; i < 3; ++i)
        for (int k = 0; k < 4; ++k)
            bar.push_back(ChVector3d(0.5 * i + 0.05 * k, (k == 1 || k == 2) ? 0.4 : 0.02 * i, k > 1 ? 0.3 + 0.03 * i : 0));
    // Hexahedra on the four nodes of two sections: bottom 0 to 3, top 4 to 7.
    std::vector<int> first = {0, 1, 2, 3, 4, 5, 6, 7}, second = {4, 5, 6, 7, 8, 9, 10, 11};
    std::vector<ChVector3d> one(bar.begin(), bar.begin() + 8);
    std::vector<ChVector3d> tets = {{0, 0, 0}, {1, 0.1, 0}, {0.2, 0.9, 0.1}, {0, 0.1, 1.1}, {0.8, 0.9, 1}};
    typedef std::tuple<ChFieldTemperature, ChFieldDisplacement3D> TX;
    run<ByPoint<TX, ChElementDataKRM>, ChFieldElementHexahedron8>(
        1, std::make_tuple(chrono_types::make_shared<ChFieldTemperature>(), chrono_types::make_shared<ChFieldDisplacement3D>()),
        {{3, 1}, {5, 3}}, {{6, 2}, {5, 3}}, one, {first});
    typedef std::tuple<ChFieldVector> V;
    run<ByElement<V, ChElementDataNONE>, ChFieldElementTetrahedron4>(
        2, std::make_tuple(chrono_types::make_shared<ChFieldVector>()), {{2, 3}}, {}, tets, {{1, 2, 3, 0}});
    typedef std::tuple<ChFieldDisplacement3D> X;
    run<ByPoint<X, ChElementDataKRM>, ChFieldElementHexahedron8>(
        3, std::make_tuple(chrono_types::make_shared<ChFieldDisplacement3D>()), {{5, 3}}, {{5, 3}}, bar, {first, second});
    typedef std::tuple<ChFieldScalar, ChFieldTemperature> ST;
    run<ByElement<ST, ChElementDataKRM>, ChFieldElementTetrahedron4>(
        4, std::make_tuple(chrono_types::make_shared<ChFieldScalar>(), chrono_types::make_shared<ChFieldTemperature>()),
        {{1, 1}, {3, 1}}, {{6, 3}, {6, 2}, {5, 3}}, tets, {{1, 2, 3, 0}, {1, 3, 2, 4}});
    // Quadrature orders other than the default 2 of a hexahedron.
    typedef std::tuple<ChFieldTemperature> T;
    run<ByPoint<T, ChElementDataKRM>, ChFieldElementHexahedron8>(
        5, std::make_tuple(chrono_types::make_shared<ChFieldTemperature>()), {{3, 1}}, {{6, 2}}, bar, {first, second}, {3, 1});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/model.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/model"
"$out/model" > "$out/cpp.csv"
