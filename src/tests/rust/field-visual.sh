#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-visual.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits, of the compiled extractors of
# chrono/fea/multiphysics/ChVisualDataExtractor.h.
#  0,D (node data), then for ExtractPos, ExtractPosDt, ExtractPosDt2,
#    ExtractTemperature, ExtractElectricPotential: found (1/0) and three
#    values (a scalar, then 0, 0; nothing found gives 0, 0, 0), then X, Y,
#    Z, Length of the three vector extractors (0 where nothing is found),
#    for D 0 a ChFieldDataPos3D, 1 a ChFieldDataTemperature, 2 a
#    ChFieldDataElectricPotential, 3 a ChFieldDataScalar.
#  1,K (tensor), the nine entries (row by row) of a tensor extractor of the
#    Pos3D data (the diagonal from the position, the lower triangle from the
#    velocity, the upper from the acceleration), then VonMises, Principal1,
#    Principal2, Principal3, I1, I2, I3.
#  2,0 (locations), IsDataAtNode and IsDataAtMaterialpoint of ExtractPos,
#    ExtractPos().X() and of the tensor extractor and its VonMises().
#  3,K (data), the count of data with their sizes and states, then of a
#    quaternion extractor of ChFieldDataGeneric<4> found (1/0) and the four
#    values (0 where nothing is found), and the same of its clone(): K 0
#    one datum of 4 states, 1 one of 3, 2 a compound of 3, 4 and again 4
#    states, 3 no data (null).
#  4,0 (locations), IsDataAtNode and IsDataAtMaterialpoint of the
#    quaternion extractor at DataAtNode and at DataAtMaterialpoint.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/visual.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <utility>
#include <vector>
#include "chrono/fea/multiphysics/ChVisualDataExtractor.h"

using namespace chrono;
using namespace chrono::fea;

class Tensor : public ChVisualDataExtractorMatrix33<Tensor, ChFieldDataPos3D, DataAtMaterialpoint> {
    ChMatrix33d ExtractImpl(const ChFieldDataPos3D* d) const override {
        ChFieldDataPos3D* m = const_cast<ChFieldDataPos3D*>(d);
        ChVector3d p = m->GetPos(), v = m->GetPosDt(), a = m->GetPosDt2();
        ChMatrix33d t;
        t << p.x(), a.x(), a.y(), v.x(), p.y(), a.z(), v.y(), v.z(), p.z();
        return t;
    }
};

template <class Location>
class Rotation : public ChVisualDataExtractorQuaternion<Rotation<Location>, ChFieldDataGeneric<4>, Location> {
    ChQuaternion<double> ExtractImpl(const ChFieldDataGeneric<4>* d) const override {
        auto s = const_cast<ChFieldDataGeneric<4>*>(d)->State();
        return ChQuaternion<double>(s(0), s(1), s(2), s(3));
    }
};

class Compound : public ChFieldDataStateless {
  public:
    std::vector<ChFieldDataState*> parts;
    ChFieldData* GetNthSubData(int n) override { return n < (int)parts.size() ? parts[n] : nullptr; }
};

void Row(int tag, int id, const std::vector<double>& v) {
    std::cout << tag << ',' << id;
    for (double x : v)
        std::cout << ',' << std::setprecision(17) << x;
    std::cout << '\n';
}

void Put(std::vector<double>& r, std::optional<double> s) {
    r.insert(r.end(), {s ? 1. : 0., s.value_or(0.), 0., 0.});
}
void Put(std::vector<double>& r, std::optional<ChVector3d> s) {
    ChVector3d v = s.value_or(VNULL);
    r.insert(r.end(), {s ? 1. : 0., v.x(), v.y(), v.z()});
}

int main() {
    ChFieldDataPos3D pos;
    pos.SetPos(ChVector3d(1, 2, 3));
    pos.SetPosDt(ChVector3d(-0.5, 0.25, 4));
    pos.SetPosDt2(ChVector3d(0.125, -2, 0.75));
    ChFieldDataTemperature temp;
    temp.T() = 300.5;
    ChFieldDataElectricPotential volt;
    volt.V() = -12.25;
    ChFieldDataScalar scalar;
    scalar.State()[0] = 7;
    std::vector<ChFieldData*> data = {&pos, &temp, &volt, &scalar};
    for (int d = 0; d < 4; ++d) {
        std::vector<double> r;
        Put(r, ExtractPos().Extract(data[d]));
        Put(r, ExtractPosDt().Extract(data[d]));
        Put(r, ExtractPosDt2().Extract(data[d]));
        Put(r, ExtractTemperature().Extract(data[d]));
        Put(r, ExtractElectricPotential().Extract(data[d]));
        for (auto s : {ExtractPos().X(), ExtractPos().Y(), ExtractPos().Z(), ExtractPos().Length(),
                       ExtractPosDt().X(), ExtractPosDt().Y(), ExtractPosDt().Z(), ExtractPosDt().Length(),
                       ExtractPosDt2().X(), ExtractPosDt2().Y(), ExtractPosDt2().Z(), ExtractPosDt2().Length()})
            r.push_back(s.Extract(data[d]).value_or(0));
        Row(0, d, r);
    }
    // Symmetric with eigenvalues apart, one with a negative eigenvalue, a
    // non-symmetric one (the lower triangle differs from the upper) and a
    // diagonal one.
    std::vector<std::vector<ChVector3d>> tensors = {
        {{4, 2, 9}, {1, 0.5, -0.25}, {1, 0.5, -0.25}},
        {{3, -5, 1}, {2, 0, 1.5}, {2, 0, 1.5}},
        {{2, 3, 7}, {0.5, -1, 0.25}, {4, 2, -3}},
        {{1.5, 6, 2.5}, {0, 0, 0}, {0, 0, 0}}};
    for (int k = 0; k < (int)tensors.size(); ++k) {
        ChFieldDataPos3D t;
        t.SetPos(tensors[k][0]);
        t.SetPosDt(tensors[k][1]);
        t.SetPosDt2(tensors[k][2]);
        ChMatrix33d m = Tensor().Extract(&t).value();
        std::vector<double> r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r.push_back(m(i, j));
        for (auto s : {Tensor().VonMises(), Tensor().Principal1(), Tensor().Principal2(), Tensor().Principal3(),
                       Tensor().I1(), Tensor().I2(), Tensor().I3()})
            r.push_back(s.Extract(&t).value());
        Row(1, k, r);
    }
    ExtractPos p;
    auto px = p.X();
    Tensor t;
    auto tv = t.VonMises();
    Row(2, 0, {(double)p.IsDataAtNode(), (double)p.IsDataAtMaterialpoint(), (double)px.IsDataAtNode(),
                        (double)px.IsDataAtMaterialpoint(), (double)t.IsDataAtNode(), (double)t.IsDataAtMaterialpoint(),
                        (double)tv.IsDataAtNode(), (double)tv.IsDataAtMaterialpoint()});
    ChFieldDataGeneric<4> q1, q2;
    ChFieldDataGeneric<3> v3;
    q1.State() << 0.5, -0.25, 1.5, 2;
    q2.State() << 9, 8, 7, 6;
    v3.State() << 1, 2, 3;
    Compound all;
    all.parts = {&v3, &q1, &q2};
    Rotation<DataAtNode> at_node;
    Rotation<DataAtMaterialpoint> at_point;
    std::vector<std::pair<ChFieldData*, std::vector<ChFieldDataState*>>> sets = {
        {&q1, {&q1}}, {&v3, {&v3}}, {&all, all.parts}, {nullptr, {}}};
    for (int k = 0; k < 4; ++k) {
        std::vector<double> r = {(double)sets[k].second.size()};
        for (auto* part : sets[k].second) {
            r.push_back(part->GetNumCoordsPosLevel());
            for (unsigned int i = 0; i < part->GetNumCoordsPosLevel(); ++i)
                r.push_back(part->State()(i));
        }
        std::unique_ptr<ChVisualDataExtractorQuaternionBase> copy(
            static_cast<ChVisualDataExtractorQuaternionBase*>(at_point.clone()));
        for (auto s : {at_node.Extract(sets[k].first), copy->Extract(sets[k].first)}) {
            auto q = s.value_or(ChQuaternion<double>(0, 0, 0, 0));
            r.insert(r.end(), {s ? 1. : 0., q.e0(), q.e1(), q.e2(), q.e3()});
        }
        Row(3, k, r);
    }
    Row(4, 0, {(double)at_node.IsDataAtNode(), (double)at_node.IsDataAtMaterialpoint(), (double)at_point.IsDataAtNode(),
               (double)at_point.IsDataAtMaterialpoint()});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/visual.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/visual"
"$out/visual" > "$out/cpp.csv"
