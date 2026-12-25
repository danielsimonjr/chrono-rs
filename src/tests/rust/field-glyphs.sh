#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-glyphs.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: what ChVisualModelGlyphs::Update
# and ChVisualModelMesh::Update of chrono/fea/multiphysics/ChDrawer.h write
# for the values of extractors at nodes and at material points, with their
# colors. A tetrahedron has nodes 0 to 3, a hexahedron on the cube [1, 2]³
# nodes 4 to 11, and node 12 belongs to no element. The class iterates its
# nodes and elements in the order of unordered maps; the rows are put in
# node order, then tetrahedron before hexahedron.
#
# Rows, each starting with its tag and the case:
#  0, case, model (1 thermal, 2 deformation, 3 thermo-deformation, 4 a
#     ChFEModelGeneric on a temperature and a displacement field whose
#     material keeps a temperature and a position per point), 1 for glyphs
#     or 0 for the mesh, 1 for ExtractPos as position extractor, the shrink
#     factor of the mesh (0 for none), the quadrature order of the
#     hexahedron, the index of the colormap (−1 for none), the color, then
#     per property its extractor, wrapper, min and max. Extractors: 0
#     ExtractPos, 1 ExtractPosDt, 3 ExtractTemperature; 5 and 8 the position
#     and temperature at DataAtMaterialpoint; 10 ExtractHeatFlux; 11 to 17
#     the tensors from F to the Cauchy stress. Wrappers: 0 none, 1 to 4 X, Y,
#     Z and Length, 5 VonMises, 9 I1.
#  1, case, draw mode (−1 for the mesh), glyphs or vertices, properties of
#     the ChGlyphs (0 for the mesh)
#  2, case, the positions
#  3, case, the colors
#  4, case, one row per property: the values, for a tensor the eigenvalues
#     and the quaternion of each glyph
#  5, 0, reference, position, speed and temperature of each node
#  6, 0, temperature and position of each material point of model 4
#  7, 0, GetColor of a new ChVisualModelGlyphs and a new ChVisualModelMesh
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/glyphs.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono/fea/multiphysics/ChDrawer.h"
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"

using namespace chrono;
using namespace chrono::fea;
typedef std::vector<double> Row;

// The visual models with their protected Update made public.
struct Mesh : ChVisualModelMesh {
    using ChVisualModelMesh::ChVisualModelMesh;
    using ChVisualModelMesh::Update;
};
struct Glyphs : ChVisualModelGlyphs {
    using ChVisualModelGlyphs::ChVisualModelGlyphs;
    using ChVisualModelGlyphs::Update;
};

struct PointTemperature : ChVisualDataExtractorScalar<PointTemperature, ChFieldDataTemperature, DataAtMaterialpoint> {
    double ExtractImpl(const ChFieldDataTemperature* d) const override {
        return const_cast<ChFieldDataTemperature*>(d)->T();
    }
};
struct PointPosition : ChVisualDataExtractorVector<PointPosition, ChFieldDataPos3D, DataAtMaterialpoint> {
    ChVector3d ExtractImpl(const ChFieldDataPos3D* d) const override { return d->GetPos(); }
};

struct Compound : ChFieldDataStateless {
    ChFieldDataTemperature temperature;
    ChFieldDataPos3D position;
    ChFieldData* GetNthSubData(int n) override {
        return n == 0 ? (ChFieldData*)&temperature : n == 1 ? (ChFieldData*)&position : nullptr;
    }
};
struct PointStates : ChMaterial {
    std::unique_ptr<ChFieldData> CreateMaterialPointData() const override { return std::make_unique<Compound>(); }
};
typedef std::tuple<ChFieldTemperature, ChFieldDisplacement3D> Both;
struct Generic : ChFEModelGeneric<Both, ChFieldDataNONE, ChElementDataNONE> {
    using ChFEModelGeneric<Both, ChFieldDataNONE, ChElementDataNONE>::ChFEModelGeneric;
    std::shared_ptr<PointStates> material = std::make_shared<PointStates>();
    std::shared_ptr<ChMaterial> GetMaterial() override { return material; }
    void ElementComputeInternalLoads(std::shared_ptr<ChFieldElement>, DataPerElement&, ChVectorDynamic<>&) override {}
    void ElementComputeKRMmatrices(std::shared_ptr<ChFieldElement>, DataPerElement&, ChMatrixRef, double, double, double) override {}
};

const std::vector<ChVector3d> at = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, {1, 1, 1}, {2, 1, 1}, {2, 2, 1},
                                    {1, 2, 1}, {1, 1, 2}, {2, 1, 2}, {2, 2, 2}, {1, 2, 2}, {3, 0, 1}};
std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;

ChVector3d Position(int k) {
    ChVector3d r = at[k];
    return ChVector3d(r.x() + 0.05 * r.y() + 0.01 * k, r.y() + 0.03 * r.z() * r.x(), r.z() - 0.04 * r.x() + 0.002 * k * k);
}
ChVector3d Speed(int k) {
    return ChVector3d(0.1 * k, 1 - 0.05 * k * k, 0.3 - 0.2 * k);
}
double Temperature(int k) {
    return 300 + 10 * k + 5 * at[k].x() * at[k].y();
}
double PointT(int e, int i) {
    return 250 + 40 * e + 3 * i * i;
}
ChVector3d PointP(int e, int i) {
    return ChVector3d(e + 0.1 * i, 0.5 - 0.07 * i * i, 2 - 0.3 * i);
}

void Print(int tag, int c, const Row& values) {
    std::cout << tag << ',' << c;
    for (double v : values)
        std::cout << ',' << v;
    std::cout << '\n';
}

struct Property {
    int extractor, wrapper;
    double min, max;
};

template <class V>
void AddVector(V& visual, const Property& p, const ChVisualDataExtractorVectorBase& x) {
    if (!p.wrapper)
        return visual.AddPropertyExtractor(x, p.min, p.max, "vector");
    std::shared_ptr<ChVisualDataExtractorVectorBase> own((ChVisualDataExtractorVectorBase*)x.clone());
    visual.AddPropertyExtractor(
        ChVisualDataExtractorVectorToScalar(own, (ChVisualDataExtractorVectorToScalar::eVectorConversion)(p.wrapper - 1)),
        p.min, p.max, "scalar");
}
void AddTensor(Glyphs& visual, const Property& p, const ChVisualDataExtractorMatrix33Base& x) {
    visual.AddPropertyExtractor(x, p.min, p.max, "tensor");
}
void AddTensor(Mesh&, const Property&, const ChVisualDataExtractorMatrix33Base&) {}

template <class V>
void Add(V& visual, const Property& p, bool thermo) {
    typedef ChFEModelDeformation D;
    typedef ChFEModelThermoDeformation T;
    std::shared_ptr<ChVisualDataExtractorMatrix33Base> t;
    switch (p.extractor) {
        case 0: return AddVector(visual, p, ExtractPos());
        case 1: return AddVector(visual, p, ExtractPosDt());
        case 3: return visual.AddPropertyExtractor(ExtractTemperature(), p.min, p.max, "scalar");
        case 5: return AddVector(visual, p, PointPosition());
        case 8: return visual.AddPropertyExtractor(PointTemperature(), p.min, p.max, "scalar");
        case 10:
            if (thermo)
                return AddVector(visual, p, T::ExtractHeatFlux());
            return AddVector(visual, p, ChFEModelThermal::ExtractHeatFlux());
        case 11:
            thermo ? t.reset(new T::ExtractDeformationGradientF) : t.reset(new D::ExtractDeformationGradientF);
            break;
        case 14:
            thermo ? t.reset(new T::ExtractGreenLagrangeStrain) : t.reset(new D::ExtractGreenLagrangeStrain);
            break;
        case 17:
            thermo ? t.reset(new T::ExtractStressCauchy) : t.reset(new D::ExtractStressCauchy);
            break;
        default: throw 1;
    }
    if (!p.wrapper)
        return AddTensor(visual, p, *t);
    visual.AddPropertyExtractor(
        ChVisualDataExtractorTensorToScalar(t, (ChVisualDataExtractorTensorToScalar::eTensorConversion)(p.wrapper - 5)),
        p.min, p.max, "scalar");
}

void Run(int c, int kind, bool glyphs, bool position, double shrink, int order, int map, ChColor color, const std::vector<Property>& props) {
    Row spec = {(double)kind, (double)glyphs, (double)position, shrink, (double)order, (double)map, color.R, color.G, color.B};
    for (auto& p : props)
        spec.insert(spec.end(), {(double)p.extractor, (double)p.wrapper, p.min, p.max});
    Print(0, c, spec);

    auto temperature = chrono_types::make_shared<ChFieldTemperature>();
    auto displacement = chrono_types::make_shared<ChFieldDisplacement3D>();
    for (size_t k = 0; k < nodes.size(); ++k) {
        temperature->AddNode(nodes[k]);
        displacement->AddNode(nodes[k]);
        dynamic_cast<ChFieldDataTemperature*>(temperature->GetNodeDataPointer(nodes[k]))->T() = Temperature((int)k);
        auto d = dynamic_cast<ChFieldDataPos3D*>(displacement->GetNodeDataPointer(nodes[k]));
        d->SetPos(Position((int)k));
        d->SetPosDt(Speed((int)k));
    }
    auto a = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    a->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    auto b = chrono_types::make_shared<ChFieldElementHexahedron8>();
    b->SetNodes({nodes[4], nodes[5], nodes[6], nodes[7], nodes[8], nodes[9], nodes[10], nodes[11]});
    b->SetQuadratureOrder(order);
    std::shared_ptr<ChFEModel> m;
    auto own = [&](auto model) {
        model->AddElement(a);
        model->AddElement(b);
        model->SetupInitial();
        ChVectorDynamic<> R(200);
        R.setZero();
        if (kind != 4)
            model->IntLoadResidual_F(0, R, 1.0);
        m = model;
    };
    if (kind == 1)
        own(chrono_types::make_shared<ChFEModelThermal>(temperature));
    else if (kind == 2)
        own(chrono_types::make_shared<ChFEModelDeformation>(displacement));
    else if (kind == 3) {
        auto t = chrono_types::make_shared<ChFEModelThermoDeformation>(temperature, displacement);
        t->material_thermalstress->SetThermalExpansionCoefficient(1e-4);
        t->material_thermalstress->SetRestTemperature(300);
        own(t);
    } else
        own(chrono_types::make_shared<Generic>(std::make_tuple(temperature, displacement)));

    // The place of each entry of the class in the output order.
    std::vector<size_t> order_of;
    std::vector<std::pair<int, int>> elements;
    for (auto it = m->CreateIteratorOnElements(); !it->is_end(); it->next()) {
        int e = it->get_element() == a ? 0 : 1;
        elements.push_back({e, glyphs ? (int)it->get_element()->GetNumMaterialPoints() : (int)it->get_element()->GetNumNodes()});
        if (kind == 4)
            for (int i = 0; i < (int)it->get_element()->GetNumMaterialPoints(); ++i) {
                auto d = dynamic_cast<Compound*>(it->get_data_per_matpoint(i));
                d->temperature.T() = PointT(e, i);
                d->position.SetPos(PointP(e, i));
            }
    }
    auto sort = [&](size_t total, size_t node_glyphs) {
        std::vector<size_t> from(total);
        size_t first = 0;
        if (node_glyphs) {
            for (auto it = m->GetField(0)->CreateIteratorOnNodes(); !it->is_end(); it->next())
                for (size_t k = 0; k < nodes.size(); ++k)
                    if (it->get().first == nodes[k])
                        from[k] = first++;
        }
        size_t tetra = elements[0].first == 0 ? elements[0].second : elements[1].second;
        for (auto& [e, count] : elements)
            for (int i = 0; i < count && first < total; ++i)
                from[node_glyphs + (e ? tetra : 0) + i] = first++;
        return from;
    };

    Row row;
    auto put = [&](int tag, const std::vector<size_t>& from, auto value) {
        row.clear();
        for (size_t k : from)
            value(k);
        Print(tag, c, row);
    };
    auto put_vector = [&](const ChVector3d& v) { row.insert(row.end(), {v.x(), v.y(), v.z()}); };
    auto put_color = [&](const ChColor& v) { row.insert(row.end(), {v.R, v.G, v.B}); };

    // The color first: a colormap keeps it as the color of the shape.
    if (glyphs) {
        Glyphs g(m);
        g.SetColormap(color);
        if (map >= 0)
            g.SetColormap(ChColormap((ChColormap::Type)map));
        if (position)
            g.AddPositionExtractor(ExtractPos());
        for (auto& p : props)
            Add(g, p, kind == 3);
        g.Update(nullptr, ChFrame<>());
        size_t n = g.GetNumberOfGlyphs(), points = elements[0].second + elements[1].second;
        size_t at_nodes = n % points == 0 && n < nodes.size() ? 0 : n ? nodes.size() : 0;
        if (n != at_nodes && n != at_nodes + points)
            throw 2;
        auto from = sort(n, at_nodes);
        auto& all = g.m_properties;
        Print(1, c, {(double)g.GetDrawMode(), (double)n, (double)all.size()});
        put(2, from, [&](size_t k) { put_vector(g.points[k]); });
        put(3, from, [&](size_t k) { put_color((*g.colors)[k]); });
        for (size_t i = 0; i < all.size(); ++i) {
            if (all[i]->name == "scalar")
                put(4, from, [&](size_t k) { row.push_back(dynamic_cast<ChPropertyScalar*>(all[i])->data[k]); });
            if (all[i]->name == "vector")
                put(4, from, [&](size_t k) { put_vector(dynamic_cast<ChPropertyVector*>(all[i])->data[k]); });
            if (all[i]->name == "tensor") {
                auto v = dynamic_cast<ChPropertyVector*>(all[i]);
                auto q = dynamic_cast<ChPropertyQuaternion*>(all[++i]);
                put(4, from, [&](size_t k) {
                    put_vector(v->data[k]);
                    row.insert(row.end(), {q->data[k].e0(), q->data[k].e1(), q->data[k].e2(), q->data[k].e3()});
                });
            }
        }
    } else {
        Mesh g(m);
        g.SetColormap(color);
        if (map >= 0)
            g.SetColormap(ChColormap((ChColormap::Type)map));
        if (position)
            g.AddPositionExtractor(ExtractPos());
        if (shrink)
            g.SetShrinkElements(true, shrink);
        for (auto& p : props)
            Add(g, p, kind == 3);
        g.Update(nullptr, ChFrame<>());
        auto mesh = g.GetMesh();
        size_t n = mesh->GetCoordsVertices().size();
        auto from = sort(n, 0);
        Print(1, c, {-1, (double)n, 0});
        put(2, from, [&](size_t k) { put_vector(mesh->GetCoordsVertices()[k]); });
        put(3, from, [&](size_t k) { put_color(mesh->GetCoordsColors()[k]); });
        for (auto p : mesh->GetPropertiesPerVertex())
            put(4, from, [&](size_t k) {
                if (auto s = dynamic_cast<ChPropertyScalar*>(p))
                    row.push_back(s->data[k]);
                else
                    put_vector(dynamic_cast<ChPropertyVector*>(p)->data[k]);
            });
    }
}

int main() {
    // The colormaps read their tables from the data folder.
    SetChronoDataPath(CHRONO_DATA);
    std::cout << std::setprecision(17);
    {
        ChVisualModelGlyphs g(nullptr);
        ChVisualModelMesh m(nullptr);
        auto a = g.GetColor(), b = m.GetColor();
        Print(7, 0, {a.R, a.G, a.B, b.R, b.G, b.B});
    }
    Row all;
    for (size_t k = 0; k < at.size(); ++k) {
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(at[k]));
        for (auto& v : {at[k], Position((int)k), Speed((int)k)})
            all.insert(all.end(), {v.x(), v.y(), v.z()});
        all.push_back(Temperature((int)k));
    }
    Print(5, 0, all);
    all.clear();
    for (int e = 0; e < 2; ++e)
        for (int i = 0; i < (e ? 8 : 1); ++i) {
            auto p = PointP(e, i);
            all.insert(all.end(), {PointT(e, i), p.x(), p.y(), p.z()});
        }
    Print(6, 0, all);
    const ChColor white(1, 1, 1), green(0.25f, 0.75f, 0.5f);
    const int blue = 1, jet = 6, plasma = 8, red_blue = 9;
    // Glyphs. Only a wrapper of node data: nothing is drawn.
    Run(1, 2, true, true, 0, 2, plasma, white, {{0, 4, 0, 4}});
    // Node data: a wrapper and a vector.
    Run(2, 2, true, true, 0, 2, jet, white, {{0, 4, 0, 4}, {1, 0, 0, 6}});
    // A wrapper of material-point data, with unequal quadrature weights.
    Run(3, 2, true, true, 0, 3, plasma, white, {{17, 5, 0, 3e6}});
    // A tensor under a colormap, at reference positions.
    Run(4, 2, true, false, 0, 2, plasma, green, {{14, 0, 0, 0.2}});
    // A tensor after a vector of node data.
    Run(5, 2, true, true, 0, 2, plasma, green, {{1, 0, 0, 6}, {17, 0, 0, 4e6}});
    // Temperature of the nodes, then the heat flux at the points.
    Run(6, 1, true, true, 0, 2, blue, green, {{3, 0, 300, 400}, {10, 0, 0, 3000}});
    // Stress, which the thermo-deformation extractors miss, strain and flux.
    Run(7, 3, true, true, 0, 2, -1, green, {{17, 0, 0, 1}, {14, 0, 0, 1}, {10, 1, 0, 1}, {3, 0, 0, 1}});
    // States of the material at the points.
    Run(8, 4, true, true, 0, 2, plasma, white, {{8, 0, 200, 400}, {3, 0, 0, 1}, {0, 0, 0, 1}, {5, 0, 0, 1}, {5, 2, 0, 1}, {8, 0, 200, 400}});
    // Meshes. A speed and a stress extrapolated with unequal weights.
    Run(9, 2, false, true, 0.75, 3, plasma, white, {{1, 0, 0, 6}, {17, 5, 0, 3e6}});
    // The last property is a vector.
    Run(10, 2, false, false, 0, 2, red_blue, white, {{14, 9, 0, 1}, {1, 0, 0, 40}});
    // A vector of material-point data.
    Run(11, 1, false, true, 0, 2, plasma, white, {{3, 0, 300, 400}, {10, 0, 0, 3000}});
    // Uniform color.
    Run(12, 3, false, true, 0, 2, -1, green, {{10, 4, 0, 1}, {11, 9, 0, 1}, {17, 5, 0, 1}, {3, 0, 0, 1}});
    // States of the material over the node data of the same type.
    Run(13, 4, false, false, 0, 2, jet, white, {{0, 0, 0, 1}, {5, 1, 0, 1}, {3, 0, 0, 1}, {8, 0, 200, 400}});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" -DCHRONO_DATA="\"$root/data/\"" "$out/glyphs.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/glyphs"
"$out/glyphs" > "$out/cpp.csv"
