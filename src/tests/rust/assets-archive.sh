#!/usr/bin/env bash
# Usage: bash assets-archive.sh BUILD OUT
# ChArchiveOutJSON text of every serializable class of chrono/assets, each as the pointer "asset" of a
# new archive. cases.txt holds blocks of four parts:
#   @ NAME
#   the archive, as C++ writes it
#   = what C++ gives when it reads that text back and writes it again: "same", "error: TEXT", "differs"
#     or "unread"
#   the second archive, when it differs
# The blocks "update NAME" hold the ChGlyphs that ChVisualShapeFEA::Update makes for one glyph type.
# fea.csv holds what that update reads, one node or element per line (17 digits, SI units, world frame):
#   node,I,position[3],rotation[4] of a frame node or speed[3],0 | node_accel,I,position[3],acceleration[3]
#   gradient,I,position[3],gradient[3]
#   strain,I,position[3], then value and direction[3] of the three principal axes
#   stress,I,position[3], the same, then the three directions as compiled, turned twice
# _object_ID counts from 1000000001 in each archive.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "chrono/assets/ChCamera.h"
#include "chrono/assets/ChColormap.h"
#include "chrono/assets/ChGlyphs.h"
#include "chrono/assets/ChTexture.h"
#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/assets/ChVisualModel.h"
#include "chrono/assets/ChVisualShapes.h"
#include "chrono/assets/ChVisualShapeFEA.h"
#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/assets/ChVisualShapeSurface.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChRotation.h"
#include "chrono/fea/ChContinuumPoisson3D.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLineBezier.h"
#include "chrono/geometry/ChLineNurbs.h"
#include "chrono/geometry/ChLinePoly.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChSurfaceNurbs.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveJSON.h"

using namespace chrono;

template <class T>
std::string save(std::shared_ptr<T> asset) {
    std::ostringstream text;
    {
        ChArchiveOutJSON archive(text);
        archive << CHNVP(asset);
    }
    return text.str();
}

template <class T>
void show(const std::string& name, std::shared_ptr<T> asset, bool read = true) {
    const std::string text = save(asset);
    std::cout << "@ " << name << "\n" << text << "= ";
    if (!read) {
        std::cout << "unread\n";
        return;
    }
    try {
        std::istringstream in(text);
        ChArchiveInJSON archive(in);
        std::shared_ptr<T> back;
        archive >> CHNVP(back, "asset");
        const std::string again = save(back);
        if (again == text)
            std::cout << "same\n";
        else
            std::cout << "differs\n" << again;
    } catch (const std::exception& e) {
        std::string what = e.what();
        for (char& c : what)
            if (c == '\n')
                c = ' ';
        std::cout << "error: " << what << "\n";
    }
}

std::shared_ptr<ChVisualMaterial> material(float k) {
    auto m = chrono_types::make_shared<ChVisualMaterial>();
    m->SetAmbientColor({0.1f * k, 0.2f, 0.3f});
    m->SetDiffuseColor({0.4f, 0.5f * k, 0.6f});
    m->SetSpecularColor({0.7f, 0.8f, 0.9f * k});
    m->SetEmissiveColor({0.15f, 0.25f, 0.35f * k});
    m->SetFresnelMax(0.75f);
    m->SetFresnelMin(0.125f);
    m->SetFresnelExp(3.5f);
    m->SetSpecularExponent(33.3f);
    m->SetOpacity(0.65f * k);
    m->SetIllumination(4);
    m->SetRoughness(0.31f);
    m->SetMetallic(0.21f);
    m->SetUseSpecularWorkflow(true);
    m->SetKdTexture("kd.png");
    m->SetNormalMapTexture("dir/n.png");
    m->SetTextureScale(0.5f, 0.1f);
    m->SetOpacityTexture("op.png");
    m->SetAmbientOcclusionTexture("ao.png");
    return m;
}

template <class T>
std::shared_ptr<T> flags(std::shared_ptr<T> shape) {
    shape->SetVisible(false);
    shape->SetMutable(true);
    shape->SetDoubleFaced(true);
    return shape;
}

std::shared_ptr<ChTriangleMeshConnected> mesh() {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    m->m_filename = "assets/panel.obj";
    m->m_vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 1, 1.0 / 3}};
    m->m_face_v_indices = {{0, 1, 2}, {0, 2, 3}};
    m->m_normals = {{0, 0, 1}, {1, 0, 0}};
    m->m_face_n_indices = {{0, 0, 0}, {1, 1, 1}};
    m->m_UV = {{0, 0}, {1, 0}, {0, 1}};
    m->m_face_uv_indices = {{0, 1, 2}, {1, 2, 0}};
    m->m_colors = {{1, 0, 0}, {0, 0.1f, 0}};
    m->m_face_col_indices = {{0, 1, 1}, {1, 0, 1}};
    m->m_face_mat_indices = {0, 1};
    auto* t = new ChPropertyScalar;
    t->name = "temperature";
    t->data = {12, 25, 30, 16};
    t->max = 50;
    m->m_properties_per_vertex.push_back(t);
    return m;
}

template <class T>
void line(const std::string& name, std::shared_ptr<T> geometry) {
    auto s = chrono_types::make_shared<ChVisualShapeLine>();
    s->SetLineGeometry(geometry);
    s->SetNumRenderPoints(17);
    s->SetThickness(2.5);
    s->SetName("curve " + name);
    // ChBezierCurve::ArchiveIn stores into static constants and stops the program (ChBezierCurve.cpp:580).
    show("line " + name, s, name != "bezier");
}

std::ostream& operator+(std::ostream& out, const ChVector3d& v) {
    return out << "," << v.x() << "," << v.y() << "," << v.z();
}

template <class Tensor>
void axes(std::ostream& out, Tensor t, const ChMatrix33<>& turn) {
    constexpr bool strain = std::is_same<Tensor, ChStrainTensor<>>::value;
    double e[3];
    ChVector3d v[3];
    if constexpr (strain) {
        t.ComputePrincipalStrains(e[0], e[1], e[2]);
        t.ComputePrincipalStrainsDirections(e[0], e[1], e[2], v[0], v[1], v[2]);
    } else {
        t.ComputePrincipalStresses(e[0], e[1], e[2]);
        t.ComputePrincipalStressesDirections(e[0], e[1], e[2], v[0], v[1], v[2]);
    }
    for (int i = 0; i < 3; i++) {
        v[i].Normalize();
        out << "," << e[i];
        out + (strain ? turn * v[i] : v[i]);
    }
    if (!strain)
        for (int i = 0; i < 3; i++)
            out + turn * v[i];
    out << "\n";
}

using Fea = ChVisualShapeFEA;

void update(const std::string& name, std::shared_ptr<fea::ChMesh> mesh, Fea::GlyphType glyph, Fea::DataType data) {
    auto shape = chrono_types::make_shared<Fea>();
    shape->SetFEMdataType(data);
    shape->SetFEMglyphType(glyph);
    shape->SetColormapRange(-0.1, 0.3);
    shape->SetSymbolsScale(0.7);
    shape->SetSymbolsThickness(0.03);
    shape->SetZbufferHide(false);
    shape->SetDefaultMeshColor(ChColor(0.1f, 0.2f, 0.3f));
    shape->SetDefaultSymbolsColor(ChColor(0.4f, 0.5f, 0.6f));
    mesh->AddVisualShapeFEA(shape);
    shape->Update(mesh.get(), ChFrame<>());
    const auto& instances = mesh->GetVisualModel()->GetShapeInstances();
    show("update " + name, std::dynamic_pointer_cast<ChGlyphs>(instances.back().shape), false);
}

void updates(std::ostream& out) {
    using namespace fea;
    out << std::setprecision(17);
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    for (auto p : {ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1), ChVector3d(1, 1, 1)}) {
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        mesh->AddNode(nodes.back());
        // A frame node between the others keeps its place in the numbers of the glyphs.
        if (nodes.size() == 2)
            mesh->AddNode(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFramed(ChVector3d(2, 0, 1), QuatFromAngleAxis(0.4, VECT_Z))));
    }
    auto elastic = chrono_types::make_shared<ChContinuumElastic>(10, 0.3, 1000);
    for (auto n : {std::array<int, 4>{0, 1, 2, 3}, std::array<int, 4>{4, 1, 2, 3}}) {
        auto e = chrono_types::make_shared<ChElementTetraCorot_4>();
        e->SetNodes(nodes[n[0]], nodes[n[1]], nodes[n[2]], nodes[n[3]]);
        e->SetMaterial(elastic);
        mesh->AddElement(e);
    }
    ChSystemNSC sys;
    sys.Add(mesh);
    sys.Update(0.0, UpdateFlags::UPDATE_ALL);
    // A turn and a stretch, so that the rotation of the corotated elements matters.
    const ChQuaterniond turn = QuatFromAngleAxis(0.6, ChVector3d(1, 2, 3).GetNormalized());
    for (size_t i = 0; i < nodes.size(); i++) {
        const ChVector3d p = nodes[i]->GetPos();
        nodes[i]->SetPos(turn.Rotate(ChVector3d(1.2 * p.x() + 0.05 * p.y(), 0.95 * p.y(), p.z() + 0.1 * p.x() * p.y())));
        nodes[i]->SetPosDt(ChVector3d(0.1 * i, 1, -0.2 * i));
        nodes[i]->SetPosDt2(ChVector3d(0.3, -0.1 * i, 0.5));
    }
    for (unsigned i = 0; i < mesh->GetNumNodes(); i++) {
        if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i))) {
            (out << "node," << i) + n->GetPos() + n->GetPosDt() << ",0\n";
            (out << "node_accel," << i) + n->GetPos() + n->GetPosDt2() << "\n";
        } else {
            auto f = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(mesh->GetNode(i));
            const auto q = f->GetRot();
            (out << "frame," << i) + f->GetPos() << "," << q.e0() << "," << q.e1() << "," << q.e2() << "," << q.e3() << "\n";
        }
    }
    for (unsigned i = 0; i < mesh->GetNumElements(); i++) {
        auto e = std::dynamic_pointer_cast<ChElementTetraCorot_4>(mesh->GetElement(i));
        e->Update();
        ChVector3d center = VNULL;
        for (int k = 0; k < 4; k++)
            center += std::static_pointer_cast<ChNodeFEAxyz>(e->GetNode(k))->GetPos() * 0.25;
        const ChMatrix33<> R = e->Rotation();
        axes((out << "strain," << i) + center, e->GetStrain(), R);
        ChStressTensor<> stress = e->GetStress();
        stress.Rotate(R);
        axes((out << "stress," << i) + center, stress, R);
    }
    update("NONE", mesh, Fea::GlyphType::NONE, Fea::DataType::SURFACE);
    update("NODE_DOT_POS", mesh, Fea::GlyphType::NODE_DOT_POS, Fea::DataType::SURFACE);
    update("NODE_CSYS", mesh, Fea::GlyphType::NODE_CSYS, Fea::DataType::SURFACE);
    update("NODE_VECT_SPEED", mesh, Fea::GlyphType::NODE_VECT_SPEED, Fea::DataType::SURFACE);
    update("NODE_VECT_ACCEL", mesh, Fea::GlyphType::NODE_VECT_ACCEL, Fea::DataType::SURFACE);
    update("ELEM_TENS_STRAIN", mesh, Fea::GlyphType::ELEM_TENS_STRAIN, Fea::DataType::SURFACE);
    update("ELEM_TENS_STRESS", mesh, Fea::GlyphType::ELEM_TENS_STRESS, Fea::DataType::NODE_SPEED_NORM);

    auto field = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzP>> potentials;
    for (auto p : {ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1)}) {
        potentials.push_back(chrono_types::make_shared<ChNodeFEAxyzP>(p));
        potentials.back()->SetFieldVal(1 + 2 * p.x() - p.y() + 0.5 * p.z());
        field->AddNode(potentials.back());
    }
    auto e = chrono_types::make_shared<ChElementTetraCorot_4_P>();
    e->SetNodes(potentials[0], potentials[1], potentials[2], potentials[3]);
    e->SetMaterial(chrono_types::make_shared<ChContinuumPoisson3D>());
    field->AddElement(e);
    ChSystemNSC potential;
    potential.Add(field);
    potential.Update(0.0, UpdateFlags::UPDATE_ALL);
    e->Update();
    const ChVector3d gradient(e->GetPgradient());
    (out << "gradient,0") + ChVector3d(0.25, 0.25, 0.25) + gradient << "\n";
    update("ELEM_VECT_DP", field, Fea::GlyphType::ELEM_VECT_DP, Fea::DataType::SURFACE);
}

int main(int, char** argv) {
    SetChronoDataPath(argv[1]);
    show("ChVisualShapeBox", chrono_types::make_shared<ChVisualShapeBox>());
    show("ChVisualShapeSphere", chrono_types::make_shared<ChVisualShapeSphere>());
    show("ChVisualShapeEllipsoid", chrono_types::make_shared<ChVisualShapeEllipsoid>());
    show("ChVisualShapeCylinder", chrono_types::make_shared<ChVisualShapeCylinder>());
    show("ChVisualShapeCapsule", chrono_types::make_shared<ChVisualShapeCapsule>());
    show("ChVisualShapeCone", chrono_types::make_shared<ChVisualShapeCone>());
    show("ChVisualShapeRoundedBox", chrono_types::make_shared<ChVisualShapeRoundedBox>());
    show("ChVisualShapeRoundedCylinder", chrono_types::make_shared<ChVisualShapeRoundedCylinder>());
    show("ChVisualShapeModelFile", chrono_types::make_shared<ChVisualShapeModelFile>());
    show("ChVisualShapeLine", chrono_types::make_shared<ChVisualShapeLine>());
    show("ChVisualShapePath", chrono_types::make_shared<ChVisualShapePath>());
    show("ChVisualShapeTriangleMesh", chrono_types::make_shared<ChVisualShapeTriangleMesh>());
    show("ChVisualShapeSurface", chrono_types::make_shared<ChVisualShapeSurface>());
    show("ChGlyphs", chrono_types::make_shared<ChGlyphs>());
    show("ChVisualShapeFEA", chrono_types::make_shared<ChVisualShapeFEA>());
    show("ChVisualMaterial", chrono_types::make_shared<ChVisualMaterial>());
    show("ChTexture", chrono_types::make_shared<ChTexture>());
    show("ChCamera", chrono_types::make_shared<ChCamera>());
    show("ChColormap", chrono_types::make_shared<ChColormap>(ChColormap::Type::PLASMA));
    show("ChVisualModel", chrono_types::make_shared<ChVisualModel>());

    auto box = flags(chrono_types::make_shared<ChVisualShapeBox>(1, 2, 1.0 / 3));
    auto shared = material(1);
    box->AddMaterial(shared);
    box->AddMaterial(material(0.5f));
    box->AddMaterial(shared);
    show("box", box);
    auto sphere = flags(chrono_types::make_shared<ChVisualShapeSphere>(0.1));
    sphere->AddMaterial(ChVisualMaterial::Default());
    show("sphere", sphere);
    show("ellipsoid", flags(chrono_types::make_shared<ChVisualShapeEllipsoid>(1, 2, 0.7)));
    show("cylinder", flags(chrono_types::make_shared<ChVisualShapeCylinder>(0.3, 2)));
    show("capsule", flags(chrono_types::make_shared<ChVisualShapeCapsule>(0.3, 2)));
    show("cone", flags(chrono_types::make_shared<ChVisualShapeCone>(0.3, 2)));
    show("rounded box", flags(chrono_types::make_shared<ChVisualShapeRoundedBox>(1, 2, 3, 0.1)));
    show("rounded cylinder", flags(chrono_types::make_shared<ChVisualShapeRoundedCylinder>(1, 2, 0.1)));
    show("barrel", flags(chrono_types::make_shared<ChVisualShapeBarrel>(-0.5, 0.6, 0.7, 0.4, 0.2)));
    auto file = flags(chrono_types::make_shared<ChVisualShapeModelFile>("models/bunny.obj"));
    file->SetScale(ChVector3d(1, 2, 0.1));
    show("model file", file);

    line("segment", chrono_types::make_shared<ChLineSegment>(ChVector3d(1, 2, 3), ChVector3d(4, 5, 0.1)));
    line("arc", chrono_types::make_shared<ChLineArc>(ChCoordsysd(ChVector3d(1, 2, 3), QuatFromAngleAxis(0.3, VECT_X)), 0.7, 1.5, 0.2, true));
    std::vector<ChVector3d> points = {{0, 0, 0}, {1, 0.1, 0}, {2, 1, 0}, {3, 0, 1}};
    line("bspline", chrono_types::make_shared<ChLineBSpline>(2, points));
    line("nurbs", chrono_types::make_shared<ChLineNurbs>(3, points));
    line("bezier", chrono_types::make_shared<ChLineBezier>(std::make_shared<ChBezierCurve>(points)));
    auto poly = chrono_types::make_shared<ChLinePoly>(3);
    for (int i = 0; i < 3; i++)
        poly->SetPoint(i, points[i + 1]);
    line("poly", poly);
    auto path = chrono_types::make_shared<ChLinePath>();
    path->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(0, 0, 0), ChVector3d(1, 0, 0)), 1);
    path->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(1, 0, 0), ChVector3d(1, 2, 0)), 0.5);
    line("path", path);
    auto pshape = flags(chrono_types::make_shared<ChVisualShapePath>());
    pshape->SetPathGeometry(path);
    pshape->SetNumRenderPoints(33);
    pshape->SetThickness(3.25);
    show("path", pshape);

    auto tri = flags(chrono_types::make_shared<ChVisualShapeTriangleMesh>());
    tri->SetMesh(mesh());
    tri->SetWireframe(true);
    tri->SetBackfaceCull(true);
    tri->SetName("panel");
    tri->SetScale(ChVector3d(1, 2, 3));
    tri->SetFixedConnectivity();
    tri->SetModifiedVertices({3, 1});
    tri->AddMaterial(material(1));
    show("triangle mesh", tri);

    ChMatrixDynamic<ChVector3d> net(3, 2);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 2; j++)
            net(i, j) = ChVector3d(i, j, 0.1 * i * j);
    auto surface = flags(chrono_types::make_shared<ChVisualShapeSurface>());
    surface->SetSurfaceGeometry(chrono_types::make_shared<ChSurfaceNurbs>(2, 1, net));
    surface->SetWireframe(true);
    surface->SetResolutionU(7);
    surface->SetResolutionV(9);
    show("surface", surface);

    auto dots = chrono_types::make_shared<ChGlyphs>();
    dots->SetGlyphPoint(1, {1, 2, 3}, ChColor(0.1f, 0.2f, 0.3f));
    dots->SetZbufferHide(false);
    show("glyph points", dots);
    auto arrows = chrono_types::make_shared<ChGlyphs>();
    arrows->SetGlyphVectorLocal(0, {1, 2, 3}, {4, 5, 6}, QuatFromAngleAxis(0.5, VECT_Z));
    arrows->SetGlyphVector(2, {1, 0, 0}, {0, 0, 0.1}, ChColor(0, 1, 0));
    show("glyph vectors", arrows);
    auto frames = chrono_types::make_shared<ChGlyphs>();
    frames->SetGlyphCoordsys(0, ChCoordsysd(ChVector3d(1, 2, 3), QuatFromAngleAxis(0.5, VECT_Y)));
    show("glyph frames", frames);
    auto tensors = flags(chrono_types::make_shared<ChGlyphs>());
    tensors->SetGlyphTensor(0, {1, 2, 3}, QuatFromAngleAxis(0.5, VECT_X), {3, -2, 1});
    ChPropertyScalar heat;
    heat.name = "heat";
    heat.data = {7.5};
    heat.min = -1;
    heat.max = 9;
    tensors->AddProperty(heat);
    show("glyph tensors", tensors);

    auto fea = chrono_types::make_shared<ChVisualShapeFEA>();
    fea->SetFEMdataType(ChVisualShapeFEA::DataType::NODE_SPEED_X);
    fea->SetFEMglyphType(ChVisualShapeFEA::GlyphType::NODE_VECT_SPEED);
    fea->SetColormapRange(-1, 2.5);
    fea->SetSymbolsScale(0.3);
    fea->SetSymbolsThickness(0.01);
    fea->SetShrinkElements(true, 0.8);
    fea->SetWireframe(true);
    fea->SetBackfaceCull(true);
    fea->SetZbufferHide(false);
    fea->SetSmoothFaces(true);
    fea->SetDrawInUndeformedReference(true);
    fea->SetBeamResolution(6);
    fea->SetBeamResolutionSection(12);
    fea->SetShellResolution(3);
    fea->SetDefaultMeshColor(ChColor(0.1f, 0.2f, 0.3f));
    fea->SetDefaultSymbolsColor(ChColor(0.4f, 0.5f, 0.6f));
    fea->SetTag(42);
    show("fea", fea);

    auto texture = chrono_types::make_shared<ChTexture>("wood.png", 0.1f, 4.0f);
    show("texture", texture);
    show("material", material(1));
    auto camera = chrono_types::make_shared<ChCamera>();
    camera->SetPosition({1, 2, 3});
    camera->SetAimPoint({0.1, 0, 0});
    camera->SetUpVector({0, 0, 1});
    camera->SetAngle(33);
    camera->SetFOV(1.25);
    camera->SetHVratio(16.0 / 9);
    camera->SetOrthographic(true);
    show("camera", camera);

    auto model = chrono_types::make_shared<ChVisualModel>();
    model->AddShape(box, ChFramed(ChVector3d(1, 2, 3), QuatFromAngleAxis(0.25, VECT_Y)));
    model->AddShape(sphere);
    model->AddShape(box, ChFramed(ChVector3d(0, 0, 0.5)));
    model->EnableWireframe(2, true);
    show("model", model);
    std::ofstream out(argv[2]);
    updates(out);
    return 0;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
# The texture setters want an existing file.
mkdir "$tmp/dir"
touch "$tmp/kd.png" "$tmp/dir/n.png" "$tmp/op.png" "$tmp/ao.png"
cd "$tmp"
./reference "$root/data/" "$out/fea.csv" > "$out/cases.txt"
