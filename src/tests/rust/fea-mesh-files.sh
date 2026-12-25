#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-mesh-files.sh BUILD OUT (shared Chrono_core)
# ChMeshFileLoader::ANCFShellFromGMFFile and BSTShellFromObjFile, and ChMeshExporter::WriteMesh and WriteFrame.
# OUT/cpp.txt has the text files as sections "=== name", each with its text up to the next section: the inputs
# skew.mesh, cube.obj, tetrahedron.obj, edge.obj and open.obj, and the outputs cells0, frame0, cells1, frame1.
# OUT/cpp.csv is headerless, with 17 significant digits. Rows by their first value:
#  0, file, scale, displacement (3), rotation (9, row-major). file: 0 data/fea/Plate.mesh, 1 data/fea/Torus.mesh,
#     2 skew.mesh, 3 cube.obj, 4 tetrahedron.obj, 5 edge.obj, 6 open.obj
#  1, file, node, position, D, average area, in the boundary list, mass (files 0 to 2, on a mesh that has one node)
#  2, file, element, nodes (4) from the first loaded node, GetLengthX, GetLengthY, number of layers
#  3, file, node, position (files 3 to 6)
#  4, file, element, main nodes (3), neighbour nodes (3, -1 for none), layers, thickness, fiber angle. The loader reads
#     m_face_v_indices[-1] at an edge of one triangle (ChMeshFileLoader.cpp:754-767), so the elements of file 6 get
#     the neighbours of ChTriangleMeshConnected::ComputeNeighbouringTriangleMap here
#     (E 1e7, Poisson ratio 0.3, density 1000)
#  8, file, element, ComputeInternalForces after SetupInitial and a shift of node i by 0.05 (sin(i+1), cos(2i+2),
#     sin(3i+3)), three numbers for each node that the element has
#  9, file, element, ComputeKRMmatricesGlobal(1, 0.1, 2) there, row by row
#  10, file, 0, the sum of EleIntLoadResidual_F(R, -0.5) of all elements there
#  5, mesh, node, position, velocity, acceleration (exported mesh 0 or 1)
#  6, mesh, element, type (0 ANCF cable, 1 ANCF 3423, 2 ANCF 3813, 3 ChElementTetraCorot_4), nodes (8, -1: none),
#     current less rest length or EvaluateDeflection, strain (3) that the element itself gives WriteFrame
#  7, mesh, element, position and slope of each node at the reference (4 x 6, zero for none), the same now, the
#     velocities of the same coordinates, GetLengthX and GetLengthY of a shell
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/skew.mesh" <<'MESH'
MeshVersionFormatted 2

Dimension 3

Vertices
9
0 0 0 1 
1.2 -0.1 0.05 1 
2 0.1 0 1 
-0.2 0.9 0.1 2 
1 1.1 0.4 2 
2.3 0.8 0.2 2 
0.1 2 0 3 
0.9 2.2 0.1 3 
2 1.9 -0.3 3 

Edges
2
1 2 1 
2 3 1 

Quadrilaterals
4
1 2 5 4 7 
2 3 6 5 7 
4 5 8 7 7 
5 6 9 8 7 

End
MESH
cat > "$out/cube.obj" <<'OBJ'
# a box of 1 x 2 x 0.5 m
v 0 0 0
v 1 0 0
v 1 2 0
v 0 2 0
v 0 0 0.5
v 1 0 0.5
v 1 2 0.5
v 0 2 0.5
f 1 3 2
f 1 4 3
f 5 6 7 8
f 1 2 6
f 1 6 5
f 2 3 7
f 2 7 6
f 3 4 8
f 3 8 7
f 4 1 5
f 4 5 8
OBJ
cat > "$out/tetrahedron.obj" <<'OBJ'
v 0 0 0
v 1 0 0
v 0 1 0
v 0 0 1
f 1 3 2
f 1 2 4
f 2 3 4
f 3 1 4
OBJ
cat > "$out/edge.obj" <<'OBJ'
# two tetrahedra with a common edge, which has four triangles
v 0 0 0
v 0 0 1
v 1 0 0
v 0 1 0.25
v -1 0 0
v 0 -1 0.75
f 1 2 3
f 2 1 4
f 1 3 4
f 2 4 3
f 1 2 5
f 2 1 6
f 1 5 6
f 2 6 5
OBJ
cat > "$out/open.obj" <<'OBJ'
v 0 0 0
v 1 0 0
v 1 1 0.1
v 0 1 0
v 2 0.5 0.3
f 1 2 3
f 1 3 4
f 2 5 3
OBJ
cat > "$out/files.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementHexaANCF_3813.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChMeshExporter.h"
#include "chrono/fea/ChMeshFileLoader.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;
using namespace chrono::fea;

std::ofstream csv, txt;
std::string dir;

void N(double x) { csv << ',' << x; }
void V(const ChVector3d& v) { N(v.x()); N(v.y()); N(v.z()); }

void section(const std::string& name) {
    std::ifstream in(dir + "/" + name);
    txt << "=== " << name << '\n' << in.rdbuf();
}

void placement(int file, double scale, const ChVector3d& pos, const ChMatrix33<>& rot) {
    csv << 0 << ',' << file;
    N(scale);
    V(pos);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) N(rot(i, j));
    csv << '\n';
}

void gmf(int file, const std::string& path, double scale, const ChVector3d& pos, const ChMatrix33<>& rot) {
    placement(file, scale, pos, rot);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->AddNode(chrono_types::make_shared<ChNodeFEAxyzD>(VNULL, VECT_Z));
    std::vector<double> area;
    std::vector<int> boundary;
    auto material = chrono_types::make_shared<ChMaterialShellANCF>(1000, 1e7, 0.3);
    ChMeshFileLoader::ANCFShellFromGMFFile(mesh, path.c_str(), material, area, boundary, pos, rot, scale);
    std::map<const void*, int> id;
    for (unsigned int i = 1; i < mesh->GetNumNodes(); ++i) {
        auto n = std::dynamic_pointer_cast<ChNodeFEAxyzD>(mesh->GetNode(i));
        id[n.get()] = i - 1;
        csv << 1 << ',' << file << ',' << i - 1;
        V(n->GetPos());
        V(n->GetSlope1());
        N(area.at(i));
        csv << ',' << std::count(boundary.begin(), boundary.end(), (int)i);
        N(n->GetMass());
        csv << '\n';
    }
    for (unsigned int i = 0; i < mesh->GetNumElements(); ++i) {
        auto e = std::dynamic_pointer_cast<ChElementShellANCF_3423>(mesh->GetElement(i));
        csv << 2 << ',' << file << ',' << i;
        for (auto n : {e->GetNodeA(), e->GetNodeB(), e->GetNodeC(), e->GetNodeD()}) csv << ',' << id.at(n.get());
        N(e->GetLengthX());
        N(e->GetLengthY());
        csv << ',' << e->GetNumLayers() << '\n';
    }
}

void obj(int file, const std::string& name, const ChVector3d& pos, const ChMatrix33<>& rot, bool open = false) {
    placement(file, 1, pos, rot);
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChMaterialShellKirchhoff>(
        chrono_types::make_shared<ChElasticityKirchhoffIsothropic>(1e7, 0.3));
    material->SetDensity(1000);
    if (!open) {
        ChMeshFileLoader::BSTShellFromObjFile(mesh, (dir + "/" + name).c_str(), material, 0.02, pos, rot);
    } else {
        auto t = ChTriangleMeshConnected::CreateFromWavefrontFile(dir + "/" + name, false, false);
        std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
        for (auto& v : t->GetCoordsVertices()) {
            n.push_back(chrono_types::make_shared<ChNodeFEAxyz>(rot * v + pos));
            mesh->AddNode(n.back());
        }
        std::vector<std::array<int, 4>> map;
        t->ComputeNeighbouringTriangleMap(map);
        auto& faces = t->GetIndicesVertices();
        for (size_t i = 0; i < faces.size(); ++i) {
            std::shared_ptr<ChNodeFEAxyz> wing[3];
            for (int k = 0; k < 3; ++k) {  // edges 01, 12, 20
                int j = map[i][k + 1];
                int a = faces[i][k], b = faces[i][(k + 1) % 3];
                for (int m = 0; j >= 0 && m < 3; ++m)
                    if (faces[j][m] != a && faces[j][m] != b) wing[k] = n[faces[j][m]];
            }
            auto e = chrono_types::make_shared<ChElementShellBST>();
            e->SetNodes(n[faces[i][0]], n[faces[i][1]], n[faces[i][2]], wing[1], wing[2], wing[0]);
            e->AddLayer(0.02, 0, material);
            mesh->AddElement(e);
        }
    }
    std::map<const void*, int> id;
    for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i) {
        auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i));
        id[n.get()] = i;
        csv << 3 << ',' << file << ',' << i;
        V(n->GetPos());
        csv << '\n';
    }
    for (unsigned int i = 0; i < mesh->GetNumElements(); ++i) {
        auto e = std::dynamic_pointer_cast<ChElementShellBST>(mesh->GetElement(i));
        csv << 4 << ',' << file << ',' << i;
        for (int k = 0; k < 3; ++k) csv << ',' << id.at(e->GetNodeMainTriangle(k).get());
        for (int k = 0; k < 3; ++k) csv << ',' << (e->GetNodeNeighbour(k) ? id.at(e->GetNodeNeighbour(k).get()) : -1);
        csv << ',' << e->GetNumLayers();
        N(e->GetLayer(0).GetThickness());
        N(e->GetLayer(0).GetFiberAngle());
        csv << '\n';
    }
    ChSystemSMC sys;
    sys.Add(mesh);
    sys.Setup();
    sys.Update(0, UpdateFlags::UPDATE_ALL);
    for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i) {
        auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i));
        double t = i + 1;
        n->SetPos(n->GetPos() + 0.05 * ChVector3d(std::sin(t), std::cos(2 * t), std::sin(3 * t)));
    }
    for (unsigned int i = 0; i < mesh->GetNumElements(); ++i) {
        auto e = std::dynamic_pointer_cast<ChElementShellBST>(mesh->GetElement(i));
        ChVectorDynamic<> f(e->GetNumCoordsPosLevel());
        e->ComputeInternalForces(f);
        csv << 8 << ',' << file << ',' << i;
        for (int k = 0; k < f.size(); ++k) N(f(k));
        csv << '\n';
    }
    for (unsigned int i = 0; i < mesh->GetNumElements(); ++i) {
        auto e = std::dynamic_pointer_cast<ChElementShellBST>(mesh->GetElement(i));
        ChMatrixDynamic<> H(e->GetNumCoordsPosLevel(), e->GetNumCoordsPosLevel());
        e->ComputeKRMmatricesGlobal(H, 1, 0.1, 2);
        csv << 9 << ',' << file << ',' << i;
        for (int k = 0; k < H.rows(); ++k)
            for (int l = 0; l < H.cols(); ++l) N(H(k, l));
        csv << '\n';
    }
    ChVectorDynamic<> R = ChVectorDynamic<>::Zero(3 * mesh->GetNumNodes());
    for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i)
        std::dynamic_pointer_cast<ChNodeFEAbase>(mesh->GetNode(i))->NodeSetOffsetVelLevel(3 * i);
    for (unsigned int i = 0; i < mesh->GetNumElements(); ++i) mesh->GetElement(i)->EleIntLoadResidual_F(R, -0.5);
    csv << 10 << ',' << file << ",0";
    for (int k = 0; k < R.size(); ++k) N(R(k));
    csv << '\n';
}

// Mesh 0 has a tetrahedron and bricks between the cables and shells; mesh 1 has one cable, then shells.
void exported(int k) {
    ChSystemSMC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    auto slope = [&](double x, double y, double z, const ChVector3d& d) {
        auto n = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(x, y, z), d);
        mesh->AddNode(n);
        return n;
    };
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> s, c;
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < 3; ++i) s.push_back(slope(0.5 * i, 0.4 * j, 0, VECT_Z));
    for (int i = 0; i < 3; ++i) c.push_back(slope(0.7 * i, 1, 0.1 * i, ChVector3d(1, 0, 0.1).GetNormalized()));
    auto cable = [&](int i) {
        auto section = chrono_types::make_shared<ChBeamSectionCableANCF>();
        section->SetDiameter(0.02);
        section->SetYoungModulus(1e8);
        auto e = chrono_types::make_shared<ChElementCableANCF>();
        e->SetNodes(c[i], c[i + 1]);
        e->SetSection(section);
        mesh->AddElement(e);
    };
    auto shell = [&](int i) {
        auto e = chrono_types::make_shared<ChElementShellANCF_3423>();
        e->SetNodes(s[i], s[i + 1], s[i + 4], s[i + 3]);
        e->SetDimensions(0.5, 0.4);
        e->AddLayer(0.01, 0, chrono_types::make_shared<ChMaterialShellANCF>(1000, 1e7, 0.3));
        mesh->AddElement(e);
    };
    if (k == 0) {
        std::vector<std::shared_ptr<ChNodeFEAxyz>> b;
        for (int z = 0; z < 2; ++z)
            for (auto p : {ChVector3d(0, 2, 0), ChVector3d(1, 2, 0), ChVector3d(1, 3, 0), ChVector3d(0, 3, 0)}) {
                b.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p + ChVector3d(0, 0, z)));
                mesh->AddNode(b.back());
            }
        auto solid = chrono_types::make_shared<ChContinuumElastic>(1e7, 0.3, 1000);
        auto brick = [&]() {
            auto e = chrono_types::make_shared<ChElementHexaANCF_3813>();
            e->SetNodes(b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
            e->SetInertFlexVec(ChVector3d(1, 1, 1));
            e->SetMaterial(solid);
            mesh->AddElement(e);
        };
        auto tetra = [&]() {
            auto e = chrono_types::make_shared<ChElementTetraCorot_4>();
            e->SetNodes(b[0], b[1], b[3], b[4]);
            e->SetMaterial(solid);
            mesh->AddElement(e);
        };
        brick(); shell(0); cable(0); brick(); tetra(); shell(1); cable(1);
    } else {
        cable(0); shell(0); shell(1);
    }
    sys.Setup();
    sys.Update(0, UpdateFlags::UPDATE_ALL);
    std::map<const void*, std::pair<ChVector3d, ChVector3d>> reference;
    for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i)
        if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyzD>(mesh->GetNode(i))) reference[n.get()] = {n->GetPos(), n->GetSlope1()};
    auto coordinates = [&](std::shared_ptr<ChElementBase> e, int what) {
        for (int i = 0; i < 4; ++i) {
            auto n = i < (int)e->GetNumNodes() ? std::dynamic_pointer_cast<ChNodeFEAxyzD>(e->GetNode(i)) : nullptr;
            V(!n ? VNULL : what == 0 ? reference[n.get()].first : what == 1 ? n->GetPos() : n->GetPosDt());
            V(!n ? VNULL : what == 0 ? reference[n.get()].second : what == 1 ? n->GetSlope1() : n->GetSlope1Dt());
        }
    };
    for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i) {
        auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i));
        double t = i + 1;
        n->SetPos(n->GetPos() + ChVector3d(0.01 * std::sin(t), 0.02 * std::cos(2 * t), 0.03 * std::sin(3 * t)));
        n->SetPosDt(i % 3 == 1 ? VNULL : ChVector3d(std::sin(5 * t), 100 * std::cos(t), 1e-6 * t));
        n->SetPosDt2(i % 4 == 2 ? VNULL : ChVector3d(-1e7 * std::sin(t), 1234567.8 * std::cos(t), t));
        if (auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(n)) d->SetSlope1(d->GetSlope1() + ChVector3d(0.01 * std::cos(t), 0.02, 0));
        csv << 5 << ',' << k << ',' << i;
        V(n->GetPos());
        V(n->GetPosDt());
        V(n->GetPosDt2());
        csv << '\n';
    }
    std::map<const ChNodeBase*, int> id;
    for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i) id[mesh->GetNode(i).get()] = i;
    for (unsigned int i = 0; i < mesh->GetNumElements(); ++i) {
        auto e = mesh->GetElement(i);
        auto g = std::dynamic_pointer_cast<ChElementGeneric>(e);
        ChVectorDynamic<> f(e->GetNumCoordsPosLevel());
        e->Update();
        g->ComputeInternalForces(f);
        auto ec = std::dynamic_pointer_cast<ChElementCableANCF>(e);
        auto es = std::dynamic_pointer_cast<ChElementShellANCF_3423>(e);
        auto eb = std::dynamic_pointer_cast<ChElementHexaANCF_3813>(e);
        double deflection = 0;
        ChVector3d strain;
        if (ec) {
            deflection = ec->GetCurrLength() - ec->GetRestLength();
            ec->EvaluateSectionStrain(0.0, strain);
        }
        if (es) {
            es->EvaluateDeflection(deflection);
            auto r = es->EvaluateSectionStrainStress(VNULL, 0).strain;
            strain.Set(r[0], r[1], r[3]);
        }
        csv << 6 << ',' << k << ',' << i << ',' << (ec ? 0 : es ? 1 : eb ? 2 : 3);
        for (unsigned int j = 0; j < 8; ++j) csv << ',' << (j < e->GetNumNodes() ? id.at(e->GetNode(j).get()) : -1);
        N(deflection);
        V(strain);
        csv << '\n';
        if (ec || es) {
            csv << 7 << ',' << k << ',' << i;
            for (int what = 0; what < 3; ++what) coordinates(e, what);
            N(es ? es->GetLengthX() : 0);
            N(es ? es->GetLengthY() : 0);
            csv << '\n';
        }
    }
    auto cells = "cells" + std::to_string(k), frame = "frame" + std::to_string(k);
    ChMeshExporter::WriteMesh(mesh, dir + "/" + cells);
    ChMeshExporter::WriteFrame(mesh, dir + "/" + cells, dir + "/" + frame);
    section(cells);
    section(frame);
}

int main(int argc, char** argv) {
    dir = argv[1];
    std::string data = argv[2];
    csv.open(dir + "/cpp.csv");
    txt.open(dir + "/cpp.txt");
    csv << std::setprecision(17);
    for (auto name : {"skew.mesh", "cube.obj", "tetrahedron.obj", "edge.obj", "open.obj"}) section(name);
    ChMatrix33<> rot(QuatFromAngleAxis(0.7, ChVector3d(1, 2, 2).GetNormalized()));
    ChMatrix33<> stretch = rot;
    stretch.col(1) *= 1.5;
    gmf(0, data + "/fea/Plate.mesh", 1, VNULL, ChMatrix33<>(1));
    gmf(1, data + "/fea/Torus.mesh", 0.5, ChVector3d(1, -2, 3), rot);
    gmf(2, dir + "/skew.mesh", 2, ChVector3d(0.1, 0.2, -0.3), stretch);
    obj(3, "cube.obj", VNULL, ChMatrix33<>(1));
    obj(4, "tetrahedron.obj", ChVector3d(1, 2, 3), rot);
    obj(5, "edge.obj", ChVector3d(0.1, 0.2, -0.3), stretch);
    obj(6, "open.obj", ChVector3d(0, 0, 1), rot, true);
    exported(0);
    exported(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/files.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/files"
"$out/files" "$out" "$root/data" > "$out/log"
