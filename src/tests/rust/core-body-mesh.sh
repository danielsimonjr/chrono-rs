#!/usr/bin/env bash
# Usage: bash core-body-mesh.sh BUILD OUT
# Writes OUT/cpp.csv (rust/tests/core-body-mesh.csv) with ChLoadBodyMesh and ChLoadBodyForce as objects (ChLoadBase), in rows
# scene, hook, values. All angular velocities are in body axes. A body is
# position, quaternion, velocity, angular velocity, fixed (14 numbers).
#
# Scenes 0 (free) and 1 (fixed): a tetrahedron on the second of two bodies of mass 2 with a force on vertices 3, 1 and 3.
#   Hook 0: the two bodies, then the vertices, the triangles, the vertices of the forces and the forces.
#   Hook 1: the numbers of forces, of position and velocity coordinates and of field coordinates, IsStiff, SupportsCheckpoint.
#   Hooks 2 and 3: LoadGetStateBlock_x and _w. Hook 4: LoadStateIncrement of hook 2 by 0.01 (i + 1).
#   Hook 5: Q of each force after InputSimpleForces and an update of the system. Hook 6: the same after ComputeQ at the states of hook 4 and w = 0.1 i.
#   Hook 7: K, R and M of each force after CreateJacobianMatrices and ComputeJacobian at the state of the body (free only).
#   Hook 8: LoadIntLoadResidual_F of 0.05 i with the factor 0.7 and the Q of hook 5.
#   Hook 9: LoadIntLoadResidual_Mv and LoadIntLoadLumpedMass_Md of 0.05 i, and the error of the last.
#   Hook 10: the blocks that InjectKRMMatrices adds after LoadKRMMatrices(1.3, 0.4, 0.2).
#   Hook 11: the numbers of forces, vertices and triangles after SetContactMesh of the first triangle, then its vertices.
#   Hook 12: the second body after a force (1, 2, 3) N on vertex 2 of that mesh and a step of 0.01 s without gravity.
# Scenes 10 to 17: ChLoadBodyForce on the free body, with local force = bit 0 and local point = bit 1 of the scene, and the
#   modulation ChFunctionConst(1.75) from scene 14.
#   Hook 0: the body, the force, the point, the factor. Hook 1: GetForce at the end of Update, then Q.
#   Hook 2: the state after an increment of 0.1 (i + 1), and Q there. Hook 3: K and R at the state of the body.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-body-mesh.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cstdio>
#include <vector>

#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLoadBodyMesh.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using Values = std::vector<double>;
struct Descriptor : ChSystemDescriptor {
    using ChSystemDescriptor::m_KRMblocks;
};

void Add(Values& v, const ChVector3d& a) { v.insert(v.end(), {a.x(), a.y(), a.z()}); }
template <class M>
void AddM(Values& v, const M& m) {
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++)
            v.push_back(m(i, j));
}
void Row(int scene, int hook, const Values& v) {
    std::printf("%d,%d", scene, hook);
    for (double x : v)
        std::printf(",%.17g", x == 0 ? 0. : x);
    std::printf("\n");
}
void AddBody(Values& v, ChBody& b) {
    Add(v, b.GetPos());
    auto q = b.GetRot();
    v.insert(v.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
    Add(v, b.GetPosDt());
    Add(v, b.GetAngVelLocal());
    v.push_back(b.IsFixed());
}

std::vector<std::shared_ptr<ChBody>> Bodies(ChSystem& sys, bool fixed) {
    std::vector<std::shared_ptr<ChBody>> out;
    for (int i = 0; i < 2; i++) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(2);
        b->SetInertiaXX({0.3, 0.4, 0.5});
        b->SetPos({0.5 * i, -0.3, 0.2 + i});
        b->SetRot(QuatFromAngleX(0.4 + i) * QuatFromAngleZ(-0.7));
        b->SetPosDt({0.2, 0.1 * i, -0.4});
        b->SetAngVelLocal({0.3, -0.6, 0.9 * i});
        b->SetFixed(i == 1 && fixed);
        sys.AddBody(b);
        out.push_back(b);
    }
    return out;
}

void Mesh(int id) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto bodies = Bodies(sys, id == 1);
    ChTriangleMeshConnected mesh;
    mesh.m_vertices = {{0, 0, 0}, {0.3, 0, 0.1}, {0, 0.4, 0}, {0.1, 0.1, 0.5}};
    mesh.m_face_v_indices = {{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {2, 0, 3}};
    auto load = chrono_types::make_shared<ChLoadBodyMesh>(bodies[1], mesh);
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    container->Add(load);
    std::vector<int> at{3, 1, 3};
    std::vector<ChVector3d> forces{{1, -2, 3}, {0.5, 0.25, -4}, {-1.5, 2.5, 0.75}};
    sys.Setup();
    sys.ForceUpdate();
    load->InputSimpleForces(forces, at);
    sys.Update();  // InputSimpleForces only marks the system for its next update

    Values v;
    for (auto& b : bodies)
        AddBody(v, *b);
    for (auto& p : mesh.m_vertices)
        Add(v, p);
    for (auto& t : mesh.m_face_v_indices)
        v.insert(v.end(), {(double)t[0], (double)t[1], (double)t[2]});
    for (int i : at)
        v.push_back(i);
    for (auto& f : forces)
        Add(v, f);
    Row(id, 0, v);

    int nx = load->LoadGetNumCoordsPosLevel(), nw = load->LoadGetNumCoordsVelLevel();
    Row(id, 1, {(double)load->GetForces().size(), (double)nx, (double)nw, (double)load->LoadGetNumFieldCoords(),
                (double)load->IsStiff(), (double)load->SupportsCheckpoint()});
    ChState x(nx, nullptr), moved(nx, nullptr);
    ChStateDelta w(nw, nullptr), dw(nw, nullptr);
    load->LoadGetStateBlock_x(x);
    load->LoadGetStateBlock_w(w);
    for (int i = 0; i < nw; i++)
        dw(i) = 0.01 * (i + 1);
    moved.setZero(nx, nullptr);
    load->LoadStateIncrement(x, dw, moved);
    v.clear();
    AddM(v, x);
    Row(id, 2, v);
    v.clear();
    AddM(v, w);
    Row(id, 3, v);
    v.clear();
    AddM(v, moved);
    Row(id, 4, v);

    auto Q = [&](int hook) {
        Values q;
        for (auto& f : load->GetForces())
            AddM(q, f->GetQ());
        Row(id, hook, q);
    };
    Q(5);
    ChVectorDynamic<> r(12), other(12), lumped(12);
    for (int i = 0; i < 12; i++)
        r(i) = other(i) = lumped(i) = 0.05 * i;
    load->LoadIntLoadResidual_F(r, 0.7);
    ChStateDelta w2(nw, nullptr);
    for (int i = 0; i < nw; i++)
        w2(i) = 0.1 * i;
    ChState x2 = moved;
    load->ComputeQ(&x2, &w2);
    Q(6);
    if (id == 0) {
        load->CreateJacobianMatrices();
        load->ComputeJacobian(&x, &w);
        v.clear();
        for (auto& f : load->GetForces()) {
            AddM(v, f->GetJacobians()->K);
            AddM(v, f->GetJacobians()->R);
            AddM(v, f->GetJacobians()->M);
        }
        Row(id, 7, v);
    }
    v.clear();
    AddM(v, r);
    Row(id, 8, v);
    double err = 0;
    load->LoadIntLoadResidual_Mv(other, r, 3);
    load->LoadIntLoadLumpedMass_Md(lumped, err, 3);
    v.clear();
    AddM(v, other);
    AddM(v, lumped);
    v.push_back(err);
    Row(id, 9, v);
    if (id == 0) {
        load->LoadKRMMatrices(1.3, 0.4, 0.2);
        Descriptor descriptor;
        descriptor.BeginInsertion();
        load->InjectKRMMatrices(descriptor);
        v.clear();
        for (auto block : descriptor.m_KRMblocks)
            AddM(v, block->GetMatrix());
        Row(id, 10, v);
    }

    ChTriangleMeshConnected first;
    first.m_vertices = {mesh.m_vertices[0], mesh.m_vertices[2], mesh.m_vertices[1]};
    first.m_face_v_indices = {{0, 1, 2}};
    load->SetContactMesh(first);
    v = {(double)load->GetForces().size(), (double)load->GetContactMesh().GetNumVertices(),
         (double)load->GetContactMesh().GetNumTriangles()};
    for (auto& p : load->GetContactMesh().m_vertices)
        Add(v, p);
    Row(id, 11, v);
    load->InputSimpleForces({{1, 2, 3}}, {2});
    sys.DoStepDynamics(0.01);
    v.clear();
    AddBody(v, *bodies[1]);
    Row(id, 12, v);
}

void Force(int id) {
    ChSystemNSC sys;
    auto body = Bodies(sys, false)[1];
    sys.Setup();
    sys.ForceUpdate();
    ChVector3d force(1, -2, 3), point(0.4, 0.3, -0.2);
    double scale = id >= 14 ? 1.75 : 1;
    auto load = chrono_types::make_shared<ChLoadBodyForce>(body, force, (id - 10) & 1, point, (id - 10) & 2);
    if (id >= 14)
        load->SetModulationFunction(chrono_types::make_shared<ChFunctionConst>(1.75));
    static_cast<ChLoadBase&>(*load).Update(0, UpdateFlags::UPDATE_ALL);
    Values v;
    AddBody(v, *body);
    Add(v, force);
    Add(v, point);
    v.push_back(scale);
    Row(id, 0, v);
    v.clear();
    Add(v, load->GetForce());
    AddM(v, load->GetQ());
    Row(id, 1, v);
    ChState x(7, nullptr), moved(7, nullptr);
    ChStateDelta w(6, nullptr), dw(6, nullptr);
    load->LoadGetStateBlock_x(x);
    load->LoadGetStateBlock_w(w);
    for (int i = 0; i < 6; i++)
        dw(i) = 0.1 * (i + 1);
    load->LoadStateIncrement(x, dw, moved);
    load->ComputeQ(&moved, &w);
    v.clear();
    AddM(v, moved);
    AddM(v, load->GetQ());
    Row(id, 2, v);
    load->CreateJacobianMatrices();
    load->ComputeJacobian(&x, &w);
    v.clear();
    AddM(v, load->GetJacobians()->K);
    AddM(v, load->GetJacobians()->R);
    Row(id, 3, v);
}

int main() {
    Mesh(0);
    Mesh(1);
    for (int id = 10; id < 18; id++)
        Force(id);
}
CPP
"${CXX:-$compiler}" -std=c++20 -O2 -DNDEBUG -I"$build" -I"$root/src" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
