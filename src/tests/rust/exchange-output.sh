#!/usr/bin/env bash
# Usage: bash exchange-output.sh BUILD OUT
# ChOutputASCII text written by the real C++ class for a small system after three steps:
#   output-program.csv  the state that the writer reads, one row per item, 17 digits:
#                       write,frame,time closes a frame; assembly starts a component list;
#                       body,id,name,COM pos rot vel angvel acc angacc,REF (same 19 values);
#                       shaft,id,name,pos,vel,acc,load; joint,id,name,f1,t1,f2,t2,violations...;
#                       couple,id,name,shaft1,shaft2,pos,vel,acc,r1,r2; bushing,id,name,f,t;
#                       tsda,id,name,p1,p2,len,vel,force; rsda,id,name,ang,vel,torque;
#                       lin_motor|rot_motor,id,name,pos,vel,force; mesh,id,name;
#                       node,id,unsupported|xyz|xyzd|xyzrot,values; channel,name,units,value
#   output-frames.txt   ChOutputASCII in FRAMES mode
#   output-series.txt   ChOutputASCII in SERIES mode
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/exchange-output.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/functions/ChFunctionSine.h"

using namespace chrono;
using namespace chrono::fea;

static std::ofstream program;

static void V(const ChVector3d& v) { program << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void Q(const ChQuaterniond& q) { program << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
template <class T>
static void Head(const char* kind, const T& item) {
    program << kind << ',' << item->GetIdentifier() << ',' << item->GetName();
}

static void Dump(const ChAssembly::Components& c) {
    program << "assembly\n";
    for (const auto& b : c.bodies) {
        Head("body", b);
        V(b->GetPos()); Q(b->GetRot()); V(b->GetPosDt()); V(b->GetAngVelParent()); V(b->GetPosDt2()); V(b->GetAngAccParent());
        const auto& r = b->GetFrameRefToAbs();
        V(r.GetPos()); Q(r.GetRot()); V(r.GetPosDt()); V(r.GetAngVelParent()); V(r.GetPosDt2()); V(r.GetAngAccParent());
        program << '\n';
    }
    for (const auto& s : c.shafts) {
        Head("shaft", s);
        program << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2() << ',' << s->GetAppliedLoad() << '\n';
    }
    for (const auto& j : c.joints) {
        Head("joint", j);
        V(j->GetReaction1().force); V(j->GetReaction1().torque); V(j->GetReaction2().force); V(j->GetReaction2().torque);
        auto C = j->GetConstraintViolation();
        for (int i = 0; i < C.size(); i++) program << ',' << C(i);
        program << '\n';
    }
    for (const auto& x : c.couples) {
        Head("couple", x);
        program << ',' << x->GetShaft1()->GetName() << ',' << x->GetShaft2()->GetName() << ',' << x->GetRelativePos() << ','
                << x->GetRelativePosDt() << ',' << x->GetRelativePosDt2() << ',' << x->GetReaction1() << ',' << x->GetReaction2() << '\n';
    }
    for (const auto& l : c.bushings) {
        Head("bushing", l);
        V(l->GetForce()); V(l->GetTorque());
        program << '\n';
    }
    for (const auto& s : c.tsdas) {
        Head("tsda", s);
        V(s->GetPoint1Abs()); V(s->GetPoint2Abs());
        program << ',' << s->GetLength() << ',' << s->GetVelocity() << ',' << s->GetForce() << '\n';
    }
    for (const auto& s : c.rsdas) {
        Head("rsda", s);
        program << ',' << s->GetAngle() << ',' << s->GetVelocity() << ',' << s->GetTorque() << '\n';
    }
    for (const auto& m : c.lin_motors) {
        Head("lin_motor", m);
        program << ',' << m->GetMotorPos() << ',' << m->GetMotorPosDt() << ',' << m->GetMotorForce() << '\n';
    }
    for (const auto& m : c.rot_motors) {
        Head("rot_motor", m);
        program << ',' << m->GetMotorAngle() << ',' << m->GetMotorAngleDt() << ',' << m->GetMotorTorque() << '\n';
    }
    for (const auto& mn : c.mesh_nodes) {
        program << "mesh," << mn.mesh->GetIdentifier() << ',' << mn.mesh->GetName() << '\n';
        for (size_t i = 0; i < mn.nodes.size(); i++) {
            program << "node," << mn.node_ids[i];
            const auto& n = mn.nodes[i];
            if (auto r = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(n)) {
                program << ",xyzrot";
                V(r->GetPos()); V(r->GetPosDt()); Q(r->GetRot()); V(r->GetAngVelParent());
            } else if (auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(n)) {
                program << ",xyzd";
                V(d->GetPos()); V(d->GetPosDt()); V(d->GetSlope1());
            } else if (auto x = std::dynamic_pointer_cast<ChNodeFEAxyz>(n)) {
                program << ",xyz";
                V(x->GetPos()); V(x->GetPosDt());
            } else {
                program << ",unsupported";
            }
            program << '\n';
        }
    }
}

int main(int argc, char** argv) {
    const std::string dir = argv[1];
    program.open(dir + "/output-program.csv");
    program << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->SetName("ground");
    sys.AddBody(ground);
    auto arm = chrono_types::make_shared<ChBodyAuxRef>();
    arm->SetName("arm");
    arm->SetFrameCOMToRef(ChFrame<>(ChVector3d(0.5, 0, 0), QuatFromAngleZ(0.3)));
    arm->SetFrameRefToAbs(ChFrame<>(ChVector3d(0, 1, 0), QuatFromAngleX(0.2)));
    arm->SetMass(2);
    sys.AddBody(arm);
    auto block = chrono_types::make_shared<ChBody>();
    block->SetPos(ChVector3d(1e-5, 123456789, -2));
    block->SetPosDt(ChVector3d(0, 0, 1e6));
    sys.AddBody(block);

    auto hinge = chrono_types::make_shared<ChLinkLockRevolute>();
    hinge->SetName("hinge");
    hinge->Initialize(ground, arm, ChFrame<>(ChVector3d(0, 1, 0)));
    sys.AddLink(hinge);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->SetName("rod");
    rod->Initialize(arm, block, false, ChVector3d(1, 1, 0), ChVector3d(1e-5, 123456789, -2));
    sys.AddLink(rod);
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->SetName("spring");
    spring->Initialize(ground, arm, false, ChVector3d(0, 2, 0), ChVector3d(1, 1, 0.5));
    spring->SetSpringCoefficient(50);
    spring->SetDampingCoefficient(2);
    spring->SetRestLength(0.75);
    sys.AddLink(spring);
    auto coil = chrono_types::make_shared<ChLinkRSDA>();
    coil->SetName("coil");
    coil->Initialize(ground, arm, ChFrame<>(ChVector3d(0, 1, 0)));
    coil->SetSpringCoefficient(10);
    coil->SetRestAngle(-0.5);
    sys.AddLink(coil);
    auto drive = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    drive->SetName("drive");
    drive->Initialize(ground, block, ChFrame<>(ChVector3d(0, 0, -2)));
    drive->SetSpeedFunction(chrono_types::make_shared<ChFunctionSine>(2.0, 1.5));
    sys.AddLink(drive);
    auto slider = chrono_types::make_shared<ChLinkMotorLinearPosition>();
    slider->SetName("slider");
    slider->Initialize(ground, block, ChFrame<>(ChVector3d(0, 0, -2)));
    slider->SetMotionFunction(chrono_types::make_shared<ChFunctionSine>(0.1, 2.0));
    sys.AddLink(slider);

    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto bushing = chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(
        ground, arm, ChFrame<>(ChVector3d(0.5, 1, 0)), ChVector3d(100, 200, 300), ChVector3d(1, 2, 3));
    bushing->SetName("bushing");
    loads->Add(bushing);

    auto input = chrono_types::make_shared<ChShaft>();
    input->SetName("input");
    input->SetInertia(0.5);
    input->SetAppliedLoad(-3.25);
    sys.AddShaft(input);
    auto output = chrono_types::make_shared<ChShaft>();
    output->SetName("output");
    output->SetInertia(2);
    sys.AddShaft(output);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->SetName("gear");
    gear->Initialize(input, output);
    gear->SetTransmissionRatio(-3);
    sys.Add(gear);

    auto mesh = chrono_types::make_shared<ChMesh>();
    auto named = chrono_types::make_shared<ChMesh>();
    named->SetName("cable");
    mesh->SetName("");
    auto n0 = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(1, 2, 3));
    auto n1 = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(0, 1, 0), ChVector3d(0, 0.6, 0.8));
    auto n2 = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(-1, 0, 2), QuatFromAngleY(1.0)));
    auto n3 = chrono_types::make_shared<ChNodeFEAxyzP>(ChVector3d(4, 4, 4));
    n0->SetPosDt(ChVector3d(0.25, 0, 0));
    n2->SetAngVelParent(ChVector3d(0, 3, 0));
    for (auto n : std::vector<std::shared_ptr<ChNodeFEAbase>>{n0, n1, n2})
        mesh->AddNode(n);
    named->AddNode(n3);
    named->AddNode(chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(-0.5, 0.5, 0)));
    sys.Add(mesh);
    sys.Add(named);

    ChAssembly::Components first;
    first.bodies = {ground, arm};
    first.joints = {hinge, rod};
    first.tsdas = {spring};
    first.rsdas = {coil};
    first.bushings = {bushing};
    first.shafts = {input, output};
    first.couples = {gear};
    first.mesh_nodes = {{mesh, {n0, n1, n2}, {0, 1, 2}}, {named, {n3, named->GetNodes()[1]}, {7, 8}}};
    ChAssembly::Components second;
    second.bodies = {block};
    second.lin_motors = {slider};
    second.rot_motors = {drive};

    std::ofstream frames_file(dir + "/output-frames.txt");
    std::ofstream series_file(dir + "/output-series.txt");
    {
        ChOutputASCII frames(frames_file, ChOutput::Mode::FRAMES);
        ChOutputASCII series(series_file, ChOutput::Mode::SERIES);
        const double values[3][2] = {{1e-7, 1234567.0}, {-0.5, 0.0}, {100000, -1e300}};
        for (int frame = 0; frame < 3; frame++) {
            if (frame > 0)
                sys.DoStepDynamics(1e-3);
            std::vector<ChOutput::Channel> channels = {{"speed", "m/s", values[frame][0]}, {"x2", "rad per s", values[frame][1]}};
            Dump(first);
            Dump(second);
            for (const auto& c : channels)
                program << "channel," << c.name << ',' << c.units << ',' << c.value << '\n';
            program << "write," << frame << ',' << sys.GetChTime() << '\n';
            frames.Write(frame, sys.GetChTime(), {&first, &second}, channels);
            series.Write(frame, sys.GetChTime(), {&first, &second}, channels);
        }
    }
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
