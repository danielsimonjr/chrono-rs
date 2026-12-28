#!/usr/bin/env bash
# Usage: bash src/tests/rust/output-hdf5.sh BUILD OUT [RUST | --live WASM]
# BUILD is a shared Chrono_core build configured with -DCH_ENABLE_HDF5=ON.
# A pendulum, a slider and a wheel with a revolute joint, a TSDA, an RSDA, a
# spherical bushing, a linear and a rotational motor, two shafts with a gear, three
# FEA nodes of three types in two meshes and two channels are written for 5 frames
# by the real ChOutputASCII and ChOutputHDF5 in both modes. The pendulum is in the
# first component set and the slider and wheel in the second, so the HDF5 frames
# must contain all three bodies, in order. Keep the old files for compiled_quirks.
# OUT receives output.{FRAMES,SERIES}.{txt,h5} and the headerless cpp.csv of
# the inputs, one record per line: frame, kind, then the values (17 digits).
#  0 time: time                     1 body: set, index, id, COM pos, rot, vel,
#  angular vel, acc, angular acc, then the same six for the REF frame
#  2 shaft: id, pos, vel, acc, load 3 joint: id, force1, torque1, force2, torque2,
#  violation count and values       4 couple: id, rel pos, vel, acc, reaction 1, 2
#  5 TSDA: id, point1, point2, length, velocity, force
#  6 RSDA: id, angle, velocity, torque  7 bushing: id, force, torque
#  8 linear motor: id, pos, vel, force  9 rotational motor: id, angle, vel, torque
#  10 FEA node: mesh, index, id, pos, vel, has rot, rot, angular vel, has slope,
#  slope                            11 channel: index, value
#  12 mesh identifier: mesh, identifier
# With RUST, a directory holding normal-mode output.{FRAMES,SERIES}.h5, h5diff
# compares them with the C++ files and h5py (from $PYTHON, default python3) reads
# every data set, attribute and compound padding byte of both.
# --live WASM replays cpp.csv through the native and WebAssembly writers first,
# preserving the old fixtures exclusively for compiled_quirks comparisons.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/output-hdf5.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/output.cpp" <<'CPP'
#include <cstdio>
#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/input_output/ChOutputHDF5.h"

using namespace chrono;

static void p(double x) { std::printf(",%.17g", x); }
static void v(const ChVector3d& x) { p(x.x()); p(x.y()); p(x.z()); }
static void q(const ChQuaterniond& x) { p(x.e0()); p(x.e1()); p(x.e2()); p(x.e3()); }

int main(int argc, char** argv) {
    std::string dir = argv[1];
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));
    sys.SetSolverType(ChSolver::Type::MINRES);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->SetName("ground");
    sys.AddBody(ground);
    auto pend = chrono_types::make_shared<ChBody>();
    pend->SetName("pendulum");
    pend->SetMass(2);
    pend->SetInertiaXX(ChVector3d(0.1, 0.2, 0.3));
    pend->SetPos(ChVector3d(1, 0, 0));
    pend->SetRot(QuatFromAngleZ(0.3));
    pend->SetAngVelLocal(ChVector3d(0.1, -0.2, 0.5));
    sys.AddBody(pend);
    auto slider = chrono_types::make_shared<ChBody>();
    slider->SetName("slider");
    slider->SetPos(ChVector3d(0, -1, 0.5));
    slider->SetPosDt(ChVector3d(0.25, 0, 0));
    sys.AddBody(slider);
    auto wheel = chrono_types::make_shared<ChBody>();
    wheel->SetName("wheel");
    wheel->SetPos(ChVector3d(-1, 0.5, 0));
    wheel->SetRot(QuatFromAngleX(-2.9));
    sys.AddBody(wheel);

    auto rev = chrono_types::make_shared<ChLinkLockRevolute>();
    rev->SetName("hinge");
    rev->Initialize(ground, pend, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
    sys.AddLink(rev);
    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
    tsda->SetName("spring");
    tsda->Initialize(ground, wheel, false, ChVector3d(-1, 1, 0), ChVector3d(-1, 0.5, 0));
    tsda->SetSpringCoefficient(200);
    tsda->SetDampingCoefficient(5);
    tsda->SetRestLength(0.4);
    sys.AddLink(tsda);
    auto rsda = chrono_types::make_shared<ChLinkRSDA>();
    rsda->SetName("torsion");
    rsda->Initialize(pend, wheel, ChFrame<>(ChVector3d(0, 0.25, 0), QUNIT));
    rsda->SetSpringCoefficient(30);
    rsda->SetDampingCoefficient(1);
    rsda->SetRestAngle(0.2);
    sys.AddLink(rsda);
    auto lin = chrono_types::make_shared<ChLinkMotorLinearPosition>();
    lin->SetName("pusher");
    lin->Initialize(slider, ground, ChFrame<>(ChVector3d(0, -1, 0.5), QUNIT));
    lin->SetMotorFunction(chrono_types::make_shared<ChFunctionSine>(0.1, 2.0));
    sys.AddLink(lin);
    auto rot = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    rot->SetName("spinner");
    rot->Initialize(wheel, ground, ChFrame<>(ChVector3d(-1, 0.5, 0), QUNIT));
    rot->SetMotorFunction(chrono_types::make_shared<ChFunctionConst>(-1.5));
    sys.AddLink(rot);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto bush = chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(
        pend, wheel, ChFrame<>(ChVector3d(0, 0.5, 0), QUNIT), ChVector3d(1e3, 2e3, 3e3), ChVector3d(10, 20, 30));
    bush->SetName("bushing");
    loads->Add(bush);

    auto s1 = chrono_types::make_shared<ChShaft>();
    s1->SetName("input");
    s1->SetInertia(0.5);
    s1->SetAppliedLoad(2.0);
    sys.AddShaft(s1);
    auto s2 = chrono_types::make_shared<ChShaft>();
    s2->SetName("output");
    s2->SetInertia(1.5);
    s2->SetPosDt(-0.75);
    sys.AddShaft(s2);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->SetName("gear");
    gear->Initialize(s1, s2);
    gear->SetTransmissionRatio(-3.0);
    sys.Add(gear);

    auto mesh = chrono_types::make_shared<fea::ChMesh>();
    mesh->SetName("beam");
    auto n0 = chrono_types::make_shared<fea::ChNodeFEAxyz>(ChVector3d(0, 2, 0));
    n0->SetMass(0.5);
    n0->SetPosDt(ChVector3d(0, 1, 0));
    auto n1 = chrono_types::make_shared<fea::ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(1, 2, 0), QuatFromAngleY(0.7)));
    n1->SetMass(0.5);
    n1->GetInertia() = ChMatrix33<>(0.01);
    n1->SetAngVelLocal(ChVector3d(0.3, 0, -0.1));
    mesh->AddNode(n0);
    mesh->AddNode(n1);
    sys.Add(mesh);
    auto unnamed = chrono_types::make_shared<fea::ChMesh>();
    auto n2 = chrono_types::make_shared<fea::ChNodeFEAxyzD>(ChVector3d(2, 2, 0), ChVector3d(0, 0.6, 0.8));
    n2->SetMass(0.25);
    unnamed->AddNode(n2);
    sys.Add(unnamed);

    ChAssembly::Components c1, c2;
    c1.bodies = {pend};
    c1.shafts = {s1, s2};
    c1.joints = {rev};
    c1.couples = {gear};
    c1.bushings = {bush};
    c1.tsdas = {tsda};
    c1.rsdas = {rsda};
    c1.lin_motors = {lin};
    c1.rot_motors = {rot};
    c1.mesh_nodes = {{mesh, {n0, n1}, {7, 9}}, {unnamed, {n2}, {4}}};
    c2.bodies = {slider, wheel};

    std::printf("-1,12,0,%d\n-1,12,1,%d\n", mesh->GetIdentifier(), unnamed->GetIdentifier());
    std::vector<std::unique_ptr<ChOutput>> outputs;
    for (auto mode : {ChOutput::Mode::FRAMES, ChOutput::Mode::SERIES}) {
        outputs.push_back(std::make_unique<ChOutputASCII>(dir, "output", mode));
        outputs.push_back(std::make_unique<ChOutputHDF5>(dir, "output", mode));
    }
    for (int frame = 0; frame < 5; frame++) {
        if (frame > 0)
            for (int i = 0; i < 5; i++)
                sys.DoStepDynamics(0.004);
        double t = sys.GetChTime();
        std::vector<ChOutput::Channel> channels = {{"energy", "J", 0.5 * pend->GetPosDt().Length2() - 1e-3 * frame},
                                                   {"stroke", "m", lin->GetMotorPos()}};
        std::printf("%d,0", frame);
        p(t);
        std::printf("\n");
        for (int set = 0; set < 2; set++) {
            const auto& c = set == 0 ? c1 : c2;
            for (size_t i = 0; i < c.bodies.size(); i++) {
                const auto& b = c.bodies[i];
                const auto& r = b->GetFrameRefToAbs();
                std::printf("%d,1,%d,%zu,%d", frame, set, i, b->GetIdentifier());
                v(b->GetPos()); q(b->GetRot()); v(b->GetPosDt()); v(b->GetAngVelParent());
                v(b->GetPosDt2()); v(b->GetAngAccParent());
                v(r.GetPos()); q(r.GetRot()); v(r.GetPosDt()); v(r.GetAngVelParent());
                v(r.GetPosDt2()); v(r.GetAngAccParent());
                std::printf("\n");
            }
        }
        for (const auto& s : c1.shafts) {
            std::printf("%d,2,%d", frame, s->GetIdentifier());
            p(s->GetPos()); p(s->GetPosDt()); p(s->GetPosDt2()); p(s->GetAppliedLoad());
            std::printf("\n");
        }
        auto C = rev->GetConstraintViolation();
        std::printf("%d,3,%d", frame, rev->GetIdentifier());
        v(rev->GetReaction1().force); v(rev->GetReaction1().torque);
        v(rev->GetReaction2().force); v(rev->GetReaction2().torque);
        p(double(C.size()));
        for (int i = 0; i < C.size(); i++)
            p(C(i));
        std::printf("\n%d,4,%d", frame, gear->GetIdentifier());
        p(gear->GetRelativePos()); p(gear->GetRelativePosDt()); p(gear->GetRelativePosDt2());
        p(gear->GetReaction1()); p(gear->GetReaction2());
        std::printf("\n%d,5,%d", frame, tsda->GetIdentifier());
        v(tsda->GetPoint1Abs()); v(tsda->GetPoint2Abs());
        p(tsda->GetLength()); p(tsda->GetVelocity()); p(tsda->GetForce());
        std::printf("\n%d,6,%d", frame, rsda->GetIdentifier());
        p(rsda->GetAngle()); p(rsda->GetVelocity()); p(rsda->GetTorque());
        std::printf("\n%d,7,%d", frame, bush->GetIdentifier());
        v(bush->GetForce()); v(bush->GetTorque());
        std::printf("\n%d,8,%d", frame, lin->GetIdentifier());
        p(lin->GetMotorPos()); p(lin->GetMotorPosDt()); p(lin->GetMotorForce());
        std::printf("\n%d,9,%d", frame, rot->GetIdentifier());
        p(rot->GetMotorAngle()); p(rot->GetMotorAngleDt()); p(rot->GetMotorTorque());
        std::printf("\n");
        for (size_t m = 0; m < c1.mesh_nodes.size(); m++) {
            const auto& mn = c1.mesh_nodes[m];
            for (size_t i = 0; i < mn.nodes.size(); i++) {
                auto s = ChOutput::GetMeshNodeState(mn.nodes[i]);
                std::printf("%d,10,%zu,%zu,%u", frame, m, i, mn.node_ids[i]);
                v(s.pos); v(s.lin_vel);
                p(s.has_rot); q(s.has_rot ? s.rot : QUNIT); v(s.has_rot ? s.ang_vel : VNULL);
                p(s.has_slope); v(s.has_slope ? s.slope : VNULL);
                std::printf("\n");
            }
        }
        for (size_t i = 0; i < channels.size(); i++) {
            std::printf("%d,11,%zu", frame, i);
            p(channels[i].value);
            std::printf("\n");
        }
        for (auto& o : outputs)
            o->Write(frame, t, {&c1, &c2}, channels);
    }
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" $(pkg-config --cflags hdf5) \
    "$tmp/output.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o "$tmp/output"
"$tmp/output" "$out" > "$out/cpp.csv"

if [[ -n ${3:-} ]]; then
    if [[ $3 == --live ]]; then
        wasm=$(realpath "${4:?Provide the compiled chrono_rs.wasm}")
        CHRONO_OUTPUT_PROBE="$out" cargo test --manifest-path "$root/rust/Cargo.toml" --locked --test output_hdf5 documented_frames_keep_every_component_set
        CHRONO_OUTPUT_PROBE="$out" node "$root/rust/tests/output_hdf5.mjs" "$wasm"
        rust="$out/native"
    else
        rust=$(realpath "$3")
    fi
    for mode in FRAMES SERIES; do
        h5diff -v "$out/output.$mode.h5" "$rust/output.$mode.h5"
        "${PYTHON:-python3}" - "$out/output.$mode.h5" "$rust/output.$mode.h5" <<'PY'
import sys
import h5py
import numpy as np

def items(path):
    out = {}
    with h5py.File(path, "r") as f, open(path, "rb") as raw:
        def visit(name, obj):
            attrs = {k: (v.decode() if isinstance(v, bytes) else v) for k, v in obj.attrs.items()}
            data = obj[()] if isinstance(obj, h5py.Dataset) else None
            if data is not None and data.dtype.names:
                # HDF5 conversions may discard padding. Inspect bytes in the contiguous file itself.
                gaps = np.ones(data.dtype.itemsize, dtype=bool)
                for field, offset in data.dtype.fields.values():
                    gaps[offset:offset + field.itemsize] = False
                raw.seek(obj.id.get_offset())
                records = np.frombuffer(raw.read(data.nbytes), dtype=np.uint8).reshape(data.size, -1)
                assert not records[:, gaps].any(), (path, name, "nonzero padding")
            out[name] = (data, attrs)
        f.visititems(visit)
    return out

a, b = items(sys.argv[1]), items(sys.argv[2])
assert a.keys() == b.keys(), (sorted(a), sorted(b))
for name in a:
    (x, xa), (y, ya) = a[name], b[name]
    assert xa.keys() == ya.keys() and all(np.array_equal(xa[k], ya[k]) for k in xa), name
    if x is not None:
        assert x.dtype == y.dtype, name
        for field in x.dtype.names or [None]:
            u, v = (x, y) if field is None else (x[field], y[field])
            assert np.array_equal(u, v, equal_nan=u.dtype.kind == "f"), (name, field)
print(sys.argv[2], len(a), "objects equal")
PY
    done
fi
