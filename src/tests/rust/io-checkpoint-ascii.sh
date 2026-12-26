#!/usr/bin/env bash
# Usage: bash io-checkpoint-ascii.sh BUILD OUT
# The files that ChCheckpointASCII writes for whole systems and for lists of components, from the real classes.
# cases.txt holds blocks "@ NAME" and the text of the file, or of the record, up to the next "@" line:
#   system-NAME        SYSTEM file: rigid (at time 0 and after 40 steps), newmark (rods, 12 steps), hht (rods, 25 steps),
#                      springs (a spring, a rotational spring after more than one turn and a revolute joint, 60 steps),
#                      mixed (springs, motors, gear and pulley, 60 steps)
#   end-NAME           the bodies of the uninterrupted run 20 steps later: position, rotation, velocity, local spin.
#                      The generator fails when the run that continues from the file has other values
#   old-NAME           rigid without the last line, and with accelerations and internal state only, as older versions wrote
#   component-NAME     COMPONENT file of every kind of component, after 60 steps; empty; the single values of
#                      SaveDouble, SaveInteger, SaveVector, SaveChVector3 and SaveChQuaternion
#   component-two-states  the same with two states in the spring, which C++ cannot read back
#   values-component   what the getters of the components return, one kind on a line, 17 digits
#   errors             NAME and the message of the exception of a refused call, one on a line
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/io-checkpoint-ascii.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "chrono/core/ChMatrix.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/physics/ChExternalDynamicsODE.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkLockClearance.h"
#include "chrono/physics/ChLinkLockGear.h"
#include "chrono/physics/ChLinkLockPulley.h"
#include "chrono/physics/ChLinkMotorLinearDriveline.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationDriveline.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

using namespace chrono;
using Type = ChCheckpoint::Type;
using Stepper = ChTimestepper::Type;

std::string dir;
std::ofstream cases;

std::string Slurp(const std::string& path) {
    std::ifstream in(path);
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}

void Put(const std::string& name, const std::string& text) {
    cases << "@ " << name << "\n" << text;
}

std::string File(const std::string& name) { return dir + "/" + name + ".txt"; }

void Spill(const std::string& name, const std::string& text) {
    std::ofstream(File(name)) << text;
}

void Require(bool ok, const char* what) {
    if (!ok) {
        std::cerr << "FAILED " << what << std::endl;
        std::exit(1);
    }
}

void Configure(ChSystem& sys, Stepper stepper) {
    sys.SetNumThreads(1);
    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    solver->UseSparsityPatternLearner(true);
    solver->LockSparsityPattern(true);
    sys.SetSolver(solver);
    sys.SetTimestepperType(stepper);
    if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper())) {
        hht->SetAlpha(-0.2);
        hht->SetMaxIters(50);
        hht->SetAbsTolerances(1e-7);
        hht->SetStepControl(true);
    }
}

std::string Bodies(ChSystem& sys) {
    std::ostringstream s;
    s << std::setprecision(17);
    for (const auto& b : sys.GetBodies()) {
        auto p = b->GetPos();
        auto q = b->GetRot();
        auto v = b->GetPosDt();
        auto w = b->GetAngVelLocal();
        s << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << q.e0() << ' ' << q.e1() << ' ' << q.e2() << ' ' << q.e3() << ' ' << v.x()
          << ' ' << v.y() << ' ' << v.z() << ' ' << w.x() << ' ' << w.y() << ' ' << w.z() << '\n';
    }
    return s.str();
}

std::shared_ptr<ChBody> Add(ChSystem& sys, double mass, const ChVector3d& pos) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(mass);
    body->SetInertiaXX(ChVector3d(0.2, 0.3, 0.45) * mass);
    body->SetPos(pos);
    sys.Add(body);
    return body;
}

void AddRod(ChSystem& sys, std::shared_ptr<ChBody> a, std::shared_ptr<ChBody> b, const ChVector3d& pa, const ChVector3d& pb) {
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(a, b, false, pa, pb);
    sys.AddLink(rod);
}

// Two rods in a chain, a free turning body between them in the list, and a fixed body.
void Rods(ChSystem& sys) {
    sys.SetGravitationalAcceleration(ChVector3d(0.3, -9.81, 0.7));
    auto ground = Add(sys, 1, ChVector3d(0, 0, 0));
    ground->SetFixed(true);
    auto a = Add(sys, 1.5, ChVector3d(0.8, -0.1, 0.2));
    a->SetRot(QuatFromAngleAxis(0.7, ChVector3d(1, 2, -1).GetNormalized()));
    a->SetPosDt(ChVector3d(0, 0.4, 0.8));
    a->SetAngVelLocal(ChVector3d(1.5, -0.5, 2.5));
    auto top = Add(sys, 2, ChVector3d(-2, 1, 0.5));
    top->SetRot(QuatFromAngleAxis(-1.1, ChVector3d(0, 1, 3).GetNormalized()));
    top->SetPosDt(ChVector3d(0.1, 3, -0.2));
    top->SetAngVelLocal(ChVector3d(3, 0.2, -0.4));
    auto b = Add(sys, 0.7, ChVector3d(1.9, -0.4, 0.1));
    b->SetAngVelLocal(ChVector3d(-1, 2, 0.5));
    AddRod(sys, ground, a, ChVector3d(0, 0, 0), ChVector3d(0.8, -0.1, 0.2));
    AddRod(sys, a, b, ChVector3d(0.9, -0.1, 0.2), ChVector3d(1.8, -0.4, 0.1));
}

// The rods with a ball joint and a rigid joint.
void Rigid(ChSystem& sys) {
    Rods(sys);
    auto ground = sys.GetBodies()[0];
    auto arm = Add(sys, 1.2, ChVector3d(0, 0.5, 2));
    arm->SetRot(QuatFromAngleAxis(0.4, ChVector3d(2, -1, 1).GetNormalized()));
    arm->SetAngVelLocal(ChVector3d(0.5, 1, -0.25));
    arm->SetPosDt(arm->GetAngVelParent() % ChVector3d(0, 0.5, 0));
    auto tip = Add(sys, 0.4, ChVector3d(0.1, 1, 2.3));
    tip->SetRot(QuatFromAngleAxis(-0.9, ChVector3d(1, 1, 5).GetNormalized()));
    tip->SetAngVelParent(arm->GetAngVelParent());
    tip->SetPosDt(arm->GetAngVelParent() % ChVector3d(0.1, 1, 0.3));
    auto ball = chrono_types::make_shared<ChLinkLockSpherical>();
    ball->Initialize(arm, ground, ChFramed(ChVector3d(0, 0, 2), QuatFromAngleX(0.3)));
    sys.AddLink(ball);
    auto weld = chrono_types::make_shared<ChLinkLockLock>();
    weld->Initialize(arm, tip, ChFramed(ChVector3d(0.1, 0.9, 2.2), QuatFromAngleY(-0.6)));
    sys.AddLink(weld);
}

// A turning wheel with a rotational spring, between a spring and a joint in the list of links, and a body on the spring.
void Springs(ChSystem& sys) {
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.8, 0));
    auto ground = Add(sys, 1, VNULL);
    ground->SetFixed(true);
    auto wheel = Add(sys, 1, VNULL);
    wheel->SetAngVelLocal(ChVector3d(0, 0, 130));
    auto bob = Add(sys, 1, ChVector3d(1.2, -0.5, 0.3));
    bob->SetAngVelLocal(ChVector3d(0.5, 0.25, -1));
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(bob, ground, false, bob->GetPos(), ChVector3d(1, 1, 0));
    spring->SetRestLength(1);
    spring->SetSpringCoefficient(50);
    sys.AddLink(spring);
    auto rsda = chrono_types::make_shared<ChLinkRSDA>();
    rsda->Initialize(wheel, ground, ChFramed());
    rsda->SetSpringCoefficient(1);
    sys.AddLink(rsda);
    auto revolute = chrono_types::make_shared<ChLinkLockRevolute>();
    revolute->Initialize(wheel, ground, ChFramed());
    sys.AddLink(revolute);
}

// The number of states of the spring in Mixed, 1 or 2.
int spring_states = 1;

class LaggedForceODE : public ChLinkTSDA::ODE {
  public:
    virtual unsigned int GetNumStates() const override { return spring_states; }
    virtual void SetInitialConditions(ChVectorDynamic<>& states, const ChLinkTSDA& link) override {
        states.setConstant(0.5);
        states(0) = 0;
    }
    virtual void CalculateRHS(double time, const ChVectorDynamic<>& states, ChVectorDynamic<>& rhs, const ChLinkTSDA& link) override {
        double f = -100 * link.GetDeformation() - 2 * link.GetVelocity();
        rhs(0) = (f - states(0)) / 0.05;
        if (spring_states > 1)
            rhs(1) = states(0) - states(1);
    }
};

class LaggedForce : public ChLinkTSDA::ForceFunctor {
  public:
    virtual double evaluate(double time, double rest, double length, double vel, const ChLinkTSDA& link) override { return link.GetStates()(0); }
};

class Oscillator : public ChExternalDynamicsODE {
  public:
    virtual Oscillator* Clone() const override { return new Oscillator(*this); }
    virtual bool SupportsCheckpoint() const override { return true; }
    virtual unsigned int GetNumStates() const override { return 2; }
    virtual void SetInitialConditions(ChVectorDynamic<>& y0) override { y0 << 0.3, -0.2; }
    virtual void CalculateRHS(double time, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs) override { rhs << y(1), -30 * y(0) - 0.5 * y(1); }
};

// Every kind of component. Returns the list of ChAssembly::Components.
ChAssembly::Components Mixed(ChSystem& sys) {
    static LaggedForceODE ode;
    ChAssembly::Components c;
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.8, 0));
    auto ground = Add(sys, 1, VNULL);
    ground->SetFixed(true);
    auto link = [&](std::shared_ptr<ChLink> l) { sys.AddLink(l); };

    auto flywheel = Add(sys, 1, VNULL);
    flywheel->SetAngVelLocal(ChVector3d(0, 0, 130));
    auto revolute = chrono_types::make_shared<ChLinkLockRevolute>();
    revolute->Initialize(flywheel, ground, ChFramed());
    link(revolute);
    auto rsda = chrono_types::make_shared<ChLinkRSDA>();
    rsda->Initialize(flywheel, ground, ChFramed());
    rsda->SetSpringCoefficient(1);
    link(rsda);

    auto bob = Add(sys, 1, ChVector3d(1.2, -0.5, 0.3));
    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
    tsda->Initialize(bob, ground, false, bob->GetPos(), ChVector3d(1, 0, 0));
    tsda->SetRestLength(0.4);
    tsda->RegisterODE(&ode);
    tsda->RegisterForceFunctor(chrono_types::make_shared<LaggedForce>());
    link(tsda);
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(bob, ground, false, bob->GetPos(), ChVector3d(1, 1, 0));
    spring->SetSpringCoefficient(50);
    link(spring);

    auto turn = [&](std::shared_ptr<ChLinkMotorRotation> motor, const ChVector3d& pos) {
        auto rotor = Add(sys, 1, pos);
        motor->Initialize(rotor, ground, ChFramed(pos));
        link(motor);
        c.rot_motors.push_back(motor);
        return rotor;
    };
    auto speed = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    auto wheel1 = turn(speed, ChVector3d(-1, 0, 0));
    speed->SetSpeedFunction(chrono_types::make_shared<ChFunctionSine>(130, 0.8, 0.9));
    auto angle = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    turn(angle, ChVector3d(-1, 1, 0));
    angle->SetAngleFunction(chrono_types::make_shared<ChFunctionSine>(4, 1.5));
    auto driveline = chrono_types::make_shared<ChLinkMotorRotationDriveline>();
    turn(driveline, ChVector3d(-1, 2, 0));
    driveline->GetInnerShaft1()->SetInertia(0.4);
    driveline->GetInnerShaft1()->SetAppliedLoad(6);
    driveline->GetInnerShaft2()->SetInertia(0.6);

    auto slide = [&](std::shared_ptr<ChLinkMotorLinear> motor, const ChVector3d& pos) {
        auto slider = Add(sys, 1, pos);
        motor->Initialize(slider, ground, ChFramed(pos));
        link(motor);
        c.lin_motors.push_back(motor);
    };
    auto linear = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
    slide(linear, ChVector3d(5, 0, 0));
    linear->SetSpeedFunction(chrono_types::make_shared<ChFunctionSine>(2, 1.1));
    auto position = chrono_types::make_shared<ChLinkMotorLinearPosition>();
    slide(position, ChVector3d(5, 1, 0));
    position->SetMotionFunction(chrono_types::make_shared<ChFunctionSine>(0.2, 1.3));
    auto screw = chrono_types::make_shared<ChLinkMotorLinearDriveline>();
    slide(screw, ChVector3d(5, 2, 0));
    screw->GetInnerShaft1Lin()->SetInertia(1.5);
    screw->GetInnerShaft1Lin()->SetAppliedLoad(-3);
    screw->GetInnerShaft2Lin()->SetInertia(2.5);
    screw->GetInnerShaft2Rot()->SetInertia(0.5);

    auto wheel2 = Add(sys, 10, ChVector3d(2, 0, 0));
    auto hinge2 = chrono_types::make_shared<ChLinkLockRevolute>();
    hinge2->Initialize(wheel2, ground, ChFramed(wheel2->GetPos()));
    link(hinge2);
    auto wheel3 = Add(sys, 10, ChVector3d(-1, -5, 0));
    auto hinge3 = chrono_types::make_shared<ChLinkLockRevolute>();
    hinge3->Initialize(wheel3, ground, ChFramed(wheel3->GetPos()));
    link(hinge3);
    auto gear = chrono_types::make_shared<ChLinkLockGear>();
    gear->Initialize(wheel1, wheel2, ChFramed());
    gear->SetTransmissionRatio(0.5);
    gear->SetEnforcePhase(true);
    gear->SetPhaseAutomatically();
    gear->SetPressureAngle(20 * CH_DEG_TO_RAD);
    link(gear);
    auto pulley = chrono_types::make_shared<ChLinkLockPulley>();
    pulley->Initialize(wheel1, wheel3, ChFramed());
    pulley->SetRadius1(1.0);
    pulley->SetRadius2(1.5);
    pulley->SetEnforcePhase(true);
    link(pulley);

    for (int i = 0; i < 4; i++) {
        auto shaft = chrono_types::make_shared<ChShaft>();
        shaft->SetInertia(0.5 + i);
        shaft->SetPos(0.1 * i);
        shaft->SetPosDt(1 - 0.7 * i);
        sys.AddShaft(shaft);
        c.shafts.push_back(shaft);
    }
    auto geared = chrono_types::make_shared<ChShaftsGear>();
    geared->Initialize(c.shafts[0], c.shafts[1]);
    geared->SetTransmissionRatio(-0.4);
    sys.Add(geared);
    auto spin = chrono_types::make_shared<ChShaftsMotorSpeed>();
    spin->Initialize(c.shafts[2], c.shafts[3]);
    spin->SetSpeedFunction(chrono_types::make_shared<ChFunctionSine>(5, 0.7));
    sys.Add(spin);

    auto osc = chrono_types::make_shared<Oscillator>();
    osc->Initialize();
    sys.Add(osc);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto torque = chrono_types::make_shared<ChLoadBodyBodyTorque>(bob, ground, ChVector3d(0.1, 0.2, 0.3), false);
    loads->Add(torque);

    // The gear and pulley markers are set at an update of the visual assets.
    sys.Setup();
    sys.Update();

    c.bodies = sys.GetBodies();
    c.joints = {revolute, hinge2, hinge3, gear, pulley};
    c.couples = {geared, spin};
    c.tsdas = {tsda, spring};
    c.rsdas = {rsda};
    c.bushings = {torque};
    c.items = {osc, loads};
    return c;
}

std::string Values(const ChAssembly::Components& c) {
    std::ostringstream s;
    s << std::setprecision(17);
    s << "shafts";
    for (auto& x : c.shafts)
        s << ' ' << x->GetPos() << ' ' << x->GetPosDt();
    s << "\ntsda";
    for (auto& x : c.tsdas)
        for (int i = 0; i < x->GetStates().size(); i++)
            s << ' ' << x->GetStates()(i);
    s << "\nrsda";
    for (auto& x : c.rsdas)
        s << ' ' << x->GetAngle();
    s << "\nrotation";
    for (auto& x : c.rot_motors)
        s << ' ' << x->GetMotorAngle();
    auto r = std::static_pointer_cast<ChLinkMotorRotationDriveline>(c.rot_motors[2]);
    for (auto x : {r->GetInnerShaft1(), r->GetInnerShaft2()})
        s << ' ' << x->GetPos() << ' ' << x->GetPosDt();
    s << "\nlinear";
    auto l = std::static_pointer_cast<ChLinkMotorLinearDriveline>(c.lin_motors[2]);
    for (auto x : {l->GetInnerShaft1Lin(), l->GetInnerShaft2Lin(), l->GetInnerShaft2Rot()})
        s << ' ' << x->GetPos() << ' ' << x->GetPosDt();
    s << "\nodes";
    auto o = std::static_pointer_cast<Oscillator>(c.items[0]);
    s << ' ' << o->GetStates()(0) << ' ' << o->GetStates()(1) << '\n';
    return s.str();
}

void RunSystem(const std::string& name, const std::function<void(ChSystem&)>& make, int before, double h, Stepper stepper) {
    ChSystemNSC a, b;
    Configure(a, stepper);
    make(a);
    for (int i = 0; i < before; i++)
        a.DoStepDynamics(h);
    {
        ChCheckpointASCII cp(Type::SYSTEM);
        cp.Save(&a);
        cp.WriteFile(File(name));
    }
    Put("system-" + name, Slurp(File(name)));
    for (int i = 0; i < 20; i++)
        a.DoStepDynamics(h);
    Configure(b, stepper);
    make(b);
    {
        ChCheckpointASCII cp(Type::SYSTEM);
        cp.ReadFile(File(name));
        cp.Load(&b);
    }
    {
        ChCheckpointASCII cp(Type::SYSTEM);
        cp.Save(&b);
        cp.WriteFile(File(name + "-again"));
        Require(Slurp(File(name + "-again")) == Slurp(File(name)), "a loaded system writes the same file");
    }
    for (int i = 0; i < 20; i++)
        b.DoStepDynamics(h);
    Require(Bodies(a) == Bodies(b), "the continued run");
    Put("end-" + name, Bodies(a));
}

// Pointers to the protected members of the base class.
struct Open : ChCheckpoint {
    static constexpr auto save_double = &Open::SaveDouble;
    static constexpr auto save_integer = &Open::SaveInteger;
    static constexpr auto save_vector = &Open::SaveVector;
    static constexpr auto save_vec3 = &Open::SaveChVector3;
    static constexpr auto save_quat = &Open::SaveChQuaternion;
    static constexpr auto load_double = &Open::LoadDouble;
    static constexpr auto load_integer = &Open::LoadInteger;
    static constexpr auto load_vector = &Open::LoadVector;
    static constexpr auto load_vec3 = &Open::LoadChVector3;
    static constexpr auto load_quat = &Open::LoadChQuaternion;
};

std::string errors;
void Error(const std::string& name, const std::function<void()>& f) {
    std::string what = "none";
    try {
        f();
    } catch (const std::exception& e) {
        what = e.what();
    }
    errors += name + ' ' + what + '\n';
}

void Load(const std::string& name, const std::function<void(ChSystem&)>& make) {
    ChSystemNSC sys;
    make(sys);
    ChCheckpointASCII cp(Type::SYSTEM);
    cp.ReadFile(File(name));
    cp.Load(&sys);
}

int main(int argc, char** argv) {
    dir = argv[1];
    cases.open(argv[2]);
    const double h = 1e-2;
    RunSystem("start", Rigid, 0, h, Stepper::EULER_IMPLICIT_LINEARIZED);
    RunSystem("rigid", Rigid, 40, h, Stepper::EULER_IMPLICIT_LINEARIZED);
    RunSystem("newmark", Rods, 12, h, Stepper::NEWMARK);
    RunSystem("hht", Rods, 25, h, Stepper::HHT);
    RunSystem("springs", Springs, 60, 1e-3, Stepper::EULER_IMPLICIT_LINEARIZED);
    RunSystem("mixed", [](ChSystem& s) { Mixed(s); }, 60, 1e-3, Stepper::EULER_IMPLICIT_LINEARIZED);

    // Older files.
    std::string text = Slurp(File("rigid"));
    text.pop_back();
    std::string head = text.substr(0, text.rfind('\n') + 1);
    Spill("old-states", head);
    Put("old-states", head);
    Load("old-states", Rigid);
    {
        auto reader = ChCheckpointReader();
        std::istringstream line(text.substr(head.size()));
        std::vector<ChCheckpointEntry> entries;
        size_t n;
        line >> n;
        for (size_t i = 0; i < n; i++) {
            ChCheckpointEntry e;
            line >> e.value;
            entries.push_back(e);
        }
        ChCheckpointReader all(entries);
        ChVectorDynamic<> a;
        ChCheckpointReader internal;
        all.Read(a);
        all.Read(internal);
        size_t keep = 3 + a.size();
        keep += static_cast<size_t>(entries[keep - 1].value);
        std::ostringstream out;
        out << std::setprecision(17) << keep;
        for (size_t i = 0; i < keep; i++)
            out << ' ' << entries[i].value;
        Spill("old-internal", head + out.str() + "\n");
        Put("old-internal", Slurp(File("old-internal")));
        Load("old-internal", Rigid);
    }

    // Components.
    {
        ChSystemNSC a, b;
        Configure(a, Stepper::EULER_IMPLICIT_LINEARIZED);
        auto ca = Mixed(a);
        for (int i = 0; i < 60; i++)
            a.DoStepDynamics(1e-3);
        ChCheckpointASCII cp(Type::COMPONENT);
        cp.Save(a.GetChTime(), ca);
        cp.WriteFile(File("every"));
        Put("component-every", Slurp(File("every")));
        Put("values-component", Values(ca));
        auto cb = Mixed(b);
        ChCheckpointASCII in(Type::COMPONENT);
        in.ReadFile(File("every"));
        double time;
        in.Load(time, cb);
        // The links compute their angles in an update.
        b.SetChTime(time);
        b.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        if (Values(ca) != Values(cb))
            std::cerr << Values(ca) << Values(cb);
        Require(time == a.GetChTime() && Values(ca) == Values(cb), "loaded components");
        ChCheckpointASCII again(Type::COMPONENT);
        again.Save(time, cb);
        again.WriteFile(File("every-again"));
        Require(Slurp(File("every-again")) == Slurp(File("every")), "loaded components write the same file");

        // SaveLinSprings writes the states of a spring in a column, LoadLinSprings reads them from one line.
        spring_states = 2;
        {
            ChSystemNSC s;
            Configure(s, Stepper::EULER_IMPLICIT_LINEARIZED);
            auto c = Mixed(s);
            for (int i = 0; i < 60; i++)
                s.DoStepDynamics(1e-3);
            ChCheckpointASCII two(Type::COMPONENT);
            two.Save(s.GetChTime(), c);
            two.WriteFile(File("two-states"));
            Put("component-two-states", Slurp(File("two-states")));
        }
        Error("two-states", [&]() {
            ChSystemNSC s;
            auto c = Mixed(s);
            ChCheckpointASCII two(Type::COMPONENT);
            two.ReadFile(File("two-states"));
            two.Load(c);
        });
        spring_states = 1;

        ChAssembly::Components none;
        ChCheckpointASCII empty(Type::COMPONENT);
        empty.Save(0.1, none);
        empty.WriteFile(File("empty"));
        Put("component-empty", Slurp(File("empty")));

        auto load = [&](const std::string& name, const std::function<void(ChAssembly::Components&)>& change, const std::string& text) {
            Error(name, [&]() {
                ChSystemNSC s;
                auto c = Mixed(s);
                change(c);
                Spill("bad", text);
                ChCheckpointASCII cp(Type::COMPONENT);
                cp.ReadFile(File("bad"));
                cp.Load(c);
            });
        };
        std::string every = Slurp(File("every"));
        auto cut = [&](int lines) {
            std::string t = every;
            for (int i = 0; i < lines; i++) {
                t.pop_back();
                t = t.substr(0, t.rfind('\n') + 1);
            }
            return t;
        };
        auto keep = [](ChAssembly::Components&) {};
        load("missing-item", keep, cut(1));
        load("missing-motor", keep, cut(3));
        load("missing-rsda", keep, cut(10));
        load("missing-joints", keep, cut(13));
        load("item-size", [](ChAssembly::Components& c) { c.items = {c.items[1], c.items[0]}; }, every);
        load("joint-kind", [](ChAssembly::Components& c) { std::swap(c.joints[0], c.joints[3]); }, every);
        Error("unsupported-item", [&]() {
            ChSystemNSC s;
            auto body1 = Add(s, 1, VNULL);
            auto body2 = Add(s, 1, VNULL);
            auto pin = chrono_types::make_shared<ChLinkLockClearance>();
            pin->Initialize(body1, body2, ChFramed());
            s.AddLink(pin);
            ChAssembly::Components c;
            c.items = {pin};
            ChCheckpointASCII cp(Type::COMPONENT);
            cp.Save(0, c);
        });
        Error("unsupported-system", [&]() {
            ChSystemNSC s;
            auto body1 = Add(s, 1, VNULL);
            auto body2 = Add(s, 1, VNULL);
            auto pin = chrono_types::make_shared<ChLinkLockClearance>();
            pin->Initialize(body1, body2, ChFramed());
            s.AddLink(pin);
            ChCheckpointASCII cp(Type::SYSTEM);
            cp.Save(&s);
        });
    }

    // Single values.
    {
        ChCheckpointASCII cp(Type::COMPONENT);
        ChCheckpoint& base = cp;
        base.SetTime(-2.5);
        (base.*Open::save_double)(1. / 3);
        (base.*Open::save_double)(-0.);
        (base.*Open::save_double)(1e300);
        (base.*Open::save_integer)(-2147483647);
        (base.*Open::save_vector)({1.5, -2e-7, 1. / 7});
        (base.*Open::save_vector)({});
        (base.*Open::save_vec3)(ChVector3d(0.1, 1e-300, 3));
        (base.*Open::save_quat)(ChQuaterniond(0.5, -0.5, 0.1, 1e22));
        cp.WriteFile(File("values"));
        Put("component-values", Slurp(File("values")));
        ChCheckpointASCII in(Type::COMPONENT);
        in.ReadFile(File("values"));
        ChCheckpoint& r = in;
        double d;
        int i;
        std::vector<double> v(3), e;
        ChVector3d p;
        ChQuaterniond q;
        (r.*Open::load_double)(d);
        Require(d == 1. / 3 && r.GetTime() == -2.5, "double");
        (r.*Open::load_double)(d);
        (r.*Open::load_double)(d);
        Require(d == 1e300, "large double");
        (r.*Open::load_integer)(i);
        Require(i == -2147483647, "integer");
        (r.*Open::load_vector)(v);
        Require(v[1] == -2e-7, "vector");
        (r.*Open::load_vector)(e);
        (r.*Open::load_vec3)(p);
        Require(p == ChVector3d(0.1, 1e-300, 3), "vector3");
        (r.*Open::load_quat)(q);
        Require(q == ChQuaterniond(0.5, -0.5, 0.1, 1e22), "quaternion");
        Error("not-open", [&]() {
            ChCheckpointASCII c(Type::COMPONENT);
            double x;
            (static_cast<ChCheckpoint&>(c).*Open::load_double)(x);
        });
        Error("not-component", [&]() {
            ChCheckpointASCII c(Type::SYSTEM);
            (static_cast<ChCheckpoint&>(c).*Open::save_double)(1);
        });
    }
    Error("file-type", [&]() {
        ChCheckpointASCII cp(Type::SYSTEM);
        cp.ReadFile(File("every"));
    });
    Error("states", [&]() { Load("rigid", Rods); });
    Error("constraints", [&]() {
        Load("rigid", [](ChSystem& s) {
            Rigid(s);
            s.RemoveLink(s.GetLinks().back());
        });
    });
    Error("truncated", [&]() {
        std::string t = Slurp(File("rigid"));
        Spill("short", t.substr(0, t.rfind(' ')) + "\n");
        Load("short", Rigid);
    });
    Error("further-line", [&]() {
        Spill("further", Slurp(File("rigid")) + "3 1 2 3\n");
        Load("further", Rigid);
    });
    Error("format", [&]() { throw std::runtime_error(ChCheckpoint::GetFormatAsString(ChCheckpoint::Format::ASCII)); });
    Error("system", [&]() { throw std::runtime_error(ChCheckpoint::GetTypeAsString(Type::SYSTEM)); });
    Error("component", [&]() { throw std::runtime_error(ChCheckpoint::GetTypeAsString(Type::COMPONENT)); });
    Put("errors", errors);
    return cases ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
mkdir -p "$tmp/files"
"$tmp/reference" "$tmp/files" "$out/cases.txt" > "$tmp/log" 2>&1 || { tail -20 "$tmp/log"; exit 1; }
