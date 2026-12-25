#!/usr/bin/env bash
# Usage: bash system-items.sh BUILD OUT
# The item lists of a ChSystem, its searches and its update flag, after each of a sequence of edits of one system.
# Each row: event, time, the bodies before the flush of the batch by Setup, counts after it (bodies, shafts, links, active links, other items, active other items), IsUpdated,
# ComputeCollisions, the calls of CustomEndOfStep, then for each of the names a to g the position that Search,
# SearchLink and SearchOtherPhysicsItem find in the list of its kind (100 kind + position, kind 0 body, 1 shaft, 2 link,
# 3 other; -1 none), the position in the order of adding of each link (4 values, -1 for none), the number of lines
# of ShowHierarchy with BODY, MARKER, FORCE, SHAFT, LINK, PHYSICS ITEM, the state (2) of the last external item (0 without
# one), and the height of the second body.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/system-items.cpp" <<'CPP'
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChExternalDynamicsODE.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

class System : public ChSystemNSC {
  public:
    int ends = 0;
    void CustomEndOfStep() override { ends++; }
};

// y' = c sin(2 t) - y
class Ode : public ChExternalDynamicsODE {
  public:
    Ode(double c) : c(c) {}
    unsigned int GetNumStates() const override { return 2; }
    void SetInitialConditions(ChVectorDynamic<>& y0) override { y0 << 1, c; }
    void CalculateRHS(double t, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs) override {
        rhs(0) = c * std::sin(2 * t) - y(0);
        rhs(1) = -c * std::sin(2 * t) - y(1);
    }
    double c;
};

// A contact between the first two bodies.
class Extra : public ChSystem::CustomCollisionCallback {
  public:
    void OnCustomCollision(ChSystem* sys) override {
        ChCollisionInfo info;
        info.modelA = sys->GetBodies()[0]->GetCollisionModel().get();
        info.modelB = sys->GetBodies()[1]->GetCollisionModel().get();
        info.shapeA = nullptr;
        info.shapeB = nullptr;
        info.vN = ChVector3d(0, 0, 1);
        info.vpA = ChVector3d(0, 0, 0);
        info.vpB = ChVector3d(0, 0, 0.01);
        info.distance = 0.01;
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        sys->GetContactContainer()->AddContact(info, material, material);
    }
};

int main() {
    std::cout << std::setprecision(17);
    System sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -10));
    std::vector<std::shared_ptr<ChLinkBase>> links;
    int event = 0;
    auto count = [](const std::string& text, const std::string& word) {
        int n = 0;
        for (auto at = text.find(word); at != std::string::npos; at = text.find(word, at + 1))
            n++;
        return n;
    };
    auto emit = [&] {
        bool updated = sys.IsUpdated();
        std::cout << event++ << ',' << sys.GetChTime() << ',' << sys.GetBodies().size();
        // The counts are those of the last Setup, which ComputeCollisions does not repeat.
        sys.Setup();
        std::cout << ',' << sys.GetNumBodies() << ',' << sys.GetNumShaftsTotal() << ',' << sys.GetNumLinks() << ',' << sys.GetNumLinksActive() << ',' << sys.GetNumOtherPhysicsItems() << ',' << sys.GetNumOtherPhysicsItemsActive() << ',' << updated
                  << ',' << sys.ComputeCollisions() << ',' << sys.ends;
        auto place = [&](std::shared_ptr<ChPhysicsItem> item) {
            if (!item)
                return -1;
            auto find = [&](const auto& list, int kind) {
                for (size_t i = 0; i < list.size(); i++)
                    if (std::static_pointer_cast<ChPhysicsItem>(list[i]) == item)
                        return 100 * kind + (int)i;
                return -1;
            };
            return std::max({find(sys.GetBodies(), 0), find(sys.GetShafts(), 1), find(sys.GetLinks(), 2), find(sys.GetOtherPhysicsItems(), 3)});
        };
        for (std::string name : {"a", "b", "c", "d", "e", "f", "g"})
            std::cout << ',' << place(sys.Search(name)) << ',' << place(sys.SearchLink(name)) << ',' << place(sys.SearchOtherPhysicsItem(name));
        for (size_t i = 0; i < 4; i++) {
            auto list = sys.GetLinks();
            std::cout << ',' << (i < list.size() ? std::find(links.begin(), links.end(), list[i]) - links.begin() : -1);
        }
        std::ostringstream text;
        sys.ShowHierarchy(text, 1);
        for (std::string word : {"    BODY: ", "      MARKER: ", "      FORCE: ", "    SHAFT: ", "    LINK: ", "    PHYSICS ITEM: "})
            std::cout << ',' << count(text.str(), word);
        double y[2] = {0, 0};
        if (!sys.GetOtherPhysicsItems().empty()) {
            auto ode = std::dynamic_pointer_cast<Ode>(sys.GetOtherPhysicsItems().back());
            y[0] = ode->GetStates()(0);
            y[1] = ode->GetStates()(1);
        }
        std::cout << ',' << y[0] << ',' << y[1] << ',' << (sys.GetBodies().size() > 1 ? sys.GetBodies()[1]->GetPos().z() : 0) << '\n';
    };
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    auto ball = [&](double z, const char* name) {
        auto body = chrono_types::make_shared<ChBodyEasySphere>(0.5, 1000, false, true, material);
        body->SetPos(ChVector3d(0, 0, z));
        body->SetName(name);
        return body;
    };
    auto step = [&](int n) {
        for (int i = 0; i < n; i++)
            sys.DoStepDynamics(1. / 1024);
    };
    emit();
    auto ground = ball(0, "a");
    ground->SetFixed(true);
    auto body = ball(3, "b");
    // The first row initialized the collision system, which takes later items through BindItem.
    sys.Add(ground);
    sys.GetCollisionSystem()->BindItem(ground);
    sys.AddBatch(body);
    emit();
    auto shaft = chrono_types::make_shared<ChShaft>();
    shaft->SetInertia(1);
    shaft->SetName("c");
    sys.AddBatch(shaft);
    sys.FlushBatch();
    sys.GetCollisionSystem()->BindItem(body);
    emit();
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(ground, body, true, ChVector3d(0, 0, 0), ChVector3d(0, 0, 0));
    spring->SetSpringCoefficient(50);
    spring->SetName("d");
    auto slide = chrono_types::make_shared<ChLinkLockPrismatic>();
    slide->Initialize(body, ground, ChFramed(ChVector3d(0, 0, 0)));
    slide->SetName("e");
    auto twist = chrono_types::make_shared<ChLinkRSDA>();
    twist->Initialize(ground, body, ChFramed(ChVector3d(0, 0, 0)));
    twist->SetSpringCoefficient(1);
    twist->SetName("e");
    for (std::shared_ptr<ChLinkBase> link : {std::static_pointer_cast<ChLinkBase>(spring), std::static_pointer_cast<ChLinkBase>(slide), std::static_pointer_cast<ChLinkBase>(twist)}) {
        links.push_back(link);
        sys.Add(link);
    }
    emit();
    step(1);
    emit();
    // The same name as a body: Search finds the body first.
    auto first = chrono_types::make_shared<Ode>(0.5);
    first->SetName("b");
    first->Initialize();
    auto second = chrono_types::make_shared<Ode>(0.25);
    second->SetName("f");
    second->Initialize();
    sys.Add(first);
    emit();
    // The next step adds it.
    sys.AddBatch(second);
    body->AddMarker(chrono_types::make_shared<ChMarker>());
    body->AddForce(chrono_types::make_shared<ChForce>());
    step(16);
    emit();
    sys.ForceUpdate();
    emit();
    auto extra = chrono_types::make_shared<Extra>();
    sys.RegisterCustomCollisionCallback(extra);
    step(1);
    emit();
    sys.UnregisterCustomCollisionCallback(extra);
    step(1);
    emit();
    sys.Remove(first);
    emit();
    step(8);
    emit();
    sys.Remove(slide);
    emit();
    body->SetPos(ChVector3d(0, 0, 0.96875));
    emit();
    sys.Update(2.5, UpdateFlags::UPDATE_ALL);
    emit();
    sys.RemoveAllOtherPhysicsItems();
    sys.Remove(shaft);
    emit();
    sys.RemoveAllLinks();
    sys.Remove(body);
    emit();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/system-items.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/system-items"
"$out/system-items" > "$out/system-items.csv"
