#!/usr/bin/env bash
# Reproduce the per-shape contact coefficients in models_wrapper_shapes.rs and .mjs.
# Use a shared Chrono_core build, passing its build directory as $1.
# HMMWV.cpp:120-139 copies the collision lists and materials to the chassis.
# Exercise the underlying ChBodyGeometry installation without tire or suspension contacts.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
build=$(cd "$1" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/probe.cpp" <<'CPP'
#include <iostream>
#include <map>
#include <stdexcept>
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChBodyGeometry.h"
using namespace chrono;

struct Capture : ChContactContainer::AddContactCallback {
    std::map<int, std::array<float, 3>> records;
    void OnAddContact(const ChCollisionInfo& c, ChContactMaterialComposite* const material) override {
        int side = c.vpA.x() < 0 ? -1 : 1;
        if (auto* m = dynamic_cast<ChContactMaterialCompositeNSC*>(material))
            records[side] = {m->static_friction, m->restitution, 0};
        if (auto* m = dynamic_cast<ChContactMaterialCompositeSMC*>(material))
            records[side] = {m->mu_eff, m->cr_eff, m->kn};
    }
};

void probe(ChSystem& sys) {
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    const auto method = sys.GetContactMethod();
    utils::ChBodyGeometry geometry;
    geometry.materials.resize(2);
    geometry.materials[0].mu = 0.125f;
    geometry.materials[0].cr = 0.25f;
    geometry.materials[0].kn = 40000;
    geometry.materials[1].mu = 0.5f;
    geometry.materials[1].cr = 0.125f;
    geometry.materials[1].kn = 80000;
    geometry.coll_spheres.emplace_back(ChVector3d(-1, 0, 0), 0.4, 1);
    geometry.coll_spheres.emplace_back(ChVector3d(1, 0, 0), 0.4, 0);
    auto chassis = chrono_types::make_shared<ChBody>();
    geometry.CreateCollisionShapes(chassis, 1, method);
    sys.AddBody(chassis);
    for (int side : {1, -1}) {
        utils::ChBodyGeometry surface;
        surface.materials.resize(1);
        surface.materials[0].mu = 0.6f;
        surface.materials[0].cr = 0.4f;
        surface.materials[0].kn = 200000;
        surface.coll_spheres.emplace_back(VNULL, 0.2, 0);
        auto body = chrono_types::make_shared<ChBody>();
        body->SetFixed(true);
        body->SetPos(ChVector3d(side, 0, -0.59));
        surface.CreateCollisionShapes(body, 0, method);
        sys.AddBody(body);
    }
    auto capture = chrono_types::make_shared<Capture>();
    sys.GetContactContainer()->RegisterAddContactCallback(capture);
    if (!sys.DoStepDynamics(1e-4) || capture->records.size() != 2)
        throw std::runtime_error("expected two contacts");
    for (const auto& [side, row] : capture->records)
        std::cout << (method == ChContactMethod::NSC ? "nsc" : "smc") << "," << side << "," << row[0] << "," << row[1] << "," << row[2] << "\n";
}

int main() {
    ChSystemNSC nsc;
    ChSystemSMC smc;
    probe(nsc);
    probe(smc);
}
CPP
"${CXX:-c++}" -std=c++17 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "${EIGEN3_INCLUDE_DIR:-/usr/include/eigen3}" \
    "$tmp/probe.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe"
