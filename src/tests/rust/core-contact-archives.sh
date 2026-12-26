#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-contact-archives.sh BUILD OUT (shared Chrono_core)
# ChArchiveOutJSON documents of the contact materials, their data and composites, the contactable, the two contact
# containers, the load container, the feeder and the indexed items. Each line of core-contact-archives.txt is a name, a
# tab and the text without tabs and line breaks. A row NAME-reread is the text that a fresh object writes after ArchiveIn
# of row NAME.
#   nsc, smc         materials with every coefficient set to its own value; nsc-default, smc-default: as constructed.
#   data             ChContactMaterialData with eight distinct values.
#   composite-nsc    of nsc and the same surface with other friction and cohesion; composite-smc: of smc and smc-default, which writes the class version alone.
#   strategy         ChContactMaterialCompositionStrategy.
#   contactable      ChContactable::ArchiveOut of a body.
#   container-nsc    after a step with a contact, minimum bounce speed 0.375 m/s, name "contacts", tag 7.
#   container-smc    as constructed.
#   loads            ChLoadContainer with a load: the function is empty (ChLoadContainer.cpp:100-102).
#   feeder           name "shaker", tag -3, vibration frame at (0.5, -0.25, 0.125) m turned 0.3 rad about Z,
#                    v (1, 2, 3) m/s, w (-4, 5, -6) rad/s.
#   nodes, particles ChIndexedNodes::ArchiveOut and ChIndexedParticles::ArchiveOut of items without own data.
#   item, proximity  ChPhysicsItem() as constructed, and ChProximityContainer::ArchiveOut with name "near" and tag 5.
# SI units. ChTime is 0.125 s where a step ran.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
cat > "$tmp/archives.cpp" <<'CPP'
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChFeeder.h"
#include "chrono/physics/ChIndexedNodes.h"
#include "chrono/physics/ChIndexedParticles.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChProximityContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/serialization/ChArchiveJSON.h"

using namespace chrono;

template <class T>
std::string write(T& value) {
    std::stringstream s;
    {
        ChArchiveOutJSON archive(s);
        archive << CHNVP(value, "value");
    }
    std::string text;
    for (char c : s.str())
        if (c != '\t' && c != '\n' && c != '\r')
            text += c;
    return text;
}

template <class T, class U>
void row(const std::string& name, T& value, U& fresh) {
    std::string text = write(value);
    std::cout << name << '\t' << text << '\n';
    std::stringstream s(text);
    ChArchiveInJSON archive(s);
    archive >> CHNVP(fresh, "value");
    std::cout << name << "-reread\t" << write(fresh) << '\n';
}

// ChContactable has no data beside its class version.
struct Contactable {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    void ArchiveOut(ChArchiveOut& archive) { body->ChContactable::ArchiveOut(archive); }
    void ArchiveIn(ChArchiveIn& archive) { body->ChContactable::ArchiveIn(archive); }
};

struct Nodes : ChIndexedNodes {
    unsigned int GetNumNodes() const override { return 0; }
    std::shared_ptr<ChNodeBase> GetNode(unsigned int) const override { return nullptr; }
};

struct Particles : ChIndexedParticles {
    size_t GetNumParticles() const override { return 0; }
    ChParticleBase& Particle(unsigned int) override { throw 0; }
    const ChParticleBase& Particle(unsigned int) const override { throw 0; }
    void ResizeNparticles(int) override {}
    void AddParticle(ChCoordsys<double>) override {}
};

struct Proximities : ChProximityContainer {
    int GetNproximities() const override { return 0; }
    void RemoveAllProximities() override {}
    void BeginAddProximities() override {}
    void AddProximity(ChCollisionModel*, ChCollisionModel*) override {}
    void EndAddProximities() override {}
    void ReportAllProximities(ReportProximityCallback*) override {}
};

int main() {
    ChContactMaterialNSC nsc, nsc0, nsc_in, nsc0_in;
    nsc.SetStaticFriction(0.875f);
    nsc.SetSlidingFriction(0.75f);
    nsc.SetRollingFriction(0.0625f);
    nsc.SetSpinningFriction(0.03125f);
    nsc.SetRestitution(0.25f);
    nsc.SetCohesion(1.5f);
    nsc.SetDampingF(0.1f);
    nsc.SetCompliance(1e-5f);
    nsc.SetComplianceT(2e-5f);
    nsc.SetComplianceRolling(3e-5f);
    nsc.SetComplianceSpinning(4e-5f);
    row("nsc", nsc, nsc_in);
    row("nsc-default", nsc0, nsc0_in);

    ChContactMaterialSMC smc, smc0, smc_in, smc0_in;
    smc.SetStaticFriction(0.8125f);
    smc.SetSlidingFriction(0.6875f);
    smc.SetRollingFriction(0.09375f);
    smc.SetSpinningFriction(0.046875f);
    smc.SetRestitution(0.3f);
    smc.SetYoungModulus(3e6f);
    smc.SetPoissonRatio(0.35f);
    smc.SetAdhesion(5.f);
    smc.SetAdhesionMultDMT(6.f);
    smc.SetAdhesionSPerko(7.f);
    smc.SetKn(1.1e5f);
    smc.SetKt(1.2e5f);
    smc.SetGn(41.f);
    smc.SetGt(21.f);
    row("smc", smc, smc_in);
    row("smc-default", smc0, smc0_in);

    ChContactMaterialData data, data_in;
    data.mu = 0.35f;
    data.cr = 0.15f;
    data.Y = 3.5e8f;
    data.nu = 0.28f;
    data.kn = 1e5f;
    data.gn = 50.f;
    data.kt = 3e5f;
    data.gt = 25.f;
    row("data", data, data_in);

    ChContactMaterialCompositionStrategy strategy, strategy_in;
    auto other = std::make_shared<ChContactMaterialNSC>(nsc);
    other->SetStaticFriction(0.9375f);
    other->SetRollingFriction(0.125f);
    other->SetCohesion(2.5f);
    ChContactMaterialCompositeNSC c_nsc(&strategy, std::make_shared<ChContactMaterialNSC>(nsc), other);
    ChContactMaterialCompositeNSC c_nsc_in;
    row("composite-nsc", c_nsc, c_nsc_in);
    ChContactMaterialCompositeSMC c_smc(&strategy, std::make_shared<ChContactMaterialSMC>(smc),
                                        std::make_shared<ChContactMaterialSMC>(smc0));
    ChContactMaterialCompositeSMC c_smc_in;
    row("composite-smc", c_smc, c_smc_in);
    row("strategy", strategy, strategy_in);

    Contactable contactable, contactable_in;
    row("contactable", contactable, contactable_in);

    ChSystemNSC sys, sys_in;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetMinBounceSpeed(0.375);
    sys_in.SetMinBounceSpeed(0.15);
    for (double x : {0., 0.9}) {
        auto ball = chrono_types::make_shared<ChBody>();
        ball->SetPos(ChVector3d(x, 0, 0));
        ball->AddCollisionShape(
            chrono_types::make_shared<ChCollisionShapeSphere>(chrono_types::make_shared<ChContactMaterialNSC>(), 0.5));
        ball->EnableCollision(true);
        sys.Add(ball);
    }
    auto container = std::static_pointer_cast<ChContactContainerNSC>(sys.GetContactContainer());
    container->SetName("contacts");
    container->SetTag(7);
    sys.DoStepDynamics(0.125);
    if (container->GetNumContacts() != 1)
        return 1;
    row("container-nsc", *container, *std::static_pointer_cast<ChContactContainerNSC>(sys_in.GetContactContainer()));

    ChContactContainerSMC k_smc, k_smc_in;
    row("container-smc", k_smc, k_smc_in);

    ChLoadContainer loads, loads_in;
    loads.Add(chrono_types::make_shared<ChLoadBodyForce>(chrono_types::make_shared<ChBody>(), ChVector3d(1, 2, 3),
                                                         false, ChVector3d(0, 0, 0)));
    row("loads", loads, loads_in);

    ChFeeder feeder, feeder_in;
    feeder.SetName("shaker");
    feeder.SetTag(-3);
    feeder.SetFeederObject(chrono_types::make_shared<ChBody>());
    feeder.SetFeederVibration(ChFramed(ChVector3d(0.5, -0.25, 0.125), QuatFromAngleZ(0.3)), 1, 2, 3, -4, 5, -6);
    row("feeder", feeder, feeder_in);

    Nodes nodes, nodes_in;
    nodes.SetName("mesh");
    nodes.SetTag(11);
    row("nodes", nodes, nodes_in);
    Particles particles, particles_in;
    row("particles", particles, particles_in);
    ChPhysicsItem item, item_in;
    row("item", item, item_in);
    Proximities proximities, proximities_in;
    proximities.SetName("near");
    proximities.SetTag(5);
    row("proximity", proximities, proximities_in);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/archives.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/archives"
"$tmp/archives" > "$out/core-contact-archives.txt"
