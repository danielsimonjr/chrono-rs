#!/usr/bin/env bash
# Usage: bash particle-factory.sh BUILD OUT (shared Chrono_core)
# The creators, samplers, emitter and processors of chrono::particlefactory.
# The stock random distributions seed themselves from std::random_device, so
# the classes get a ChDistribution that draws from ChRandom instead. Rows:
#   1: creator case, sample, position, quaternion, mass, inertia (xx yy zz xy xz yz),
#      collision shapes, visual shapes, callbacks so far, shape numbers
#      (radius | lengths | radius height | hull vertices | radius and sphere centres);
#   2: family case, sample, leaf family, mass, mode, percentuals;
#   3: position, velocity or alignment case, sample, components;
#   4: emitter case, step, -1, births, mode, total count, total mass, reservoirs, or
#      emitter case, step, birth, mass, position, quaternion, velocity, angular velocity;
#   5: processor case, step, processed, remaining, count, mass, u, v, then the mass matrix;
#   6: section, case, the ChRandom draw that follows the case.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/particle-factory.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChSphere.h"
#include "chrono/geometry/ChTriangle.h"
#include "chrono/particlefactory/ChParticleEmitter.h"
#include "chrono/particlefactory/ChParticleRemover.h"
#include "chrono/physics/ChSystemNSC.h"
#include <functional>
#include <iomanip>
#include <iostream>

using namespace chrono;
using namespace chrono::particlefactory;
using Creator = std::shared_ptr<ChRandomShapeCreator>;

struct Draw : ChDistribution {
    double a, b;
    Draw(double a, double b) : a(a), b(b) {}
    double GetRandom() override { return ChRandom::Get() * (b - a) + a; }
};
static std::shared_ptr<ChDistribution> law(double a, double b) { return std::make_shared<Draw>(a, b); }

struct Hook : ChRandomShapeCreator::AddBodyCallback {
    std::function<void(std::shared_ptr<ChBody>, ChCoordsysd, ChRandomShapeCreator&)> f;
    void OnAddBody(std::shared_ptr<ChBody> b, ChCoordsysd c, ChRandomShapeCreator& k) override { f(b, c, k); }
};
template <class F>
static std::shared_ptr<Hook> hook(F f) {
    auto h = std::make_shared<Hook>();
    h->f = f;
    return h;
}

static void put(double v) { std::cout << ',' << v; }
static void put(const ChVector3d& v) { put(v.x()), put(v.y()), put(v.z()); }
static void put(const ChQuaterniond& q) { put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3()); }
static void next(int section, int c) {
    std::cout << "6," << section << ',' << c;
    put(ChRandom::Get());
    std::cout << '\n';
}

static void shape(const std::shared_ptr<ChBody>& b) {
    if (auto h = std::dynamic_pointer_cast<ChBodyEasyConvexHull>(b)) {
        for (auto& v : h->GetMesh()->GetCoordsVertices())
            put(v);
        return;
    }
    auto model = b->GetVisualModel();
    if (!model)
        return;
    bool first = true;
    bool cluster = std::dynamic_pointer_cast<ChBodyEasyClusterOfSpheres>(b) != nullptr;
    for (auto& s : model->GetShapeInstances()) {
        if (auto p = std::dynamic_pointer_cast<ChVisualShapeSphere>(s.shape)) {
            if (first)
                put(p->GetRadius());
            if (cluster)
                put(s.frame.GetPos());
        } else if (auto p = std::dynamic_pointer_cast<ChVisualShapeBox>(s.shape))
            put(p->GetLengths());
        else if (auto p = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape))
            put(p->GetRadius()), put(p->GetHeight());
        first = false;
    }
}

static void creators() {
    std::vector<Creator> all;
    all.push_back(std::make_shared<ChRandomShapeCreatorSpheres>());
    auto spheres = std::make_shared<ChRandomShapeCreatorSpheres>();
    spheres->SetDiameterDistribution(law(0.1, 0.4));
    spheres->SetDensityDistribution(law(500, 1500));
    all.push_back(spheres);
    all.push_back(std::make_shared<ChRandomShapeCreatorBoxes>());
    auto boxes = std::make_shared<ChRandomShapeCreatorBoxes>();
    boxes->SetXsizeDistribution(law(-0.5, 0.5));
    boxes->SetSizeRatioYZDistribution(law(0.3, 0.9));
    boxes->SetSizeRatioZDistribution(law(0.2, 1.1));
    boxes->SetDensityDistribution(law(-900, 900));
    all.push_back(boxes);
    all.push_back(std::make_shared<ChRandomShapeCreatorCylinders>());
    auto cylinders = std::make_shared<ChRandomShapeCreatorCylinders>();
    cylinders->SetDiameterDistribution(law(0.1, 0.3));
    cylinders->SetLengthFactorDistribution(law(0.5, 4));
    cylinders->SetDensityDistribution(law(700, 800));
    all.push_back(cylinders);
    all.push_back(std::make_shared<ChRandomShapeCreatorConvexHulls>());
    auto hulls = std::make_shared<ChRandomShapeCreatorConvexHulls>();
    hulls->SetNpoints(14);
    hulls->SetChordDistribution(law(0.5, 2));
    hulls->SetSizeRatioYZDistribution(law(0.5, 1));
    hulls->SetSizeRatioZDistribution(law(0.4, 1));
    hulls->SetDensityDistribution(law(100, 300));
    all.push_back(hulls);
    all.push_back(std::make_shared<ChRandomShapeCreatorShavings>());
    auto shavings = std::make_shared<ChRandomShapeCreatorShavings>();
    shavings->SetSpheresSpacingFactor(0.35);
    shavings->SetDiameterDistribution(law(0.1, 0.2));
    shavings->SetLengthRatioDistribution(law(2, 6));
    shavings->SetTwistDistributionU(law(-3, 3));
    shavings->SetTwistDistributionV(law(-5, 5));
    shavings->SetDensityDistribution(law(1000, 2000));
    all.push_back(shavings);
    auto ball = std::make_shared<ChRandomShapeCreatorShavings>();
    ball->SetLengthRatioDistribution(law(-1, 1));
    all.push_back(ball);
    auto bare = std::make_shared<ChRandomShapeCreatorSpheres>();
    bare->SetAddCollisionShape(false);
    bare->SetAddVisualizationAsset(false);
    all.push_back(bare);
    auto solid = std::make_shared<ChRandomShapeCreatorBoxes>();
    solid->SetAddCollisionShape(false);
    all.push_back(solid);
    int calls = 0;
    // The hook sees the placed body, its pose and its creator, and edits the body.
    spheres->RegisterAddBodyCallback(hook([&](std::shared_ptr<ChBody> b, ChCoordsysd c, ChRandomShapeCreator& k) {
        ++calls;
        if (&k == spheres.get())
            b->SetMass(b->GetMass() + c.pos.x());
    }));
    ChCoordsysd pose(ChVector3d(1, -2, 0.5), ChQuaterniond(0.8, 0, 0.6, 0));
    for (size_t k = 0; k < all.size(); k++) {
        ChRandom::SetSeed(100 + k);
        for (int i = 0; i < 4; i++) {
            auto b = all[k]->RandomGenerateAndCallbacks(pose);
            std::cout << "1," << k << ',' << i;
            put(b->GetPos()), put(b->GetRot()), put(b->GetMass()), put(b->GetInertiaXX()), put(b->GetInertiaXY());
            put(b->GetCollisionModel() ? b->GetCollisionModel()->GetNumShapes() : 0);
            put(b->GetVisualModel() ? b->GetVisualModel()->GetNumShapes() : 0);
            put(calls);
            shape(b);
            std::cout << '\n';
        }
        next(1, (int)k);
    }
}

static void families() {
    int leaf = -1;
    auto tag = [&](Creator c, int id) {
        c->RegisterAddBodyCallback(hook([&leaf, id](std::shared_ptr<ChBody>, ChCoordsysd, ChRandomShapeCreator&) { leaf = id; }));
        return c;
    };
    auto a = std::make_shared<ChRandomShapeCreatorSpheres>();
    a->SetDiameterDistribution(law(0.1, 0.3));
    tag(a, 0);
    auto b = std::make_shared<ChRandomShapeCreatorBoxes>();
    b->SetXsizeDistribution(law(0.1, 0.2));
    tag(b, 1);
    auto c = std::make_shared<ChRandomShapeCreatorCylinders>();
    c->SetDiameterDistribution(law(0.05, 0.1));
    tag(c, 2);
    auto d = tag(std::make_shared<ChRandomShapeCreatorShavings>(), 3);
    auto inner = std::make_shared<ChRandomShapeCreatorFromFamilies>();
    inner->AddFamily(c, 0.25);
    inner->AddFamily(d, 0.75);
    inner->Setup();
    auto mix = std::make_shared<ChRandomShapeCreatorFromFamilies>();
    auto run = [&](int k, int n) {
        for (int i = 0; i < n; i++) {
            auto body = mix->RandomGenerateAndCallbacks(ChCoordsysd());
            std::cout << "2," << k << ',' << i << ',' << leaf;
            put(body->GetMass()), put(mix->GetProbabilityMode());
            for (double p : mix->GetObtainedPercentuals())
                put(p);
            std::cout << '\n';
        }
        next(2, k);
    };
    ChRandom::SetSeed(7);
    mix->AddFamily(a, 3);
    mix->AddFamily(b, 1);
    mix->AddFamily(inner, 2);
    mix->Setup();
    run(0, 24);
    mix->SetProbabilityMode(ChRandomShapeCreatorFromFamilies::MASS_PROBABILITY);
    run(1, 24);
    mix->Reset();
    mix->AddFamily(inner, 0.5);
    mix->AddFamily(a, 0.5);
    run(2, 12);
    // A second Setup divides the normalized shares by the first sum again, so every
    // share is 1/4 of the right one and the draw always takes the starting family.
    mix->Reset();
    mix->SetProbabilityMode(ChRandomShapeCreatorFromFamilies::PARTICLE_PROBABILITY);
    mix->AddFamily(a, 1);
    mix->AddFamily(b, 3);
    mix->Setup();
    mix->Setup();
    run(3, 12);
}

struct Patch : ChSurface {
    Patch* Clone() const override { return new Patch(*this); }
    ChVector3d Evaluate(double u, double v) const override { return ChVector3d(2 * u, 3 * v, u * v); }
};

static void samplers() {
    std::vector<std::function<void()>> f;
    ChRandomParticlePosition origin;
    ChRandomParticlePositionRectangleOutlet rectangle, outlet;
    outlet.Outlet() = ChCoordsysd(ChVector3d(1, 2, 3), ChQuaterniond(0.8, 0, 0.6, 0));
    outlet.OutletWidth() = 0.5;
    outlet.OutletHeight() = 2;
    ChRandomParticlePositionOnGeometry geo, box, line, surface, volume, other;
    ChFramed frame(ChVector3d(5, 6, 7), ChQuaterniond(0.6, 0.8, 0, 0));
    box.SetGeometry(std::make_shared<ChBox>(1, 2, 4), frame);
    line.SetGeometry(std::make_shared<ChLineSegment>(ChVector3d(1, 0, 0), ChVector3d(3, 5, -1)), frame);
    surface.SetGeometry(std::make_shared<Patch>(), frame);
    volume.SetGeometry(std::make_shared<ChSphere>(0.5), frame);
    other.SetGeometry(std::make_shared<ChTriangle>(ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0)), frame);
    for (ChRandomParticlePosition* p :
         std::initializer_list<ChRandomParticlePosition*>{&origin, &rectangle, &outlet, &geo, &box, &line, &surface, &volume, &other})
        f.push_back([p] { put(p->RandomPosition()); });
    ChRandomParticleVelocity still;
    ChRandomParticleVelocityConstantDirection constant, along, zero;
    along.SetDirection(ChVector3d(1, -2, 2));
    along.SetModulusDistribution(law(1, 3));
    zero.SetDirection(ChVector3d(0, 0, 0));
    zero.SetModulusDistribution(-2.5);
    ChRandomParticleVelocityAnyDirection any, scattered, fixed;
    scattered.SetModulusDistribution(law(1, 3));
    fixed.SetModulusDistribution(4.);
    for (ChRandomParticleVelocity* v :
         std::initializer_list<ChRandomParticleVelocity*>{&still, &constant, &along, &zero, &any, &scattered, &fixed})
        f.push_back([v] { put(v->RandomVelocity()); });
    ChRandomParticleAlignment unit;
    ChRandomParticleAlignmentUniform uniform;
    for (ChRandomParticleAlignment* q : std::initializer_list<ChRandomParticleAlignment*>{&unit, &uniform})
        f.push_back([q] { put(q->RandomAlignment()); });
    for (size_t k = 0; k < f.size(); k++) {
        ChRandom::SetSeed(300 + k);
        for (int i = 0; i < 4; i++) {
            std::cout << "3," << k << ',' << i;
            f[k]();
            std::cout << '\n';
        }
        next(3, (int)k);
    }
}

static void emitters() {
    for (int k = 0; k < 5; k++) {
        ChSystemNSC sys;
        ChParticleEmitter e;
        ChFrameMoving<> pre;
        ChRandom::SetSeed(400 + k);
        if (k > 0) {
            auto spheres = std::make_shared<ChRandomShapeCreatorSpheres>();
            spheres->SetDiameterDistribution(law(0.05, 0.1));
            e.SetParticleCreator(spheres);
            auto v = std::make_shared<ChRandomParticleVelocityConstantDirection>();
            v->SetDirection(ChVector3d(0, 0, -1));
            v->SetModulusDistribution(law(1, 2));
            e.SetParticleVelocity(v);
            auto w = std::make_shared<ChRandomParticleVelocityAnyDirection>();
            w->SetModulusDistribution(law(0, 5));
            e.SetParticleAngularVelocity(w);
            auto box = std::make_shared<ChRandomParticlePositionOnGeometry>();
            box->SetGeometry(std::make_shared<ChBox>(1, 2, 4), ChFramed());
            e.SetParticlePositioner(box);
            e.ParticlesPerSecond() = 250;
        }
        if (k > 1) {
            pre = ChFrameMoving<>(ChVector3d(1, 2, 3), ChQuaterniond(0.8, 0, 0.6, 0));
            pre.SetPosDt(ChVector3d(3, -1, 0.5));
            pre.SetAngVelParent(ChVector3d(0.5, 1, -2));
        }
        if (k == 2) {
            e.SetFlowControlMode(ChParticleEmitter::FLOW_MASSPERSECOND);
            e.MassPerSecond() = 40;
        }
        if (k == 3) {
            e.SetInheritSpeed(false);
            e.SetUseParticleReservoir(true);
            e.ParticleReservoirAmount() = 5;
        }
        if (k == 4) {
            e.SetJitterDeclustering(false);
            e.SetUseMassReservoir(true);
            e.MassReservoirAmount() = 0.9;
        }
        std::vector<std::shared_ptr<ChBody>> born;
        e.RegisterAddBodyCallback(hook([&](std::shared_ptr<ChBody> b, ChCoordsysd, ChRandomShapeCreator&) {
            b->SetMass(2 * b->GetMass());
            born.push_back(b);
        }));
        for (int step = 0; step < 4; step++) {
            if (k == 1 && step == 2) {
                e.SetFlowControlMode(ChParticleEmitter::FLOW_MASSPERSECOND);
                e.MassPerSecond() = 75;
            }
            born.clear();
            e.EmitParticles(sys, 0.01, pre);
            std::cout << "4," << k << ',' << step << ",-1," << born.size();
            put(e.GetFlowControlMode()), put(e.GetTotCreatedParticles()), put(e.GetTotCreatedMass());
            put(e.ParticleReservoirAmount()), put(e.MassReservoirAmount());
            std::cout << '\n';
            for (size_t i = 0; i < born.size(); i++) {
                auto& b = born[i];
                std::cout << "4," << k << ',' << step << ',' << i;
                put(b->GetMass()), put(b->GetPos()), put(b->GetRot()), put(b->GetPosDt()), put(b->GetAngVelParent());
                std::cout << '\n';
            }
        }
        next(4, k);
    }
}

static void processors() {
    // Five bodies on straight paths; case 0 no-op, 1 count, 2 mass count, 3 distribution in a
    // rectangle, 4 removal in a rectangle, 5 the box remover, 6 the same outside of the box,
    // 7 the default rectangle with slower bodies, one of which crosses inside its margin of 0.1.
    const ChVector3d start[] = {{0.3, 0.4, 0.55}, {-0.6, 0.9, 0.35}, {0.2, -0.7, 0.9}, {1.2, 0, 0.3}, {0.9, -0.95, 0.15}};
    const ChVector3d speed[] = {{0.1, -0.2, -0.3}, {0.2, 0.1, -0.25}, {-0.3, 0.2, -0.2}, {-0.4, 0, -0.35}, {0, 0.02, -0.1}};
    for (int k = 0; k < 8; k++) {
        ChSystemNSC sys;
        std::vector<std::shared_ptr<ChBody>> bodies;
        ChFramed frame(ChVector3d(0.5, 0, 0.1), ChQuaterniond(0.96, 0.28, 0, 0));
        for (int i = 0; i < 5; i++) {
            auto b = std::make_shared<ChBody>();
            b->SetMass(1.5 + i);
            sys.AddBody(b);
            bodies.push_back(b);
        }
        ChParticleProcessor plain;
        ChParticleRemoverBox remover;
        auto gate = k == 7 ? std::make_shared<ChParticleEventFlowInRectangle>()
                           : std::make_shared<ChParticleEventFlowInRectangle>(2, 2.5);
        if (k != 7) {
            gate->margin = 0.45;
            gate->rectangle_csys = frame.GetCoordsys();
        }
        gate->last_intersectionUV = VNULL;
        auto count = std::make_shared<ChParticleProcessEventCount>();
        auto mass = std::make_shared<ChParticleProcessEventMassCount>();
        auto spread = std::make_shared<ChParticleProcessEventMassDistribution>(2, 3);
        ChParticleProcessor* p = k == 5 || k == 6 ? &remover : &plain;
        if ((k >= 1 && k <= 4) || k == 7)
            plain.SetEventTrigger(gate);
        if (k == 1 || k == 7)
            plain.SetParticleEventProcessor(count);
        if (k == 2)
            plain.SetParticleEventProcessor(mass);
        if (k == 3)
            plain.SetParticleEventProcessor(spread);
        if (k == 4)
            plain.SetParticleEventProcessor(std::make_shared<ChParticleProcessEventRemove>());
        remover.SetBox(ChVector3d(1.5, 2, 9), frame);
        remover.GetBox().hlen.z() = 0.25;
        remover.SetRemoveOutside(k == 6);
        for (int step = 0; step < 6; step++) {
            for (int i = 0; i < 5; i++)
                bodies[i]->SetPos(k == 7 ? start[i] - ChVector3d(0, 0, 0.2) + speed[i] * (0.3 * step)
                                         : start[i] + speed[i] * (double)step);
            int n = p->ProcessParticles(sys);
            std::cout << "5," << k << ',' << step << ',' << n;
            put(sys.GetBodies().size()), put(count->counter), put(mass->counted_mass);
            put(gate->last_intersectionUV.x()), put(gate->last_intersectionUV.y());
            for (int r = 0; r < 2; r++)
                for (int c = 0; c < 3; c++)
                    put(spread->mmass(r, c));
            std::cout << '\n';
        }
    }
}

// SetupPostProcess checks all three coordinates with the margin at the first scan.
// The second scan checks the current position with its own margin.
bool changing_margin() {
    ChSystemNSC sys;
    auto body = std::make_shared<ChBody>();
    sys.AddBody(body);
    for (auto start : {ChVector3d(0.6, 0, 0.05), ChVector3d(0, -0.6, 0.05), ChVector3d(0, 0, 0.1)}) {
        for (double first : {0.1, 1.0}) {
            ChParticleEventFlowInRectangle gate;
            gate.margin = first;
            body->SetPos(start);
            gate.SetupPostProcess(sys);
            gate.margin = first == 0.1 ? 1.0 : 0.1;
            body->SetPos(ChVector3d(0, 0, -0.05));
            if (gate.TriggerEvent(body, sys) != (first == 1.0))
                return false;
        }
    }
    return true;
}

int main() {
    if (!changing_margin())
        return 1;
    std::cout << std::setprecision(17);
    creators();
    families();
    samplers();
    emitters();
    processors();
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
