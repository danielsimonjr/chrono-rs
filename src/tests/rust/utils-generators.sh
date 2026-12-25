#!/usr/bin/env bash
# Usage: bash utils-generators.sh BUILD OUT
# Writes OUT/utils-generators.csv from the real chrono/utils/ChUtilsGenerators.h, 17 digits, no header.
# The members of ChGenerator are private: the reference is compiled without access control.
#   0,case,method,compiled,start tag   a generator; method 0 NSC, 1 SMC; compiled is 1 where the result differs from the
#                          documented one (a grid with different spacings, points that the callback refuses)
#   1,case,ingredient,type,ratio   AddMixtureIngredient, types in the order of MixtureType
#   2,case,ingredient,setting,values...   a call on the ingredient, in order:
#       1 SetDefaultMaterial (static and sliding friction, restitution, then cohesion for NSC or
#         Young's modulus, Poisson ratio and constant adhesion for SMC), 2 density, 3 size,
#       4 to 8 distribution of friction, cohesion, Young's modulus, Poisson ratio, restitution
#         (mean, standard deviation, min, max), 9 of the density, 10 of the size (mean, standard deviation, min xyz, max xyz)
#   3,case,seed,domain,sampler,sx,sy,sz,filter,pos[3],a,b,c,vel[3]   a CreateObjects call; domain 0 box, 1 sphere,
#       2, 3, 4 cylinder along X, Y, Z; sampler 0 grid, 1 HCP, 2 Poisson disk, 3 the spacings of a grid;
#       filter 1: the callback refuses the points with x above pos.x
#   4,case,engine,separation,bodies,total number,total mass,total volume   after the call
#   5,case,body,tag,type,density,size[3],mass,inertia xx yy zz,pos[3],vel[3],static friction,sliding friction,
#       restitution,cohesion or adhesion,Young's modulus,Poisson ratio,collision shape type,callbacks
#       of the ingredient so far; Young's modulus and Poisson ratio are 0 for NSC
#   6,case,line   a line of the file of writeObjectInfo without the comma at its end, after the first body has moved to (1,2,3)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-generators.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChUtilsGenerators.h"
using namespace chrono;
using namespace chrono::utils;

struct Setting {
    int code;
    std::vector<double> v;
};
struct Ingredient {
    MixtureType type;
    double ratio;
    std::vector<Setting> settings;
};
struct Create {
    unsigned seed;
    int domain, sampler;
    ChVector3d spacing;
    int filter;
    ChVector3d pos, size, vel;
};
struct Case {
    int method, compiled, tag;
    std::vector<Ingredient> mixture;
    std::vector<Create> calls;
};
struct Filter : ChGenerator::CreateObjectsCallback {
    double x = 0;
    void OnCreateObjects(const PointVectorD& points, std::vector<bool>& flags) override {
        for (size_t i = 0; i < points.size(); i++)
            if (points[i].x() > x) flags[i] = false;
    }
};
struct Count : ChMixtureIngredient::AddBodyCallback {
    std::vector<std::pair<ChBody*, int>> seen;
    void OnAddBody(std::shared_ptr<ChBody> body) override { seen.push_back({body.get(), (int)seen.size() + 1}); }
};
int id = 0;
std::string file;

void print(const std::vector<double>& v) {
    for (double x : v) std::cout << ',' << x;
}

void apply(ChMixtureIngredient& m, const Setting& s, int method) {
    auto& v = s.v;
    auto f = [&](int i) { return (float)v[i]; };
    switch (s.code) {
        case 1:
            if (method == 0) {
                auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
                mat->SetStaticFriction(f(0));
                mat->SetSlidingFriction(f(1));
                mat->SetRestitution(f(2));
                mat->SetCohesion(f(3));
                m.SetDefaultMaterial(mat);
            } else {
                auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
                mat->SetStaticFriction(f(0));
                mat->SetSlidingFriction(f(1));
                mat->SetRestitution(f(2));
                mat->SetYoungModulus(f(3));
                mat->SetPoissonRatio(f(4));
                mat->SetAdhesion(f(5));
                m.SetDefaultMaterial(mat);
            }
            break;
        case 2: m.SetDefaultDensity(v[0]); break;
        case 3: m.SetDefaultSize(ChVector3d(v[0], v[1], v[2])); break;
        case 4: m.SetDistributionFriction(f(0), f(1), f(2), f(3)); break;
        case 5: m.SetDistributionCohesion(f(0), f(1), f(2), f(3)); break;
        case 6: m.SetDistributionYoung(f(0), f(1), f(2), f(3)); break;
        case 7: m.SetDistributionPoisson(f(0), f(1), f(2), f(3)); break;
        case 8: m.SetDistributionRestitution(f(0), f(1), f(2), f(3)); break;
        case 9: m.SetDistributionDensity(v[0], v[1], v[2], v[3]); break;
        case 10: m.SetDistributionSize(v[0], v[1], ChVector3d(v[2], v[3], v[4]), ChVector3d(v[5], v[6], v[7])); break;
    }
}

void run(const Case& k) {
    std::unique_ptr<ChSystem> sys;
    if (k.method == 0) sys = std::make_unique<ChSystemNSC>();
    else sys = std::make_unique<ChSystemSMC>();
    ChGenerator gen(sys.get());
    gen.SetStartTag(k.tag);
    std::cout << "0," << id << ',' << k.method << ',' << k.compiled << ',' << k.tag << '\n';
    std::vector<std::shared_ptr<Count>> counts;
    for (size_t i = 0; i < k.mixture.size(); i++) {
        auto& m = k.mixture[i];
        auto ingredient = gen.AddMixtureIngredient(m.type, m.ratio);
        std::cout << "1," << id << ',' << i << ',' << (int)m.type << ',' << m.ratio << '\n';
        for (auto& s : m.settings) {
            apply(*ingredient, s, k.method);
            std::cout << "2," << id << ',' << i << ',' << s.code;
            print(s.v);
            std::cout << '\n';
        }
        counts.push_back(chrono_types::make_shared<Count>());
        ingredient->RegisterAddBodyCallback(counts.back());
    }
    size_t done = 0;
    for (auto& c : k.calls) {
        std::cout << "3," << id << ',' << c.seed << ',' << c.domain << ',' << c.sampler << ',' << c.spacing.x() << ','
                  << c.spacing.y() << ',' << c.spacing.z() << ',' << c.filter;
        for (auto& v : {c.pos, c.size, c.vel}) print({v.x(), v.y(), v.z()});
        std::cout << '\n';
        std::shared_ptr<Filter> filter;
        if (c.filter) {
            filter = chrono_types::make_shared<Filter>();
            filter->x = c.pos.x();
        }
        gen.RegisterCreateObjectsCallback(filter);
        std::unique_ptr<ChSampler<double>> s;
        if (c.sampler == 0) s = std::make_unique<ChGridSampler<>>(c.spacing);
        if (c.sampler == 1) s = std::make_unique<ChHCPSampler<>>(c.spacing.x());
        if (c.sampler == 2) s = std::make_unique<ChPDSampler<>>(c.spacing.x());
        rengine().seed(c.seed);
        const float r = (float)c.size.x(), h = (float)c.size.y();
        if (c.sampler == 3) gen.CreateObjectsBox(c.spacing, c.pos, c.size, c.vel);
        else if (c.domain == 0) gen.CreateObjectsBox(*s, c.pos, c.size, c.vel);
        else if (c.domain == 1) gen.CreateObjectsSphere(*s, c.pos, r, c.vel);
        else if (c.domain == 2) gen.CreateObjectsCylinderX(*s, c.pos, r, h, c.vel);
        else if (c.domain == 3) gen.CreateObjectsCylinderY(*s, c.pos, r, h, c.vel);
        else gen.CreateObjectsCylinderZ(*s, c.pos, r, h, c.vel);
        std::cout << "4," << id << ',' << rengine() << ',' << (s ? s->GetSeparation() : 0) << ',' << sys->GetBodies().size()
                  << ',' << gen.GetTotalNumBodies() << ',' << gen.GetTotalMass() << ',' << gen.GetTotalVolume() << '\n';
        for (; done < gen.m_bodies.size(); done++) {
            auto& b = gen.m_bodies[done];
            auto shape = b.m_body->GetCollisionModel()->GetShapeInstance(0).shape;
            auto mat = shape->GetMaterial();
            auto nsc = std::dynamic_pointer_cast<ChContactMaterialNSC>(mat);
            auto smc = std::dynamic_pointer_cast<ChContactMaterialSMC>(mat);
            int seen = 0;
            for (auto& count : counts)
                for (auto& e : count->seen)
                    if (e.first == b.m_body.get()) seen = e.second;
            auto body = b.m_body;
            std::cout << "5," << id << ',' << done << ',' << body->GetTag() << ',' << (int)b.m_type << ',' << b.m_density;
            print({b.m_size.x(), b.m_size.y(), b.m_size.z(), body->GetMass()});
            for (auto& v : {body->GetInertiaXX(), body->GetPos(), body->GetPosDt()}) print({v.x(), v.y(), v.z()});
            print({mat->GetStaticFriction(), mat->GetSlidingFriction(), mat->GetRestitution(),
                   nsc ? nsc->GetCohesion() : smc->GetAdhesion(), smc ? smc->GetYoungModulus() : 0.0,
                   smc ? smc->GetPoissonRatio() : 0.0});
            std::cout << ',' << (int)shape->GetType() << ',' << seen << '\n';
        }
    }
    gen.m_bodies[0].m_body->SetPos(ChVector3d(1, 2, 3));
    gen.writeObjectInfo(file);
    std::ifstream in(file);
    for (std::string line; std::getline(in, line);) std::cout << "6," << id << ',' << line.substr(0, line.size() - 1) << '\n';
    id++;
}

int main(int, char** argv) {
    file = argv[1];
    std::cout << std::setprecision(17);
    using M = MixtureType;
    const ChVector3d o(0, 0, 0), c(0.3, -1.2, 2);
    // Every shape with constant properties.
    std::vector<Ingredient> all = {
        {M::SPHERE, 1, {{3, {0.1, 0, 0}}, {2, {1000}}}},
        {M::ELLIPSOID, 2, {{3, {0.1, 0.07, 0.12}}, {2, {1500}}}},
        {M::BOX, 0.5, {{3, {0.05, 0.08, 0.1}}, {1, {0.5, 0.4, 0.1, 3, 0.25, 7}}}},
        {M::CYLINDER, 1, {{3, {0.06, 0.2, 0}}}},
        {M::CONE, 1.5, {{3, {0.1, 0, 0.15}}, {2, {700}}}},
        {M::CAPSULE, 1, {{3, {0.05, 0, 0.1}}}},
    };
    auto smc = all;
    smc[2].settings[1] = {1, {0.5, 0.4, 0.1, 3e6, 0.25, 7}};
    // Distributions of everything.
    auto random = [](M type, double ratio) {
        return Ingredient{type, ratio,
                          {{1, {0.7, 0.5, 0.2, 1e6, 0.25, 7}},
                           {4, {0.5, 0.2, 0.3, 0.8}},
                           {5, {5, 3, 1, 9}},
                           {6, {2e6, 1e6, 1e6, 4e6}},
                           {7, {0.3, 0.05, 0.2, 0.4}},
                           {8, {0.4, 0.3, 0.1, 0.6}},
                           {9, {1200, 300, 900, 1600}},
                           {10, {0.1, 0.03, 0.05, 0.06, 0.07, 0.12, 0.14, 0.13}}}};
    };
    // Settings that replace earlier ones.
    Ingredient replaced = random(M::SPHERE, 1);
    replaced.settings.push_back({1, {0.6, 0.55, 0.35, 5e5, 0.31, 2}});
    replaced.settings.push_back({2, {800}});
    replaced.settings.push_back({3, {0.09, 0, 0}});
    const std::vector<Case> cases = {
        {0, 0, 0, all, {{1, 0, 0, {0.4, 0.4, 0.4}, 0, c, {1, 0.8, 0.6}, {1, -2, 0.5}}}},
        {1, 0, 100, smc, {{2, 0, 0, {0.2, 0.2, 0.2}, 0, c, {1, 0.8, 0.6}, o}, {3, 1, 1, {0.5, 0.5, 0.5}, 0, o, {0.9, 0, 0}, {0, 0, 1}}}},
        {1, 0, 7, smc, {{4, 0, 3, {0.1, 0.3, 0.2}, 0, c, {0.9, 0.8, 0.7}, o}}},       // spacings raised to the largest box
        {0, 0, 0, {random(M::BOX, 1), random(M::CAPSULE, 3)}, {{5, 2, 2, {0.35, 0, 0}, 0, c, {0.6, 0.9, 0}, o}, {6, 3, 2, {0.35, 0, 0}, 0, o, {0.6, 0.9, 0}, o}}},
        {1, 0, 0, {random(M::ELLIPSOID, 1), random(M::CYLINDER, 1), random(M::SPHERE, 1)}, {{7, 4, 2, {0.1, 0, 0}, 0, c, {0.9, 0.7, 0}, {0, 0, -1}}}},
        {0, 0, 0, {replaced}, {{8, 0, 1, {0.3, 0.3, 0.3}, 0, o, {0.5, 0.5, 0.4}, o}}},
        {1, 0, 0, {replaced, random(M::CONE, 0.3)}, {{9, 0, 1, {0.3, 0.3, 0.3}, 0, o, {0.7, 0.5, 0.4}, o}}},
        {0, 0, 0, {}, {{1, 0, 0, {3, 3, 3}, 0, o, {3, 3, 0}, o}}},                      // no ingredient: unit spheres
        {0, 1, 0, {all[0]}, {{1, 0, 0, {0.3, 0.5, 0.6}, 0, o, {1, 1, 1}, o}}},          // X spacing on all axes
        {0, 1, 0, {all[0], all[3]}, {{1, 0, 0, {0.5, 0.5, 0.5}, 1, c, {1, 1, 1}, o}, {2, 1, 2, {0.5, 0, 0}, 0, o, {1, 0, 0}, o}}},
    };
    for (auto& k : cases) run(k);
}
CPP
"$compiler" -std=c++17 -g0 -O2 -DNDEBUG -fno-access-control -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/info.csv" > "$out/utils-generators.csv"
