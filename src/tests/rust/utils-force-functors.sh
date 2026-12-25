#!/usr/bin/env bash
# Usage: bash utils-force-functors.sh BUILD OUT (shared Chrono_core)
# Writes OUT/utils-force-functors.csv: the translational functors of ChForceFunctors (ChLinkTSDA), 17 digits, no header.
#   0,functor,step,rest length,length,speed,force   evaluate before (step 0) and after (step 1) the calls listed in
#                          rust/tests/utils_force_functors.rs
#   1,functor,length,force   evaluate_stops after the calls
#   2,functor,step,bytes...  the text of exportJSON (rapidjson Writer)
#   3,functor,bytes...       the text of print_data; 16 is a map without data
#   4,functor,thrown         1 where a second enable_stops throws: it would repeat the points of the curves
# Functors: 0 linear spring, 1 nonlinear spring, 2 linear damper with a preload, 3 nonlinear damper, 4 to 7 the four
# constructors of the degressive damper, 8 linear and 9 nonlinear spring-damper, 10 map, 11 map filled row by row,
# 12 nonlinear spring, 13 nonlinear damper and 14 nonlinear spring-damper without points, 15 linear spring with own
# stop curves set before enable_stops
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-force-functors.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/utils/ChForceFunctors.h"
#include "chrono_thirdparty/rapidjson/stringbuffer.h"
#include "chrono_thirdparty/rapidjson/writer.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>

using namespace chrono;
using namespace chrono::utils;
using Table = std::vector<std::pair<double, double>>;

void bytes(const std::string& s) {
    for (unsigned char c : s) std::cout << ',' << (int)c;
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const Table K{{-0.5, -4000}, {0, 0}, {0.2, 1000}, {0.6, 5000.5}};
    const Table C{{-2, -300}, {-0.5, -50}, {0.5, 40}, {3, 200}};
    const std::vector<double> defs{-0.2, 0, 0.1, 0.3}, vels{-1, 0.25, 2};
    ChMatrixDynamic<double> data(3, 4);
    data << -120.5, -40, 3.25, 60, -100, 0, 20, 1234567, 1e-7, 15, 90, 200;
    auto map = std::make_shared<MapSpringDamperForce>(defs, vels, data, 12.5);
    auto rows = std::make_shared<MapSpringDamperForce>(-3);
    rows->add_pointC(-1, {5, 6});
    rows->add_pointC(1.5, {-2, 7.125});
    rows->set_deformations({0, 0.5});
    auto nk = std::make_shared<NonlinearSpringForce>(150);
    for (auto& p : K) nk->add_pointK(p.first, p.second);
    auto own = std::make_shared<LinearSpringForce>(200);
    std::vector<std::shared_ptr<ChLinkTSDA::ForceFunctor>> f{
        std::make_shared<LinearSpringForce>(1200, 25), nk, std::make_shared<LinearDamperForce>(85.5, 1000),
        std::make_shared<NonlinearDamperForce>(C), std::make_shared<DegressiveDamperForce>(70),
        std::make_shared<DegressiveDamperForce>(70, 90), std::make_shared<DegressiveDamperForce>(70, 0.5, 1.5),
        std::make_shared<DegressiveDamperForce>(70, 0.5, 90, 1.5), std::make_shared<LinearSpringDamperForce>(900, 40, -10),
        std::make_shared<NonlinearSpringDamperForce>(K, C, -7.5), map, rows, std::make_shared<NonlinearSpringForce>(3),
        std::make_shared<NonlinearDamperForce>(), std::make_shared<NonlinearSpringDamperForce>(4), own};
    ChLinkTSDA link;
    const double states[][3] = {{0.5, 0.5, 0},     {0.5, 0.35, 1.2}, {0.4, 0.7, -3},   {0, 0.2, 0.5},   {0.3, 0.3, -0.5},
                                {0.5, 0.391, 2.25}, {1, 0.05, -1.1}, {0.5, 0.65, 0.75}, {0.1, 0.609, -2}, {0.55, 0.1, 0.1}};
    auto text = [](rapidjson::Value value) {
        rapidjson::StringBuffer buffer;
        rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
        value.Accept(writer);
        return std::string(buffer.GetString());
    };
    rapidjson::Document doc;
    auto run = [&](int step) {
        for (size_t i = 0; i < f.size(); i++) {
            for (auto& s : states)
                std::cout << "0," << i << ',' << step << ',' << s[0] << ',' << s[1] << ',' << s[2] << ','
                          << f[i]->evaluate(0.25, s[0], s[1], s[2], link) << '\n';
            std::cout << "2," << i << ',' << step;
            bytes(text(f[i]->exportJSON(doc.GetAllocator())));
        }
    };
    // Without enable_stops these curves do not act yet.
    own->set_stops({{0.005, 100}, {0.055, 900}}, {{0.015, 300}, {0.001, 30}});
    run(0);
    auto spring = [&](int i) { return std::static_pointer_cast<SpringForce>(f[i]); };
    spring(0)->enable_stops(0.4, 0.6);
    std::static_pointer_cast<LinearSpringForce>(f[0])->SetSpringCoefficient(750);
    spring(0)->SetPreload(-30);
    spring(1)->enable_stops(0.4, 0.6);
    spring(1)->set_stops(2000, 3000.5);
    nk->add_pointK(1.0, 9000);
    std::static_pointer_cast<LinearDamperForce>(f[2])->SetDampingCoefficient(20);
    std::static_pointer_cast<NonlinearDamperForce>(f[3])->add_pointC(5, 260);
    auto lsd = std::static_pointer_cast<LinearSpringDamperForce>(f[8]);
    lsd->enable_stops(0.4, 0.6);
    lsd->set_stops({{0, 0}, {0.1, 1000}}, {{0, 10}, {0.2, 50}, {0.05, 20}});
    lsd->SetSpringCoefficient(600);
    lsd->SetDampingCoefficient(60);
    auto nsd = std::static_pointer_cast<NonlinearSpringDamperForce>(f[9]);
    nsd->enable_stops(0.6, 0.4);  // both stops act between the two lengths
    nsd->SetPreload(12.5);
    nsd->add_pointK(-1, -10000);
    nsd->add_pointC(0, 0);
    map->enable_stops(0.4, 0.6);  // MapSpringDamperForce writes them, but evaluate does not use them
    rows->add_pointC(3, {8, 9});
    spring(12)->enable_stops(0.4, 0.6);
    spring(12)->set_stops(Table{}, Table{});
    own->enable_stops(0.4, 0.6);  // adds the default points to the curves
    run(1);
    for (int i : {0, 1, 8, 9, 10, 11, 12, 15})
        for (double length : {0.3, 0.35, 0.391, 0.4, 0.5, 0.6, 0.61, 0.633, 0.9})
            std::cout << "1," << i << ',' << length << ',' << spring(i)->evaluate_stops(length) << '\n';
    for (int i : {0, 15}) {
        int thrown = 0;
        try {
            spring(i)->enable_stops(0.1, 0.9);
        } catch (const std::exception&) {
            thrown = 1;
        }
        std::cout << "4," << i << ',' << thrown << '\n';
    }
    for (auto& m : {map, rows, std::make_shared<MapSpringDamperForce>()}) {
        std::ostringstream s;
        auto old = std::cout.rdbuf(s.rdbuf());
        std::cout << std::setprecision(6);
        m->print_data();
        std::cout.rdbuf(old);
        std::cout << std::setprecision(17) << "3," << (m == map ? 10 : m == rows ? 11 : 16);
        bytes(s.str());
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/utils-force-functors.csv"
