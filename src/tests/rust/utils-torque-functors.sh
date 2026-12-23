#!/usr/bin/env bash
# Usage: bash utils-torque-functors.sh BUILD OUT (shared Chrono_core)
# The rotational torque functors of ChForceFunctors (ChLinkRSDA). Rows:
#   0: functor, rest angle, angle, speed, evaluate; 1: the same after the setters;
#   2: functor, the bytes of exportJSON (rapidjson Writer). Functors: 0 linear spring,
#   1 nonlinear spring, 2 linear damper, 3 nonlinear damper, 4 linear and 5 nonlinear spring-damper,
#   6 and 7 linear spring-dampers with very large and very small coefficients.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-torque-functors.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/utils/ChForceFunctors.h"
#include "chrono_thirdparty/rapidjson/stringbuffer.h"
#include "chrono_thirdparty/rapidjson/writer.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

using namespace chrono;
using namespace chrono::utils;
using Table = std::vector<std::pair<double, double>>;

int main() {
    std::cout << std::setprecision(17);
    const Table K{{-0.5, -40}, {0, 0}, {0.2, 10}, {0.6, 50}};
    const Table C{{-2, -30}, {-0.5, -5}, {0.5, 4}, {3, 20}};
    auto nk = std::make_shared<NonlinearSpringTorque>(1.5);
    for (auto& p : K)
        nk->add_pointK(p.first, p.second);
    auto nsd = std::make_shared<NonlinearSpringDamperTorque>(K, C, -0.75);
    std::vector<std::shared_ptr<ChLinkRSDA::TorqueFunctor>> f{
        std::make_shared<LinearSpringTorque>(120, 2.5), nk, std::make_shared<LinearDamperTorque>(8.5),
        std::make_shared<NonlinearDamperTorque>(C), std::make_shared<LinearSpringDamperTorque>(90, 4, -1), nsd,
        std::make_shared<LinearSpringDamperTorque>(1e17, 2e-6, -1.5e-7),
        std::make_shared<LinearSpringDamperTorque>(1.25e22, 123456789012345680000.0, 3.0000000000000004e-5)};
    ChLinkRSDA link;
    const double states[][3] = {{0, 0, 0},      {0.1, 0.35, 1.2}, {0.2, -0.7, -3}, {0, 0.2, 0.5}, {0.3, 0.3, -0.5},
                                {-0.4, 1.5, 2.25}, {0, -0.25, -1.1}, {0.5, 0.55, 3.5}, {0, 0.6, -2}, {0.05, -0.1, 0.1}};
    auto run = [&](int step) {
        for (size_t i = 0; i < f.size(); i++)
            for (auto& s : states)
                std::cout << step << ',' << i << ',' << s[0] << ',' << s[1] << ',' << s[2] << ','
                          << f[i]->evaluate(0.25, s[0], s[1], s[2], link) << '\n';
    };
    run(0);
    std::static_pointer_cast<LinearSpringTorque>(f[0])->SetSpringCoefficient(75);
    std::static_pointer_cast<LinearSpringTorque>(f[0])->SetPreload(-3);
    std::static_pointer_cast<NonlinearSpringTorque>(f[1])->SetPreload(0.5);
    std::static_pointer_cast<NonlinearSpringTorque>(f[1])->add_pointK(1.0, 90);
    std::static_pointer_cast<LinearDamperTorque>(f[2])->SetDampingCoefficient(2);
    std::static_pointer_cast<NonlinearDamperTorque>(f[3])->add_pointC(5, 26);
    auto lsd = std::static_pointer_cast<LinearSpringDamperTorque>(f[4]);
    lsd->SetSpringCoefficient(60);
    lsd->SetDampingCoefficient(6);
    lsd->SetPreload(2);
    nsd->SetPreload(1.25);
    nsd->add_pointK(-1, -100);
    nsd->add_pointC(0, 0);
    run(1);
    rapidjson::Document doc;
    for (size_t i = 0; i < f.size(); i++) {
        auto value = f[i]->exportJSON(doc.GetAllocator());
        rapidjson::StringBuffer buffer;
        rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
        value.Accept(writer);
        std::cout << "2," << i;
        for (const char* c = buffer.GetString(); *c; c++)
            std::cout << ',' << (int)(unsigned char)*c;
        std::cout << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
