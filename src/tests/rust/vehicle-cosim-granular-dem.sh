#!/usr/bin/env bash
# Usage: bash vehicle-cosim-granular-dem.sh BUILD OUT
# Host reference for ChVehicleCosimTerrainNodeGranularDEM. The node needs a CUDA
# device (Chrono::DEM), so this generator does not build the class: it compiles
# the host statements of the node against Chrono_core of BUILD (any shared
# Chrono build) and runs them on inline specification files:
#   SetFromSpecfile (the JSON reads, verbatim), Construct up to SetParticles (the
#   domain, the float sampler of the chosen type, the layers, the initial height),
#   CalculatePackingDensity on the sampled positions (the device would return
#   GetMaxParticleZ in its integer units, which dem-units.sh covers),
#   SetMatPropertiesInternal and SetMatPropertiesExternal (the composite of the
#   terrain material with the rigid tire material of
#   data/vehicle/cosim/tire/RigidTire_mesh_coarse.json, default strategy).
# Output vehicle-cosim-granular-dem.csv, CSV without header, 17 significant digits:
#   J,case,hex   the bytes of the specification file of the case, in hex
#   S,case,friction_mode,num_particles,dimZ,r,delta,init_height,depth,packing_density,
#     Kn,Gn,Kt,Gt,mu,Kn_mesh,Gn_mesh,Kt_mesh,Gt_mesh,mu_mesh
#     friction_mode: 0 FRICTIONLESS, 1 SINGLE_STEP, 2 MULTI_STEP (CHDEM_FRICTION_MODE)
#   P,case,index,x,y,z   the particle positions passed to SetParticles
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_core}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-granular-dem.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/construct.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>
#include <vector>
#include "chrono/utils/ChConstants.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/utils/ChUtilsSamplers.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"

using namespace chrono;
using namespace rapidjson;

// CHDEM_FRICTION_MODE of ChDemDefines.h, which needs the CUDA headers.
enum class FrictionMode { FRICTIONLESS, SINGLE_STEP, MULTI_STEP };
const double EXTRA_HEIGHT = 1.0;

int main(int argc, char** argv) {
    for (int c = 1; c < argc; c++) {
        int k = c - 1;
        // Defaults of the specfile constructor that SetFromSpecfile does not set.
        FrictionMode m_tangential_model = FrictionMode::MULTI_STEP;
        utils::SamplingType m_sampling_type = utils::SamplingType::POISSON_DISK;
        // SetFromSpecfile
        std::ifstream ifs(argv[c]);
        IStreamWrapper isw(ifs);
        Document d;
        d.ParseStream<ParseFlag::kParseCommentsFlag>(isw);
        double m_dimX = d["Patch dimensions"]["Length"].GetDouble();
        double m_dimY = d["Patch dimensions"]["Width"].GetDouble();
        double m_radius_g = d["Granular material"]["Radius"].GetDouble();
        auto material = chrono_types::make_shared<ChContactMaterialSMC>();
        material->SetFriction(d["Material properties"]["Coefficient of friction"].GetDouble());
        material->SetRestitution(d["Material properties"]["Coefficient of restitution"].GetDouble());
        material->SetKn(d["Material properties"]["Kn"].GetDouble());
        material->SetGn(d["Material properties"]["Gn"].GetDouble());
        material->SetKt(d["Material properties"]["Kt"].GetDouble());
        material->SetGt(d["Material properties"]["Gt"].GetDouble());
        std::string sampling = d["Particle generation"]["Sampling method"].GetString();
        if (sampling.compare("POISSON_DISK") == 0)
            m_sampling_type = utils::SamplingType::POISSON_DISK;
        else if (sampling.compare("HCP_PACK") == 0)
            m_sampling_type = utils::SamplingType::HCP_PACK;
        else if (sampling.compare("REGULAR_GRID") == 0)
            m_sampling_type = utils::SamplingType::REGULAR_GRID;
        double m_init_depth = d["Particle generation"]["Initial height"].GetDouble();
        double m_separation_factor = d["Particle generation"]["Separation factor"].GetDouble();
        bool m_in_layers = d["Particle generation"]["Initialize in layers"].GetBool();
        std::string model = d["Simulation settings"]["Tangential displacement model"].GetString();
        if (model.compare("MULTI_STEP") == 0)
            m_tangential_model = FrictionMode::MULTI_STEP;
        else if (model.compare("SINGLE_STEP") == 0)
            m_tangential_model = FrictionMode::SINGLE_STEP;
        else if (model.compare("FRCTIONLESS") == 0)
            m_tangential_model = FrictionMode::FRICTIONLESS;

        // Construct
        float r = m_separation_factor * (float)m_radius_g;
        float delta = 2.0f * r;
        float dimZ = m_init_depth + EXTRA_HEIGHT;
        std::vector<ChVector3f> pos(0);
        utils::ChSampler<float>* sampler;
        switch (m_sampling_type) {
            default:
            case utils::SamplingType::POISSON_DISK:
                sampler = new utils::ChPDSampler<float>(delta);
                break;
            case utils::SamplingType::HCP_PACK:
                sampler = new utils::ChHCPSampler<float>(delta);
                break;
            case utils::SamplingType::REGULAR_GRID:
                sampler = new utils::ChGridSampler<float>(delta);
                break;
        }
        if (m_in_layers) {
            ChVector3f hdims(m_dimX / 2 - r, m_dimY / 2 - r, 0);
            double z = delta;
            while (z < m_init_depth) {
                auto p = sampler->SampleBox(ChVector3d(0, 0, z - dimZ / 2), hdims);
                pos.insert(pos.end(), p.begin(), p.end());
                z += delta;
            }
        } else {
            ChVector3d hdims(m_dimX / 2 - r, m_dimY / 2 - r, m_init_depth / 2 - r);
            auto p = sampler->SampleBox(ChVector3d(0, 0, m_init_depth / 2 - dimZ / 2), hdims);
            pos.insert(pos.end(), p.begin(), p.end());
        }
        delete sampler;
        unsigned int m_num_particles = (unsigned int)pos.size();
        auto init_height = -std::numeric_limits<float>::max();
        for (const auto& p : pos) {
            if (p.z() > init_height)
                init_height = p.z();
        }
        double m_init_height = (double)init_height + m_radius_g;

        // CalculatePackingDensity with the host maximum
        double z_max = init_height;
        double z_min = -(m_init_depth + EXTRA_HEIGHT) / 2;
        double depth = z_max - z_min;
        double Vt = m_dimX * m_dimY * (z_max - z_min);
        double Vs = m_num_particles * CH_4_3 * CH_PI * std::pow(m_radius_g, 3);

        // SetMatPropertiesExternal with the rigid tire material
        auto tire = chrono_types::make_shared<ChContactMaterialSMC>();
        tire->SetFriction(0.9f);
        tire->SetRestitution(0.1f);
        tire->SetYoungModulus(2e7f);
        tire->SetPoissonRatio(0.3f);
        tire->SetKn(2e5f);
        tire->SetGn(40.0f);
        tire->SetKt(2e5f);
        tire->SetGt(20.0f);
        ChContactMaterialCompositionStrategy strategy;
        auto Kn = strategy.CombineStiffnessCoefficient(material->GetKn(), tire->GetKn());
        auto Kt = strategy.CombineStiffnessCoefficient(material->GetKt(), tire->GetKt());
        auto Gn = strategy.CombineDampingCoefficient(material->GetGn(), tire->GetGn());
        auto Gt = strategy.CombineDampingCoefficient(material->GetGt(), tire->GetGt());
        auto mu = strategy.CombineFriction(material->GetStaticFriction(), tire->GetStaticFriction());

        std::printf("S,%d,%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", k, (int)m_tangential_model, m_num_particles,
                    (double)dimZ, (double)r, (double)delta, m_init_height, depth, Vs / Vt);
        std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g", (double)material->GetKn(), (double)material->GetGn(),
                    (double)material->GetKt(), (double)material->GetGt(), (double)material->GetStaticFriction());
        std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g\n", (double)Kn, (double)Gn, (double)Kt, (double)Gt, (double)mu);
        for (unsigned int i = 0; i < m_num_particles; i++)
            std::printf("P,%d,%u,%.17g,%.17g,%.17g\n", k, i, (double)pos[i].x(), (double)pos[i].y(), (double)pos[i].z());
    }
    return 0;
}
CPP

spec() {  # sampling, layers, tangential model, length, width, height, radius, separation, Kn, Gn, Kt, Gt
    cat <<JSON
{
    "Type": "GRANULAR_DEM",
    "Patch dimensions": { "Length": $4, "Width": $5 },
    "Granular material": { "Radius": $7, "Density": 2500 },
    "Material properties": {
        "Coefficient of friction": 0.8, "Coefficient of restitution": 0, "Young modulus": 8e5, "Poisson ratio": 0.3,
        "Cohesion pressure": 0, "Kn": $9, "Gn": ${10}, "Kt": ${11}, "Gt": ${12}
    },
    "Particle generation": { "Sampling method": "$1", "Separation factor": $8, "Initial height": $6, "Initialize in layers": $2 },
    "Simulation settings": { "Tangential displacement model": "$3", "Fix proxies": true }
}
JSON
}
spec HCP_PACK false MULTI_STEP 0.4 0.2 0.12 0.02 1.001 1e7 1e3 1e7 1e3 >"$tmp/c0.json"
spec REGULAR_GRID true SINGLE_STEP 0.36 0.16 0.1 0.02 1.001 1e6 2e2 5e5 1e2 >"$tmp/c1.json"
spec HCP_PACK true FRICTIONLESS 0.3 0.2 0.13 0.015 1.05 2e5 40 2e5 20 >"$tmp/c2.json"
spec REGULAR_GRID false FRCTIONLESS 0.3 0.14 0.12 0.02 1.2 2e5 40 2e5 20 >"$tmp/c3.json"
spec HCP_PACK false MULTI_STEP 2.0 0.6 0.12 0.04 1.001 2e5 40 2e5 20 >"$tmp/c4.json"

g++ -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    "$tmp/construct.cpp" -lChrono_core -o "$tmp/construct"
{
    for c in 0 1 2 3 4; do echo "J,$c,$(od -An -v -tx1 "$tmp/c$c.json" | tr -d ' \n')"; done
    "$tmp/construct" "$tmp/c0.json" "$tmp/c1.json" "$tmp/c2.json" "$tmp/c3.json" "$tmp/c4.json"
} >"$out/vehicle-cosim-granular-dem.csv"
