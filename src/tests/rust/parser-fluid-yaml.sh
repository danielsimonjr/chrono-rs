#!/usr/bin/env bash
# Usage: bash parser-fluid-yaml.sh BUILD OUT (shared Chrono_core)
# Loads every SPH and TDPF fluid file of data/yaml/fsi, and the synthetic files listed
# in rust/tests/parser-fluid-yaml.list, with the real ChParserSphYAML and
# ChParserTdpfYAML, and writes the members that the readers fill as rows of
#   file,path,value
# to OUT/parser-fluid-yaml.csv. Numbers have 17 significant digits. A file that the
# C++ parser rejects has one row "error". Chrono::FSI needs CUDA (SPH) and SEA-Stack
# (TDPF), so the parser sources are compiled against stand-in FSI headers: the SPH
# parameter structures and their constructors are cut from the real
# ChFsiFluidSystemSPH sources, the enumerations come from the real
# ChFsiDefinitionsSPH.h and ChFsiTdpfTypes.h, and the problem and system classes are
# empty. The members are private, so the reference includes the parser headers with
# private and protected made public.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-fluid-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
fsi="$root/src/chrono_fsi"
tests="$root/rust/tests"
cd "$tmp"
mkdir -p standin/chrono_fsi/sph standin/chrono_fsi/tdpf

cat > standin/chrono_fsi/ChApiFsi.h <<'CPP'
#pragma once
#include "chrono/core/ChPlatform.h"
#define CH_FSI_API
CPP
cat > standin/chrono_fsi/ChFsiFluidSystem.h <<'CPP'
#pragma once
#include "chrono/core/ChVector3.h"
namespace chrono {
namespace fsi {
class ChFsiFluidSystem {
  public:
    virtual ~ChFsiFluidSystem() {}
    void SetGravitationalAcceleration(const ChVector3d&) {}
};
}  // namespace fsi
}  // namespace chrono
CPP
cat > standin/chrono_fsi/ChFsiSystem.h <<'CPP'
#pragma once
#include "chrono_fsi/ChFsiFluidSystem.h"
#include "chrono/physics/ChSystem.h"
namespace chrono {
namespace fsi {
class ChFsiSystem {
  public:
    virtual ~ChFsiSystem() {}
    void SetVerbose(bool) {}
    void SetStepSizeCFD(double) {}
    void Initialize() {}
    void AttachMultibodySystem(ChSystem*) {}
};
}  // namespace fsi
}  // namespace chrono
CPP

# The SPH structures, cut from the real header and source.
{
    printf '#pragma once\n#include <memory>\n#include "chrono_fsi/ChApiFsi.h"\n#include "chrono_fsi/ChFsiSystem.h"\n#include "chrono/core/ChVector3.h"\n#include "chrono/geometry/ChGeometry.h"\n#include "chrono/functions/ChFunction.h"\n'
    printf '#include "%s"\n' "$fsi/sph/ChFsiDefinitionsSPH.h"
    printf 'namespace chrono {\nnamespace fsi {\nnamespace sph {\nclass ChFsiFluidSystemSPH : public ChFsiFluidSystem {\n  public:\n'
    sed -n '/^    struct CH_FSI_API FluidProperties {/,/^    struct CH_FSI_API LinSolverParameters {/p' "$fsi/sph/ChFsiFluidSystemSPH.h" | sed '$d'
    cat <<'CPP'
    struct Params {
        RheologyCRM rheology_model_crm;
    };
    ChVector3d GetGravitationalAcceleration() const { return ChVector3d(0, 0, -9.8); }
    double GetSoundSpeed() const { return 1; }
    double GetDensity() const { return 1000; }
    double GetViscosity() const { return 0; }
    double GetInitialSpacing() const { return 0.01; }
    PhysicsProblem GetPhysicsProblem() const { return PhysicsProblem::CFD; }
    const Params& GetParams() const { return m_params; }
    Params m_params{};
CPP
    sed -n '/^    class CH_FSI_API ParticlePropertiesCallback {/,/^    };/p' "$fsi/sph/ChFsiFluidSystemSPH.h"
    printf '};\n'
    cat <<'CPP'
class ChFsiSystemSPH : public ChFsiSystem {};
class ChFsiProblemSPH {
  public:
    ChFsiProblemSPH(double) {}
    virtual ~ChFsiProblemSPH() {}
    void SetVerbose(bool) {}
    void SetGravitationalAcceleration(const ChVector3d&) {}
    void SetStepSizeCFD(double) {}
    void SetSPHParameters(const ChFsiFluidSystemSPH::SPHParameters&) {}
    void SetCfdSPH(const ChFsiFluidSystemSPH::FluidProperties&) {}
    void SetCrmSPH(const ChFsiFluidSystemSPH::SoilProperties&) {}
    void RegisterParticlePropertiesCallback(std::shared_ptr<ChFsiFluidSystemSPH::ParticlePropertiesCallback>) {}
    void SetComputationalDomain(const ChAABB&, BoundaryConditions) {}
    void Initialize() {}
    std::shared_ptr<ChFsiSystemSPH> GetFsiSystemSPH() { return nullptr; }
    std::shared_ptr<ChFsiFluidSystemSPH> GetFluidSystemSPH() { return nullptr; }
};
class ChFsiProblemCartesian : public ChFsiProblemSPH {
  public:
    using ChFsiProblemSPH::ChFsiProblemSPH;
    void Construct(const ChVector3d&, const ChVector3d&, int) {}
    void AddBoxContainer(const ChVector3d&, const ChVector3d&, int) {}
};
class ChFsiProblemCylindrical : public ChFsiProblemSPH {
  public:
    using ChFsiProblemSPH::ChFsiProblemSPH;
    void Construct(double, double, double, const ChVector3d&, int) {}
    void AddCylindricalContainer(double, double, double, const ChVector3d&, int) {}
};
class ChFsiProblemWavetank : public ChFsiProblemCartesian {
  public:
    enum class WavemakerType { PISTON, FLAP };
    class Profile {
      public:
        virtual ~Profile() {}
        virtual double operator()(double x) = 0;
    };
    using ChFsiProblemCartesian::ChFsiProblemCartesian;
    void SetProfile(std::shared_ptr<Profile>, bool) {}
    void ConstructWaveTank(WavemakerType, const ChVector3d&, const ChVector3d&, double, std::shared_ptr<ChFunction>) {}
};
}  // namespace sph
}  // namespace fsi
}  // namespace chrono
CPP
} > standin/chrono_fsi/sph/ChFsiProblemSPH.h
grep -q 'struct CH_FSI_API SPHParameters' standin/chrono_fsi/sph/ChFsiProblemSPH.h
grep -q 'class CH_FSI_API ParticlePropertiesCallback' standin/chrono_fsi/sph/ChFsiProblemSPH.h
{
    printf '#include "chrono_fsi/sph/ChFsiProblemSPH.h"\nnamespace chrono {\nnamespace fsi {\nnamespace sph {\n'
    for s in FluidProperties SoilProperties SPHParameters; do
        awk -v start="ChFsiFluidSystemSPH::$s::$s()" 'index($0, start) == 1 { on = 1 } on { print } on && /\{\}$/ { exit }' "$fsi/sph/ChFsiFluidSystemSPH.cpp"
    done
    printf '}\n}\n}\n'
} > sph_standin.cpp
test "$(grep -c '^ChFsiFluidSystemSPH::' sph_standin.cpp)" = 3

cat > standin/chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h <<CPP
#pragma once
#include <memory>
#include <string>
#include <vector>
#include "chrono_fsi/ChFsiSystem.h"
#include "$fsi/tdpf/ChFsiTdpfTypes.h"
namespace chrono {
namespace fsi {
namespace tdpf {
class ChFsiFluidSystemTDPF : public ChFsiFluidSystem {
  public:
    void SetHydroFilename(const std::string&) {}
    void SetHydroReferencePoints(const std::vector<ChVector3d>&) {}
    void SetSeaState(const ChTdpfSeaState&) {}
    void SetRampDuration(double) {}
    void SetRadiationMethod(ChTdpfRadiationMethod) {}
    void SetRadiationKernelProcessing(const ChTdpfRadiationKernelProcessing&) {}
    void SetStateSpaceOptions(const ChTdpfStateSpaceOptions&) {}
    void SetExcitationMethod(ChTdpfExcitationMethod) {}
    void SetExcitationInterpolation(ChTdpfExcitationInterpolation) {}
    void SetRadiationTruncationTime(double) {}
    void SetExcitationTruncationTime(double) {}
    void SetDiagnosticsOutputDir(const std::string&) {}
};
}  // namespace tdpf
}  // namespace fsi
}  // namespace chrono
CPP
cat > standin/chrono_fsi/tdpf/ChFsiSystemTDPF.h <<'CPP'
#pragma once
#include "chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h"
namespace chrono {
namespace fsi {
namespace tdpf {
class ChFsiSystemTDPF : public ChFsiSystem {
  public:
    ChFsiSystemTDPF(ChSystem*, ChFsiFluidSystemTDPF*) {}
};
}  // namespace tdpf
}  // namespace fsi
}  // namespace chrono
CPP

cat > reference.cpp <<'CPP'
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>
#define private public
#define protected public
#include "chrono_parsers/yaml/ChParserSphYAML.h"
#include "chrono_parsers/yaml/ChParserTdpfYAML.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionRepeat.h"
#undef private
#undef protected
#include "chrono/core/ChDataPath.h"

using namespace chrono;
using namespace chrono::parsers;
namespace sph = chrono::fsi::sph;
namespace tdpf = chrono::fsi::tdpf;

static std::string num(double v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}

struct Rows {
    std::vector<std::pair<std::string, std::string>> r;
    void t(const std::string& p, const std::string& v) { r.push_back({p, v}); }
    void n(const std::string& p, double v) { t(p, num(v)); }
    void f(const std::string& p, bool v) { t(p, v ? "1" : "0"); }
    void v3(const std::string& p, const ChVector3d& v) {
        n(p + ".x", v.x());
        n(p + ".y", v.y());
        n(p + ".z", v.z());
    }
    void pairs(const std::string& p, const std::map<double, double>& m) {
        n(p + ".n", (double)m.size());
        int i = 0;
        for (auto& kv : m) {
            n(p + "." + std::to_string(i) + ".x", kv.first);
            n(p + "." + std::to_string(i) + ".y", kv.second);
            i++;
        }
    }
};

static void function(Rows& o, const std::string& p, const std::shared_ptr<ChFunction>& f) {
    if (auto c = std::dynamic_pointer_cast<ChFunctionConst>(f)) {
        o.t(p + ".type", "CONSTANT");
        o.n(p + ".value", c->GetConstant());
    } else if (auto c = std::dynamic_pointer_cast<ChFunctionPoly>(f)) {
        o.t(p + ".type", "POLYNOMIAL");
        auto v = c->GetCoefficients();
        o.n(p + ".coefficients.n", (double)v.size());
        for (size_t i = 0; i < v.size(); i++)
            o.n(p + ".coefficients." + std::to_string(i), v[i]);
    } else if (auto c = std::dynamic_pointer_cast<ChFunctionSine>(f)) {
        o.t(p + ".type", "SINE");
        o.n(p + ".amplitude", c->GetAmplitude());
        o.n(p + ".angular_rate", c->GetAngularRate());
        o.n(p + ".phase", c->GetPhase());
        o.n(p + ".shift", c->GetShift());
    } else if (auto c = std::dynamic_pointer_cast<ChFunctionRamp>(f)) {
        o.t(p + ".type", "RAMP");
        o.n(p + ".intercept", c->GetStartVal());
        o.n(p + ".slope", c->GetAngularCoeff());
    } else if (auto c = std::dynamic_pointer_cast<ChFunctionInterp>(f)) {
        o.t(p + ".type", "DATA");
        o.pairs(p + ".points", c->GetTable());
    } else if (auto c = std::dynamic_pointer_cast<ChFunctionRepeat>(f)) {
        o.t(p + ".type", "REPEAT");
        o.n(p + ".start", c->GetSliceStart());
        o.n(p + ".width", c->GetSliceWidth());
        o.n(p + ".shift", c->GetSliceShift());
        function(o, p + ".base", c->GetRepeatedFunction());
    } else {
        o.t(p + ".type", "UNKNOWN");
    }
}

static void common(Rows& o, const std::string& p, const ChParserYAML& d) {
    const auto& v = d.m_vis_settings;
    o.f(p + ".visual.render", v.render);
    o.n(p + ".visual.render_fps", v.render_fps);
    o.t(p + ".visual.camera_vertical", v.camera_vertical == CameraVerticalDir::Y ? "Y" : "Z");
    o.v3(p + ".visual.camera_location", v.camera_location);
    o.v3(p + ".visual.camera_target", v.camera_target);
    o.f(p + ".visual.enable_shadows", v.enable_shadows);
    o.f(p + ".visual.write_images", v.write_images);
    o.t(p + ".visual.image_type", v.image_type);
    const auto& u = d.m_output_settings;
    o.t(p + ".output.format", u.format == ChOutput::Format::ASCII ? "ASCII" : u.format == ChOutput::Format::HDF5 ? "HDF5" : "NONE");
    o.t(p + ".output.mode", u.mode == ChOutput::Mode::SERIES ? "SERIES" : "FRAMES");
    o.n(p + ".output.fps", u.fps);
}

static const char* name(sph::IntegrationScheme v) {
    const char* n[] = {"EULER", "RK2", "VERLET", "SYMPLECTIC", "IMPLICIT_SPH"};
    switch (v) {
        case sph::IntegrationScheme::EULER: return n[0];
        case sph::IntegrationScheme::RK2: return n[1];
        case sph::IntegrationScheme::VERLET: return n[2];
        case sph::IntegrationScheme::SYMPLECTIC: return n[3];
        case sph::IntegrationScheme::IMPLICIT_SPH: return n[4];
        default: return "?";
    }
}
static const char* name(sph::EosType v) { return v == sph::EosType::TAIT ? "TAIT" : "ISOTHERMAL"; }
static const char* name(sph::ViscosityMethod v) {
    return v == sph::ViscosityMethod::LAMINAR ? "LAMINAR" : v == sph::ViscosityMethod::ARTIFICIAL_BILATERAL ? "ARTIFICIAL_BILATERAL" : "ARTIFICIAL_UNILATERAL";
}
static const char* name(sph::BoundaryMethod v) { return v == sph::BoundaryMethod::HOLMES ? "HOLMES" : "ADAMI"; }
static const char* name(sph::KernelType v) {
    const char* n[] = {"QUADRATIC", "CUBIC_SPLINE", "QUINTIC_SPLINE", "WENDLAND"};
    return n[(int)v];
}
static const char* name(sph::ShiftingMethod v) {
    const char* n[] = {"NONE", "PPST", "XSPH", "PPST_XSPH", "DIFFUSION", "DIFFUSION_XSPH"};
    return n[(int)v];
}
static const char* name(sph::BCType v) { return v == sph::BCType::PERIODIC ? "PERIODIC" : v == sph::BCType::INLET_OUTLET ? "INLET_OUTLET" : "NONE"; }

static void dump_sph(Rows& o, const ChParserSphYAML& d) {
    std::string p = "sph";
    o.t(p + ".name", d.m_name);
    o.f(p + ".use_degrees", d.m_use_degrees);
    o.f(p + ".files.relative", d.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t(p + ".files.root", d.m_file_handler.m_relative_path);
    o.t(p + ".physics_problem", d.m_material.physics_problem == sph::PhysicsProblem::CRM ? "CRM" : "CFD");
    bool cyl = d.m_geometry_type == ChParserSphYAML::GeometryType::CYLINDRICAL;
    o.t(p + ".geometry_type", cyl ? "CYLINDRICAL" : "CARTESIAN");
    const auto& f = d.m_material.fluid_props;
    o.n(p + ".fluid.density", f.density);
    o.n(p + ".fluid.viscosity", f.viscosity);
    o.n(p + ".fluid.char_length", f.char_length);
    const auto& s = d.m_material.soil_props;
    o.n(p + ".soil.density", s.density);
    o.n(p + ".soil.Young_modulus", s.Young_modulus);
    o.n(p + ".soil.Poisson_ratio", s.Poisson_ratio);
    o.n(p + ".soil.mu_I0", s.mu_I0);
    o.n(p + ".soil.mu_fric_s", s.mu_fric_s);
    o.n(p + ".soil.mu_fric_2", s.mu_fric_2);
    o.n(p + ".soil.average_diam", s.average_diam);
    o.n(p + ".soil.cohesion_coeff", s.cohesion_coeff);
    o.t(p + ".soil.rheology_model", s.rheology_model == sph::RheologyCRM::MCC ? "MCC" : "MU_OF_I");
    o.n(p + ".soil.mcc_M", s.mcc_M);
    o.n(p + ".soil.mcc_kappa", s.mcc_kappa);
    o.n(p + ".soil.mcc_lambda", s.mcc_lambda);
    o.n(p + ".soil.mcc_v_lambda", s.mcc_v_lambda);
    o.f(p + ".depth_based_pressure", d.m_depth_based_pressure);
    o.n(p + ".zero_height", d.m_zero_height);
    o.f(p + ".initial_velocity", d.m_initial_velocity);
    o.v3(p + ".velocity", d.m_velocity);
    o.f(p + ".has_wavetank", d.m_has_wavetank);
    if (d.m_has_wavetank) {
        const auto& w = d.m_wavetank;
        auto q = p + ".wavetank";
        o.t(q + ".type", w.type == sph::ChFsiProblemWavetank::WavemakerType::FLAP ? "FLAP" : "PISTON");
        o.v3(q + ".dimensions", w.container.dimensions);
        o.v3(q + ".origin", w.container.origin);
        o.n(q + ".depth", w.depth);
        o.f(q + ".end_wall", w.end_wall);
        o.f(q + ".has_profile", w.profile != nullptr);
        if (w.profile)
            o.pairs(q + ".profile", w.profile->GetTable());
        function(o, q + ".actuation", w.actuation);
        o.n(q + ".actuation_delay", w.actuation_delay);
    }
    auto box = [&](const std::string& q, const ChParserSphYAML::BoxDomain& b) {
        o.v3(q + ".dimensions", b.dimensions);
        o.v3(q + ".origin", b.origin);
        o.n(q + ".wall_code", b.wall_code);
    };
    auto annulus = [&](const std::string& q, const ChParserSphYAML::AnnulusDomain& b) {
        o.n(q + ".inner_radius", b.inner_radius);
        o.n(q + ".outer_radius", b.outer_radius);
        o.n(q + ".height", b.height);
        o.v3(q + ".origin", b.origin);
        o.n(q + ".wall_code", b.wall_code);
    };
    const auto& g = d.m_geometry;
    o.f(p + ".has_fluid_domain", g.fluid_domain_cartesian || g.fluid_domain_cylindrical);
    if (g.fluid_domain_cartesian)
        box(p + ".fluid_domain", *g.fluid_domain_cartesian);
    if (g.fluid_domain_cylindrical)
        annulus(p + ".fluid_domain", *g.fluid_domain_cylindrical);
    o.f(p + ".has_container", g.container_cartesian || g.container_cylindrical);
    if (g.container_cartesian)
        box(p + ".container", *g.container_cartesian);
    if (g.container_cylindrical)
        annulus(p + ".container", *g.container_cylindrical);
    o.f(p + ".has_computational_domain", g.computational_domain != nullptr);
    if (g.computational_domain) {
        auto q = p + ".computational_domain";
        o.v3(q + ".min", g.computational_domain->aabb.min);
        o.v3(q + ".max", g.computational_domain->aabb.max);
        o.t(q + ".bc.x", name(g.computational_domain->bc_type.x));
        o.t(q + ".bc.y", name(g.computational_domain->bc_type.y));
        o.t(q + ".bc.z", name(g.computational_domain->bc_type.z));
    }
    o.n(p + ".sim.end_time", d.m_sim.end_time);
    o.v3(p + ".sim.gravity", d.m_sim.gravity);
    o.n(p + ".sim.time_step", d.m_sim.time_step);
    o.f(p + ".sim.has_frame_acceleration", d.m_frame_acc != nullptr);
    if (d.m_frame_acc) {
        o.v3(p + ".sim.frame_acceleration.direction", d.m_frame_acc_dir);
        function(o, p + ".sim.frame_acceleration.function", d.m_frame_acc);
    }
    const auto& h = d.m_sim.sph;
    auto q = p + ".sph";
    o.t(q + ".integration_scheme", name(h.integration_scheme));
    o.t(q + ".eos_type", name(h.eos_type));
    o.t(q + ".viscosity_method", name(h.viscosity_method));
    o.t(q + ".boundary_method", name(h.boundary_method));
    o.t(q + ".kernel_type", name(h.kernel_type));
    o.t(q + ".shifting_method", name(h.shifting_method));
    o.n(q + ".num_bce_layers", h.num_bce_layers);
    o.n(q + ".initial_spacing", h.initial_spacing);
    o.n(q + ".d0_multiplier", h.d0_multiplier);
    o.n(q + ".max_velocity", h.max_velocity);
    o.n(q + ".shifting_xsph_eps", h.shifting_xsph_eps);
    o.n(q + ".shifting_ppst_push", h.shifting_ppst_push);
    o.n(q + ".shifting_ppst_pull", h.shifting_ppst_pull);
    o.n(q + ".shifting_beta_implicit", h.shifting_beta_implicit);
    o.n(q + ".shifting_diffusion_A", h.shifting_diffusion_A);
    o.n(q + ".shifting_diffusion_AFSM", h.shifting_diffusion_AFSM);
    o.n(q + ".shifting_diffusion_AFST", h.shifting_diffusion_AFST);
    o.n(q + ".min_distance_coefficient", h.min_distance_coefficient);
    o.n(q + ".density_reinit_steps", h.density_reinit_steps);
    o.f(q + ".use_density_based_projection", h.use_density_based_projection);
    o.f(q + ".use_consistent_gradient_discretization", h.use_consistent_gradient_discretization);
    o.f(q + ".use_consistent_laplacian_discretization", h.use_consistent_laplacian_discretization);
    o.n(q + ".artificial_viscosity", h.artificial_viscosity);
    o.f(q + ".use_delta_sph", h.use_delta_sph);
    o.n(q + ".delta_sph_coefficient", h.delta_sph_coefficient);
    o.n(q + ".free_surface_threshold", h.free_surface_threshold);
    o.n(q + ".num_proximity_search_steps", h.num_proximity_search_steps);
    o.f(q + ".use_variable_time_step", h.use_variable_time_step);
    common(o, p, d);
}

static void dump_tdpf(Rows& o, const ChParserTdpfYAML& d) {
    std::string p = "tdpf";
    o.t(p + ".name", d.m_name);
    o.f(p + ".use_degrees", d.m_use_degrees);
    o.f(p + ".files.relative", d.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t(p + ".files.root", d.m_file_handler.m_relative_path);
    o.t(p + ".h5_file", d.m_h5_file);
    o.n(p + ".h5_reference_points.n", (double)d.m_h5_ref_points.size());
    for (size_t i = 0; i < d.m_h5_ref_points.size(); i++)
        o.v3(p + ".h5_reference_points." + std::to_string(i), d.m_h5_ref_points[i]);
    o.v3(p + ".gravity", d.m_gravity);
    const auto& s = d.m_sea_state;
    auto q = p + ".sea_state";
    o.t(q + ".type", s.type);
    o.n(q + ".depth", s.depth);
    o.n(q + ".g", s.g);
    o.n(q + ".amplitude", s.amplitude);
    o.n(q + ".omega", s.omega);
    o.n(q + ".direction_deg", s.direction_deg);
    o.n(q + ".phase_rad", s.phase_rad);
    o.n(q + ".partitions.n", (double)s.partitions.size());
    for (size_t i = 0; i < s.partitions.size(); i++) {
        auto r = q + ".partitions." + std::to_string(i);
        const auto& a = s.partitions[i];
        o.t(r + ".spectrum.type", a.spectrum.type);
        o.n(r + ".spectrum.Hs", a.spectrum.Hs);
        o.n(r + ".spectrum.Tp", a.spectrum.Tp);
        o.n(r + ".spectrum.gamma", a.spectrum.gamma);
        o.t(r + ".spreading.type", a.spreading.type);
        o.n(r + ".spreading.mean_direction_deg", a.spreading.mean_direction_deg);
        o.n(r + ".spreading.s", a.spreading.s);
    }
    o.t(q + ".eta_file_path", s.eta_file_path);
    o.n(q + ".n_omega", s.n_omega);
    o.n(q + ".n_theta", s.n_theta);
    o.n(q + ".omega_min", s.omega_min);
    o.n(q + ".omega_max", s.omega_max);
    o.n(q + ".seed", s.seed);
    o.n(p + ".ramp_duration", d.m_ramp_duration);
    o.t(p + ".radiation.method", d.m_radiation_method == tdpf::ChTdpfRadiationMethod::STATE_SPACE ? "STATE_SPACE" : "RIRF_CONVOLUTION");
    o.n(p + ".radiation.truncation_time", d.m_radiation_truncation_time);
    const auto& k = d.m_kernel_processing;
    o.t(p + ".radiation.smoothing_type", k.smoothing_type);
    o.n(p + ".radiation.smoothing_window", k.smoothing_window);
    o.f(p + ".radiation.taper_enabled", k.taper_enabled);
    o.n(p + ".radiation.taper_start_fraction", k.taper_start_fraction);
    o.n(p + ".radiation.taper_end_fraction", k.taper_end_fraction);
    o.n(p + ".radiation.taper_final_amplitude", k.taper_final_amplitude);
    o.f(p + ".radiation.export_csv", k.export_csv);
    const auto& m = d.m_state_space_options;
    o.n(p + ".radiation.max_order", m.max_order);
    o.n(p + ".radiation.r2_threshold", m.r2_threshold);
    o.n(p + ".radiation.max_hankel_size", m.max_hankel_size);
    o.n(p + ".radiation.r2_num_samples", m.r2_num_samples);
    auto e = d.m_excitation_method;
    o.t(p + ".excitation.method", e == tdpf::ChTdpfExcitationMethod::IRF_CONVOLUTION ? "IRF_CONVOLUTION" : e == tdpf::ChTdpfExcitationMethod::FREQUENCY_DOMAIN ? "FREQUENCY_DOMAIN" : "AUTO");
    o.t(p + ".excitation.interpolation", d.m_excitation_interp == tdpf::ChTdpfExcitationInterpolation::POLAR ? "POLAR" : "CARTESIAN");
    o.n(p + ".excitation.truncation_time", d.m_excitation_truncation_time);
    o.t(p + ".diagnostics_output_dir", d.m_diagnostics_output_dir);
    common(o, p, d);
}

int main(int argc, char** argv) {
    // argv: output, then triples: kind label file. Kinds: sph, tdpf.
    SetChronoDataPath("");
    std::ofstream out(argv[1]);
    for (int a = 2; a + 2 < argc + 0; a += 3) {
        std::string kind = argv[a], label = argv[a + 1], file = argv[a + 2];
        Rows rows;
        try {
            if (kind == "sph") {
                ChParserSphYAML d(file);
                dump_sph(rows, d);
            } else {
                ChParserTdpfYAML d(file);
                dump_tdpf(rows, d);
            }
        } catch (const std::exception& e) {
            rows.r.clear();
            rows.t("error", "1");
        }
        out << std::setprecision(17);
        for (auto& kv : rows.r)
            out << label << ',' << kv.first << ',' << kv.second << '\n';
    }
    return 0;
}
CPP

flags=(-std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$tmp/standin" -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen")
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -w -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n' > yaml_settings.h
flags+=(-include "$PWD/yaml_settings.h")
"$compiler" "${flags[@]}" -c "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserCfdYAML.cpp" \
    "$root/src/chrono_parsers/yaml/ChParserSphYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserTdpfYAML.cpp" sph_standin.cpp reference.cpp
"$compiler" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o reference

args=()
add() { args+=("$1" "$2" "$3"); }
for f in baffle_flow/sph cylinder_drop/sph dam_break/sph flexible_cable/sph_cfd flexible_cable/sph_crm flexible_cable_shaking_tank/sph sphere_drop/sph wave_tank/sph; do
    add sph "data/yaml/fsi/$f.yaml" "$root/data/yaml/fsi/$f.yaml"
done
for f in sphere_decay/tdpf sphere_regular_waves/tdpf; do
    add tdpf "data/yaml/fsi/$f.yaml" "$root/data/yaml/fsi/$f.yaml"
done
# Synthetic files: every key, every enumeration value and every assertion.
while read -r kind _mode name; do
    [ -n "$kind" ] && add "$kind" "rust/tests/$name" "$tests/$name"
done < "$tests/parser-fluid-yaml.list"
(cd "$root" && "$tmp/reference" "$out/parser-fluid-yaml.csv" "${args[@]}")
test -s "$out/parser-fluid-yaml.csv"
