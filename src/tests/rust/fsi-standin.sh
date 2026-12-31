# Stand-ins of the Chrono::FSI headers for the references of the YAML parsers of fluids, sourced by parser-fluid-yaml.sh and
# parser-fsi-yaml.sh. Chrono::FSI needs CUDA (SPH) and SEA-Stack (TDPF), so the parser sources are compiled against these:
# the SPH parameter structures and their constructors are cut from the real ChFsiFluidSystemSPH sources, the enumerations
# come from the real ChFsiDefinitionsSPH.h and ChFsiTdpfTypes.h, and the problem and system classes record each call with
# all its arguments (record() of fluid_rows.h) and do nothing else.
#
# fsi_standin SRC: write standin/ and sph_standin.cpp to the current folder; SRC is src/chrono_fsi.
fsi_standin() {
mkdir -p standin/chrono_fsi/sph standin/chrono_fsi/tdpf
cat > standin/fluid_rows.h <<'CPP'
#pragma once
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include "chrono/assets/ChColor.h"
#include "chrono/core/ChQuaternion.h"
#include "chrono/core/ChVector3.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRepeat.h"
#include "chrono/functions/ChFunctionSine.h"
using chrono::ChFunction;
using chrono::ChFunctionConst;
using chrono::ChFunctionInterp;
using chrono::ChFunctionPoly;
using chrono::ChFunctionRamp;
using chrono::ChFunctionRepeat;
using chrono::ChFunctionSine;
using chrono::ChVector3d;
inline std::string num(double v) {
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
    void color(const std::string& p, const chrono::ChColor& c) {
        n(p + ".color.r", c.R);
        n(p + ".color.g", c.G);
        n(p + ".color.b", c.B);
    }
    void q(const std::string& p, const chrono::ChQuaterniond& v) {
        n(p + ".w", v.e0());
        n(p + ".x", v.e1());
        n(p + ".y", v.e2());
        n(p + ".z", v.e3());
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

inline void function(Rows& o, const std::string& p, const std::shared_ptr<ChFunction>& f) {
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


// The calls on the stand-ins in their order: the rows N.NAME.ARGUMENT of a call, or N.NAME alone.
inline Rows& record() {
    static Rows rows;
    return rows;
}
struct Call {
    std::string p;
    explicit Call(const std::string& name) {
        static int count = 0;
        if (record().r.empty())
            count = 0;
        char number[16];
        std::snprintf(number, sizeof number, "%03d.", count++);
        p = number + name;
        record().t(p, "");
    }
    std::string operator[](const std::string& argument) const { return p + "." + argument; }
};
CPP
cat > standin/body_rows.h <<'CPP'
#pragma once
#include "chrono/utils/ChBodyGeometry.h"
#include "fluid_rows.h"
using namespace chrono;
inline void geometry(Rows& o, const std::string& p, const utils::ChBodyGeometry& g) {
    for (size_t i = 0; i < g.materials.size(); i++) {
        auto m = g.materials[i];
        auto q = p + ".materials." + std::to_string(i);
        o.n(q + ".mu", m.mu);
        o.n(q + ".cr", m.cr);
        o.n(q + ".young", m.Y);
        o.n(q + ".poisson", m.nu);
        o.n(q + ".kn", m.kn);
        o.n(q + ".gn", m.gn);
        o.n(q + ".kt", m.kt);
        o.n(q + ".gt", m.gt);
    }
    o.t(p + ".vis_model_file", g.vis_model_file);
    auto spheres = [&](const char* name, const std::vector<utils::ChBodyGeometry::SphereShape>& v) {
        o.n(p + "." + name + ".n", (double)v.size());
        for (size_t i = 0; i < v.size(); i++) {
            auto q = p + "." + name + "." + std::to_string(i);
            o.v3(q + ".pos", v[i].pos);
            o.n(q + ".radius", v[i].radius);
            o.n(q + ".material", v[i].matID);
            o.color(q, v[i].color);
        }
    };
    spheres("coll_spheres", g.coll_spheres);
    spheres("vis_spheres", g.vis_spheres);
    auto boxes = [&](const char* name, const std::vector<utils::ChBodyGeometry::BoxShape>& v) {
        o.n(p + "." + name + ".n", (double)v.size());
        for (size_t i = 0; i < v.size(); i++) {
            auto q = p + "." + name + "." + std::to_string(i);
            o.v3(q + ".pos", v[i].pos);
            o.q(q + ".rot", v[i].rot);
            o.v3(q + ".dims", v[i].dims);
            o.n(q + ".material", v[i].matID);
            o.color(q, v[i].color);
        }
    };
    boxes("coll_boxes", g.coll_boxes);
    boxes("vis_boxes", g.vis_boxes);
    auto cylinders = [&](const char* name, const std::vector<utils::ChBodyGeometry::CylinderShape>& v) {
        o.n(p + "." + name + ".n", (double)v.size());
        for (size_t i = 0; i < v.size(); i++) {
            auto q = p + "." + name + "." + std::to_string(i);
            o.v3(q + ".pos", v[i].pos);
            o.q(q + ".rot", v[i].rot);
            o.n(q + ".radius", v[i].radius);
            o.n(q + ".length", v[i].length);
            o.n(q + ".material", v[i].matID);
            o.color(q, v[i].color);
        }
    };
    cylinders("coll_cylinders", g.coll_cylinders);
    cylinders("vis_cylinders", g.vis_cylinders);
    o.n(p + ".coll_meshes.n", (double)g.coll_meshes.size());
    o.n(p + ".vis_meshes.n", (double)g.vis_meshes.size());
    o.n(p + ".coll_hulls.n", (double)g.coll_hulls.size());
}
CPP
cat > standin/names.h <<'CPP'
inline const char* name(IntegrationScheme v) {
    const char* n[] = {"EULER", "RK2", "VERLET", "SYMPLECTIC", "IMPLICIT_SPH"};
    switch (v) {
        case IntegrationScheme::EULER: return n[0];
        case IntegrationScheme::RK2: return n[1];
        case IntegrationScheme::VERLET: return n[2];
        case IntegrationScheme::SYMPLECTIC: return n[3];
        case IntegrationScheme::IMPLICIT_SPH: return n[4];
        default: return "?";
    }
}
inline const char* name(EosType v) { return v == EosType::TAIT ? "TAIT" : "ISOTHERMAL"; }
inline const char* name(ViscosityMethod v) {
    return v == ViscosityMethod::LAMINAR ? "LAMINAR" : v == ViscosityMethod::ARTIFICIAL_BILATERAL ? "ARTIFICIAL_BILATERAL" : "ARTIFICIAL_UNILATERAL";
}
inline const char* name(BoundaryMethod v) { return v == BoundaryMethod::HOLMES ? "HOLMES" : "ADAMI"; }
inline const char* name(KernelType v) {
    const char* n[] = {"QUADRATIC", "CUBIC_SPLINE", "QUINTIC_SPLINE", "WENDLAND"};
    return n[(int)v];
}
inline const char* name(ShiftingMethod v) {
    const char* n[] = {"NONE", "PPST", "XSPH", "PPST_XSPH", "DIFFUSION", "DIFFUSION_XSPH"};
    return n[(int)v];
}
inline const char* name(BCType v) { return v == BCType::PERIODIC ? "PERIODIC" : v == BCType::INLET_OUTLET ? "INLET_OUTLET" : "NONE"; }

inline void dump(Rows& o, const std::string& q, const ChFsiFluidSystemSPH::FluidProperties& f) {
    o.n(q + ".density", f.density);
    o.n(q + ".viscosity", f.viscosity);
    o.n(q + ".char_length", f.char_length);
}
inline void dump(Rows& o, const std::string& q, const ChFsiFluidSystemSPH::SoilProperties& s) {
    o.n(q + ".density", s.density);
    o.n(q + ".Young_modulus", s.Young_modulus);
    o.n(q + ".Poisson_ratio", s.Poisson_ratio);
    o.n(q + ".mu_I0", s.mu_I0);
    o.n(q + ".mu_fric_s", s.mu_fric_s);
    o.n(q + ".mu_fric_2", s.mu_fric_2);
    o.n(q + ".average_diam", s.average_diam);
    o.n(q + ".cohesion_coeff", s.cohesion_coeff);
    o.t(q + ".rheology_model", s.rheology_model == sph::RheologyCRM::MCC ? "MCC" : "MU_OF_I");
    o.n(q + ".mcc_M", s.mcc_M);
    o.n(q + ".mcc_kappa", s.mcc_kappa);
    o.n(q + ".mcc_lambda", s.mcc_lambda);
    o.n(q + ".mcc_v_lambda", s.mcc_v_lambda);
}
inline void dump(Rows& o, const std::string& q, const ChFsiFluidSystemSPH::SPHParameters& h) {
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
}
CPP
cat > standin/chrono_fsi/ChApiFsi.h <<'CPP'
#pragma once
#include "chrono/core/ChPlatform.h"
#define CH_FSI_API
CPP
cat > standin/chrono_fsi/ChFsiFluidSystem.h <<'CPP'
#pragma once
#include "fluid_rows.h"
namespace chrono {
namespace fsi {
enum class NodeDirectionsMode { NONE, AVERAGE, EXACT };
class ChFsiFluidSystem {
  public:
    virtual ~ChFsiFluidSystem() {}
    void SetGravitationalAcceleration(const ChVector3d& g) {
        record().v3(Call("ChFsiFluidSystem::SetGravitationalAcceleration")["gravity"], g);
        m_gravity = g;
    }
    ChVector3d m_gravity{0, 0, -9.8};
};
}  // namespace fsi
}  // namespace chrono
CPP
cat > standin/chrono_fsi/ChFsiSystem.h <<'CPP'
#pragma once
#include <algorithm>
#include "chrono_fsi/ChFsiFluidSystem.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "body_rows.h"
namespace chrono {
namespace fsi {
inline void attached(const char* name, ChSystem* sys) {
    Call c(name);
    record().n(c["bodies"], (double)sys->GetBodies().size());
    record().v3(c["gravity"], sys->GetGravitationalAcceleration());
}
inline void added(const char* name, std::shared_ptr<ChBody> body, std::shared_ptr<utils::ChBodyGeometry> geom, bool check) {
    Call c(name);
    record().t(c["name"], body->GetName());
    record().v3(c["pos"], body->GetPos());
    record().f(c["check_embedded"], check);
    geometry(record(), c["geometry"], *geom);
}
class ChFsiSystem {
  public:
    virtual ~ChFsiSystem() {}
    std::vector<std::shared_ptr<ChBody>> m_bodies;
    const auto& GetBodies() const { return m_bodies; }
    void SetVerbose(bool v) { record().f(Call("ChFsiSystem::SetVerbose")["verbose"], v); }
    void SetStepSizeCFD(double h) { record().n(Call("ChFsiSystem::SetStepSizeCFD")["step"], h); }
    void Initialize() { Call("ChFsiSystem::Initialize"); }
    void AttachMultibodySystem(ChSystem* sys) { attached("ChFsiSystem::AttachMultibodySystem", m_sys = sys); }
    void AddRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<utils::ChBodyGeometry> geometry, bool check) {
        m_bodies.push_back(body);
        added("ChFsiSystem::AddRigidBody", body, geometry, check);
    }
    void SetFrameAcceleration(const ChVector3d& direction, std::shared_ptr<ChFunction> f) {
        Call c("ChFsiSystem::SetFrameAcceleration");
        record().v3(c["direction"], direction);
        function(record(), c["function"], f);
    }
    ChSystem* m_sys = nullptr;
};
}  // namespace fsi
}  // namespace chrono
CPP

# The SPH structures, cut from the real header and source.
{
    printf '#pragma once\n#include <memory>\n#include "chrono_fsi/ChApiFsi.h"\n#include "chrono_fsi/ChFsiSystem.h"\n#include "chrono/core/ChVector3.h"\n#include "chrono/geometry/ChGeometry.h"\n#include "chrono/functions/ChFunction.h"\n'
    printf '#include <cmath>\n#include "chrono/fea/ChMesh.h"\n#include "%s"\n' "$1/sph/ChFsiDefinitionsSPH.h"
    printf 'namespace chrono {\nnamespace fsi {\nnamespace sph {\nclass ChFsiFluidSystemSPH : public ChFsiFluidSystem {\n  public:\n'
    sed -n '/^    struct CH_FSI_API FluidProperties {/,/^    struct CH_FSI_API LinSolverParameters {/p' "$1/sph/ChFsiFluidSystemSPH.h" | sed '$d'
    sed -n '/^    struct CH_FSI_API SplashsurfParameters {/,/^    };/p' "$1/sph/ChFsiFluidSystemSPH.h"
    cat <<'CPP'
    struct Params {
        RheologyCRM rheology_model_crm;
    };
    // The values of ChFsiFluidSystemSPH::SetCfdSPH, SetCrmSPH and SetSPHParameters (ChFsiFluidSystemSPH.cpp).
    ChVector3d GetGravitationalAcceleration() const { return m_gravity; }
    double GetSoundSpeed() const { return m_cs; }
    double GetDensity() const { return m_density; }
    double GetViscosity() const { return m_viscosity; }
    double GetInitialSpacing() const { return m_spacing; }
    PhysicsProblem GetPhysicsProblem() const { return m_problem; }
    const Params& GetParams() const { return m_params; }
    Params m_params{};
    PhysicsProblem m_problem = PhysicsProblem::CFD;
    double m_cs = 0, m_density = 0, m_viscosity = 0.001, m_spacing = 0;
CPP
    sed -n '/^    class CH_FSI_API ParticlePropertiesCallback {/,/^    };/p' "$1/sph/ChFsiFluidSystemSPH.h"
    printf '};\n'
    cat <<'CPP'
CPP
    cat standin/names.h
    cat <<'CPP'
class ChFsiSystemSPH : public ChFsiSystem {};
class ChFsiProblemSPH {
  public:
    ChFsiProblemSPH(const char* name, double spacing)
        : m_fsi(std::make_shared<ChFsiSystemSPH>()), m_fluid(std::make_shared<ChFsiFluidSystemSPH>()) {
        record().n(Call(name)["initial_spacing"], spacing);
        m_fluid->m_spacing = spacing;
    }
    virtual ~ChFsiProblemSPH() {}
    void SetVerbose(bool v) { record().f(Call("SetVerbose")["verbose"], v); }
    void SetGravitationalAcceleration(const ChVector3d& g) {
        record().v3(Call("SetGravitationalAcceleration")["gravity"], g);
        m_fluid->m_gravity = g;
    }
    void SetStepSizeCFD(double h) { record().n(Call("SetStepSizeCFD")["step"], h); }
    void SetSPHParameters(const ChFsiFluidSystemSPH::SPHParameters& h) {
        dump(record(), Call("SetSPHParameters")["sph"], h);
        m_fluid->m_cs = 10 * h.max_velocity;
    }
    void SetCfdSPH(const ChFsiFluidSystemSPH::FluidProperties& f) {
        dump(record(), Call("SetCfdSPH")["fluid"], f);
        m_fluid->m_density = f.density;
        m_fluid->m_viscosity = f.viscosity;
    }
    void SetCrmSPH(const ChFsiFluidSystemSPH::SoilProperties& s) {
        dump(record(), Call("SetCrmSPH")["soil"], s);
        m_fluid->m_problem = PhysicsProblem::CRM;
        m_fluid->m_params.rheology_model_crm = s.rheology_model;
        m_fluid->m_density = s.density;
        m_fluid->m_cs = std::sqrt(s.Young_modulus / (3 * (1 - 2 * s.Poisson_ratio)) / s.density);
    }
    void RegisterParticlePropertiesCallback(std::shared_ptr<ChFsiFluidSystemSPH::ParticlePropertiesCallback> c) {
        Call("RegisterParticlePropertiesCallback");
        m_callback = c;
    }
    void SetComputationalDomain(const ChAABB& box, BoundaryConditions bc) {
        Call c("SetComputationalDomain");
        record().v3(c["domain.min"], box.min);
        record().v3(c["domain.max"], box.max);
        record().t(c["domain.bc.x"], name(bc.x));
        record().t(c["domain.bc.y"], name(bc.y));
        record().t(c["domain.bc.z"], name(bc.z));
    }
    void AttachMultibodySystem(ChSystem* sys) { attached("AttachMultibodySystem", m_fsi->m_sys = m_sys = sys); }
    void AddRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<utils::ChBodyGeometry> geometry, bool check) {
        m_fsi->m_bodies.push_back(body);
        added("AddRigidBody", body, geometry, check);
    }
    void UseNodeDirections(NodeDirectionsMode mode) {
        const char* n[] = {"NONE", "AVERAGE", "EXACT"};
        record().t(Call("UseNodeDirections")["mode"], n[(int)mode]);
    }
    void SetBcePattern1D(BcePatternMesh1D pattern, bool remove_center) {
        Call c("SetBcePattern1D");
        record().t(c["pattern"], pattern == BcePatternMesh1D::STAR ? "STAR" : "FULL");
        record().f(c["remove_center"], remove_center);
    }
    void SetBcePattern2D(BcePatternMesh2D pattern, bool remove_center) {
        const char* n[] = {"CENTERED", "OUTWARD", "INWARD"};
        Call c("SetBcePattern2D");
        record().t(c["pattern"], n[(int)pattern]);
        record().f(c["remove_center"], remove_center);
    }
    void AddFeaMesh(std::shared_ptr<fea::ChMesh> mesh, bool check) {
        Call c("AddFeaMesh");
        record().t(c["name"], mesh->GetName());
        record().n(c["nodes"], mesh->GetNumNodes());
        record().f(c["check_embedded"], check);
    }
    // With the initial state that the callback gives three particles, or the default callback if there is none.
    void Initialize() {
        Call c("Initialize");
        auto call = m_callback ? m_callback : std::make_shared<ChFsiFluidSystemSPH::ParticlePropertiesCallback>();
        const double z[] = {-0.5, 0.25, 30};
        for (int i = 0; i < 3; i++) {
            call->set(*m_fluid, ChVector3d(0.1, -0.2, z[i]));
            auto q = c["particle." + std::to_string(i)];
            record().n(q + ".p0", call->p0);
            record().n(q + ".rho0", call->rho0);
            record().n(q + ".mu0", call->mu0);
            record().v3(q + ".v0", call->v0);
            record().v3(q + ".tau_diag", call->tau_diag);
            record().v3(q + ".tau_offdiag", call->tau_offdiag);
            record().n(q + ".consolidation_pressure", call->consolidation_pressure);
        }
    }
    std::shared_ptr<ChFsiSystemSPH> GetFsiSystemSPH() { return m_fsi; }
    std::shared_ptr<ChFsiFluidSystemSPH> GetFluidSystemSPH() { return m_fluid; }
    std::shared_ptr<ChFsiSystemSPH> m_fsi;
    std::shared_ptr<ChFsiFluidSystemSPH> m_fluid;
    std::shared_ptr<ChFsiFluidSystemSPH::ParticlePropertiesCallback> m_callback;
    ChSystem* m_sys = nullptr;
};
class ChFsiProblemCartesian : public ChFsiProblemSPH {
  public:
    ChFsiProblemCartesian(double spacing) : ChFsiProblemSPH("ChFsiProblemCartesian", spacing) {}
    ChFsiProblemCartesian(const char* name, double spacing) : ChFsiProblemSPH(name, spacing) {}
    void Construct(const ChVector3d& size, const ChVector3d& pos, int walls) { box("Construct", size, pos, walls); }
    void AddBoxContainer(const ChVector3d& size, const ChVector3d& pos, int walls) { box("AddBoxContainer", size, pos, walls); }

  private:
    void box(const char* name, const ChVector3d& size, const ChVector3d& pos, int walls) {
        Call c(name);
        record().v3(c["domain.dimensions"], size);
        record().v3(c["domain.origin"], pos);
        record().n(c["domain.wall_code"], walls);
    }
};
class ChFsiProblemCylindrical : public ChFsiProblemSPH {
  public:
    ChFsiProblemCylindrical(double spacing) : ChFsiProblemSPH("ChFsiProblemCylindrical", spacing) {}
    void Construct(double r1, double r2, double h, const ChVector3d& pos, int walls) { annulus("Construct", r1, r2, h, pos, walls); }
    void AddCylindricalContainer(double r1, double r2, double h, const ChVector3d& pos, int walls) {
        annulus("AddCylindricalContainer", r1, r2, h, pos, walls);
    }

  private:
    void annulus(const char* name, double r1, double r2, double h, const ChVector3d& pos, int walls) {
        Call c(name);
        record().n(c["domain.inner_radius"], r1);
        record().n(c["domain.outer_radius"], r2);
        record().n(c["domain.height"], h);
        record().v3(c["domain.origin"], pos);
        record().n(c["domain.wall_code"], walls);
    }
};
class ChFsiProblemWavetank : public ChFsiProblemCartesian {
  public:
    enum class WavemakerType { PISTON, FLAP };
    class Profile {
      public:
        virtual ~Profile() {}
        virtual double operator()(double x) = 0;
    };
    ChFsiProblemWavetank(double spacing) : ChFsiProblemCartesian("ChFsiProblemWavetank", spacing) {}
    void SetProfile(std::shared_ptr<Profile> profile, bool end_wall) {
        Call c("SetProfile");
        record().f(c["wavetank.end_wall"], end_wall);
        for (int i = 0; i < 6; i++)
            record().n(c["height." + std::to_string(i)], (*profile)(-1 + 1.7 * i));
    }
    void ConstructWaveTank(WavemakerType type, const ChVector3d& pos, const ChVector3d& size, double depth, std::shared_ptr<ChFunction> f) {
        Call c("ConstructWaveTank");
        record().t(c["wavetank.type"], type == WavemakerType::FLAP ? "FLAP" : "PISTON");
        record().v3(c["wavetank.origin"], pos);
        record().v3(c["wavetank.dimensions"], size);
        record().n(c["wavetank.depth"], depth);
        for (int i = 0; i < 6; i++) {
            record().n(c["actuation." + std::to_string(i)], f->GetVal(0.35 * i));
            record().n(c["actuation_rate." + std::to_string(i)], f->GetDer(0.35 * i));
        }
    }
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
        awk -v start="ChFsiFluidSystemSPH::$s::$s()" 'index($0, start) == 1 { on = 1 } on { print } on && /\{\}$/ { exit }' "$1/sph/ChFsiFluidSystemSPH.cpp"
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
#include "$1/tdpf/ChFsiTdpfTypes.h"
namespace chrono {
namespace fsi {
namespace tdpf {
inline const char* name(ChTdpfRadiationMethod m) { return m == ChTdpfRadiationMethod::STATE_SPACE ? "STATE_SPACE" : "RIRF_CONVOLUTION"; }
inline const char* name(ChTdpfExcitationMethod m) {
    return m == ChTdpfExcitationMethod::IRF_CONVOLUTION ? "IRF_CONVOLUTION" : m == ChTdpfExcitationMethod::FREQUENCY_DOMAIN ? "FREQUENCY_DOMAIN" : "AUTO";
}
inline const char* name(ChTdpfExcitationInterpolation m) { return m == ChTdpfExcitationInterpolation::POLAR ? "POLAR" : "CARTESIAN"; }
inline void dump(Rows& o, const std::string& q, const ChTdpfSeaState& s) {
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
}
inline void dump(Rows& o, const std::string& q, const ChTdpfRadiationKernelProcessing& k) {
    o.t(q + ".smoothing_type", k.smoothing_type);
    o.n(q + ".smoothing_window", k.smoothing_window);
    o.f(q + ".taper_enabled", k.taper_enabled);
    o.n(q + ".taper_start_fraction", k.taper_start_fraction);
    o.n(q + ".taper_end_fraction", k.taper_end_fraction);
    o.n(q + ".taper_final_amplitude", k.taper_final_amplitude);
    o.f(q + ".export_csv", k.export_csv);
}
inline void dump(Rows& o, const std::string& q, const ChTdpfStateSpaceOptions& m) {
    o.n(q + ".max_order", m.max_order);
    o.n(q + ".r2_threshold", m.r2_threshold);
    o.n(q + ".max_hankel_size", m.max_hankel_size);
    o.n(q + ".r2_num_samples", m.r2_num_samples);
}
class ChFsiFluidSystemTDPF : public ChFsiFluidSystem {
  public:
    void SetHydroFilename(const std::string& f) { record().t(Call("SetHydroFilename")["h5_file"], f); }
    void SetHydroReferencePoints(const std::vector<ChVector3d>& v) {
        Call c("SetHydroReferencePoints");
        record().n(c["h5_reference_points.n"], (double)v.size());
        for (size_t i = 0; i < v.size(); i++)
            record().v3(c["h5_reference_points." + std::to_string(i)], v[i]);
    }
    void SetSeaState(const ChTdpfSeaState& s) { dump(record(), Call("SetSeaState")["sea_state"], s); }
    void SetRampDuration(double t) { record().n(Call("SetRampDuration")["ramp_duration"], t); }
    void SetRadiationMethod(ChTdpfRadiationMethod m) { record().t(Call("SetRadiationMethod")["radiation.method"], name(m)); }
    void SetRadiationKernelProcessing(const ChTdpfRadiationKernelProcessing& k) { dump(record(), Call("SetRadiationKernelProcessing")["radiation"], k); }
    void SetStateSpaceOptions(const ChTdpfStateSpaceOptions& m) { dump(record(), Call("SetStateSpaceOptions")["radiation"], m); }
    void SetExcitationMethod(ChTdpfExcitationMethod m) { record().t(Call("SetExcitationMethod")["excitation.method"], name(m)); }
    void SetExcitationInterpolation(ChTdpfExcitationInterpolation m) { record().t(Call("SetExcitationInterpolation")["excitation.interpolation"], name(m)); }
    void SetRadiationTruncationTime(double t) { record().n(Call("SetRadiationTruncationTime")["radiation.truncation_time"], t); }
    void SetExcitationTruncationTime(double t) { record().n(Call("SetExcitationTruncationTime")["excitation.truncation_time"], t); }
    void SetDiagnosticsOutputDir(const std::string& d) { record().t(Call("SetDiagnosticsOutputDir")["diagnostics_output_dir"], d); }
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
    ChFsiSystemTDPF(ChSystem* sys, ChFsiFluidSystemTDPF* fluid) {
        Call c("ChFsiSystemTDPF");
        record().f(c["has_multibody_system"], sys != nullptr);
        record().f(c["has_fluid_system"], fluid != nullptr);
    }
};
}  // namespace tdpf
}  // namespace fsi
}  // namespace chrono
CPP

# The settings of the visualization plugins with their callbacks, cut from the real headers and sources, for a parser
# that is compiled with CHRONO_VSG. The plugins have only the setters that the parsers name.
mkdir -p standin/chrono_vsg standin/chrono_fsi/sph/visualization standin/chrono_fsi/tdpf/visualization
cat > standin/chrono_vsg/ChVisualSystemVSG.h <<'CPP'
#pragma once
#include "chrono/assets/ChColormap.h"
#include "chrono/core/ChVector2.h"
#include "chrono/input_output/ChUtilsYAML.h"
#include "chrono/physics/ChParticleCloud.h"
#include "chrono/physics/ChSystem.h"
namespace chrono {
namespace vsg3d {
class ChVisualSystemVSGPlugin {
  public:
    virtual ~ChVisualSystemVSGPlugin() {}
};
}  // namespace vsg3d
}  // namespace chrono
CPP
local v="$1/sph/visualization/ChSphVisualizationVSG" w="$1/tdpf/visualization/ChTdpfVisualizationVSG"
{
    cat <<'CPP'
#pragma once
#include "chrono_fsi/sph/ChFsiProblemSPH.h"
#include "chrono_vsg/ChVisualSystemVSG.h"
namespace chrono {
namespace fsi {
namespace sph {
struct Real3 {
    double x, y, z;
};
inline Real3 ToReal3(const ChVector3d& v) { return {v.x(), v.y(), v.z()}; }
inline ChVector3d ToChVector(const Real3& v) { return ChVector3d(v.x, v.y, v.z); }
inline double dot(const Real3& a, const Real3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double length(const Real3& a) { return std::sqrt(dot(a, a)); }
class ChSphVisualizationVSG : public vsg3d::ChVisualSystemVSGPlugin {
  public:
    template <class S>
    explicit ChSphVisualizationVSG(S*) {}
    const ChColormap& GetColormap() const { throw std::runtime_error("no colormap"); }
CPP
    sed -n '/^    class CH_FSI_API ParticleColorCallback /,/^    };/p; /^    class CH_FSI_API MarkerVisibilityCallback /,/^    };/p; /^    struct CH_FSI_API Settings {/,/^    };/p' "$v.h"
    cat <<'CPP'
    void EnableFluidMarkers(bool) {}
    void EnableBoundaryMarkers(bool) {}
    void EnableRigidBodyMarkers(bool) {}
    void SetSPHColorCallback(std::shared_ptr<ParticleColorCallback>, ChColormap::Type) {}
    void SetSPHVisibilityCallback(std::shared_ptr<MarkerVisibilityCallback>) {}
    void SetBCEVisibilityCallback(std::shared_ptr<MarkerVisibilityCallback>) {}
};
CPP
    sed -n '/^class CH_FSI_API MarkerPlanesVisibilityCallback /,$p' "$v.h"
} > standin/chrono_fsi/sph/visualization/ChSphVisualizationVSG.h
{
    cat <<'CPP'
#pragma once
#include "chrono_fsi/tdpf/ChFsiSystemTDPF.h"
#include "chrono_vsg/ChVisualSystemVSG.h"
namespace chrono {
namespace fsi {
namespace tdpf {
class ChTdpfVisualizationVSG : public vsg3d::ChVisualSystemVSGPlugin {
  public:
    template <class S>
    explicit ChTdpfVisualizationVSG(S*) {}
CPP
    sed -n '/^    enum class ColorMode /p; /^    static std::string GetWaveMeshColorModeAsString/p; /^    struct CH_FSI_API Settings {/,/^    };/p' "$w.h"
    cat <<'CPP'
    void SetWaveMeshVisibility(bool) {}
    void SetWaveMeshColormap(ChColormap::Type, float) {}
    void SetWaveMeshColorMode(ColorMode, const ChVector2d&) {}
    void SetWaveMeshUpdateFrequency(double) {}
};
}  // namespace tdpf
}  // namespace fsi
}  // namespace chrono
CPP
} > standin/chrono_fsi/tdpf/visualization/ChTdpfVisualizationVSG.h
{
    printf '#include <cassert>\n#include <iostream>\n#include "chrono/utils/ChUtils.h"\n#include "chrono_fsi/sph/visualization/ChSphVisualizationVSG.h"\n'
    printf 'using std::cout;\nusing std::endl;\nnamespace chrono {\nnamespace fsi {\nnamespace sph {\n'
    grep '^ChFsiFluidSystemSPH::SplashsurfParameters::' "$1/sph/ChFsiFluidSystemSPH.cpp"
    sed -n '/^MarkerPlanesVisibilityCallback::MarkerPlanesVisibilityCallback(/,$p' "$v.cpp"
} > sph_visual_standin.cpp
{
    printf '#include <iostream>\n#include "chrono/utils/ChUtils.h"\n#include "chrono_fsi/tdpf/visualization/ChTdpfVisualizationVSG.h"\n'
    printf 'using std::cout;\nusing std::endl;\nnamespace chrono {\nnamespace fsi {\nnamespace tdpf {\n'
    printf 'std::string ChTdpfVisualizationVSG::GetWaveMeshColorModeAsString(ColorMode) { return ""; }\n'
    sed -n '/^ChTdpfVisualizationVSG::Settings::Settings()/,$p' "$w.cpp"
} > tdpf_visual_standin.cpp
grep -q '^ChFsiFluidSystemSPH::SplashsurfParameters' sph_visual_standin.cpp
cat > standin/visual_rows.h <<'CPP'
#pragma once
#include "chrono/utils/ChUtils.h"
#include "fluid_rows.h"
#ifdef CHRONO_VSG
#include "chrono_fsi/sph/visualization/ChSphVisualizationVSG.h"
inline void planes(Rows& o, const std::string& p, const std::shared_ptr<chrono::fsi::sph::ChSphVisualizationVSG::MarkerVisibilityCallback>& c) {
    auto v = std::dynamic_pointer_cast<chrono::fsi::sph::MarkerPlanesVisibilityCallback>(c);
    o.f(p, v != nullptr);
    if (!v)
        return;
    o.t(p + ".mode", v->m_mode == chrono::fsi::sph::MarkerPlanesVisibilityCallback::Mode::ANY ? "ANY" : "ALL");
    o.n(p + ".planes.n", (double)v->m_planes.size());
    for (size_t i = 0; i < v->m_planes.size(); i++) {
        o.v3(p + ".planes." + std::to_string(i) + ".point", v->m_planes[i].point);
        o.v3(p + ".planes." + std::to_string(i) + ".normal", v->m_planes[i].normal);
    }
}

inline const char* map_name(chrono::ChColormap::Type t) {
    static const char* names[] = {"BLACK_BODY", "BLUE", "BROWN", "COPPER", "FAST", "INFERNO", "JET", "KINDLMANN", "PLASMA", "RED_BLUE", "REGOLITH", "VIRIDIS"};
    return names[(int)t];
}

inline void dump(Rows& o, const std::string& p, const chrono::fsi::sph::ChSphVisualizationVSG::Settings& s) {
    o.f(p + ".sph_markers", s.sph_markers);
    o.f(p + ".bndry_bce_markers", s.bndry_bce_markers);
    o.f(p + ".rigid_bce_markers", s.rigid_bce_markers);
    o.f(p + ".flex_bce_markers", s.flex_bce_markers);
    o.f(p + ".active_boxes", s.active_boxes);
    o.t(p + ".color_map", map_name(s.colormap));
    auto c = s.color_callback;
    o.t(p + ".color_type", c ? chrono::ChToUpper(c->GetTile()) : "NONE");
    if (c) {
        o.n(p + ".color_range.x", c->GetDataRange().x());
        o.n(p + ".color_range.y", c->GetDataRange().y());
        o.f(p + ".bimodal", c->IsBimodal());
        if (auto h = std::dynamic_pointer_cast<chrono::fsi::sph::ParticleHeightColorCallback>(c))
            o.v3(p + ".color_up", chrono::fsi::sph::ToChVector(h->GetUpVector()));
    }
    planes(o, p + ".visibility_sph", s.visibility_callback_sph);
    planes(o, p + ".visibility_bce", s.visibility_callback_bce);
    o.f(p + ".splashsurf", s.use_splashsurf);
    if (s.use_splashsurf) {
        const auto& r = s.splashsurf_params;
        o.n(p + ".splashsurf.smoothing_length", r.smoothing_length);
        o.n(p + ".splashsurf.cube_size", r.cube_size);
        o.n(p + ".splashsurf.surface_threshold", r.surface_threshold);
    }
}
#endif
CPP
}
