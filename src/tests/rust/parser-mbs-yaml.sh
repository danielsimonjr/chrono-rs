#!/usr/bin/env bash
# Usage: bash parser-mbs-yaml.sh BUILD OUT (Chrono_core with FEA)
# Loads every multibody YAML file of data/yaml/mbs and data/yaml/fea, and the
# synthetic files of rust/tests, with the real ChParserMbsYAML, and the FSI wrappers of
# data/yaml/fsi with the ChParserFsiYAML readers, and writes the
# parsed members of the parser as rows of
#   file,path,value
# to OUT/parser-mbs-yaml.csv. Numbers have 17 significant digits. A file that the
# C++ parser rejects has one row "error". The members are private, so the
# reference includes the parser header with private and protected made public.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-mbs-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
flags=(-std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen")
cd "$tmp"
cat > reference.cpp <<'CPP'
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#define private public
#define protected public
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono_parsers/yaml/ChParserVehicleYAML.h"
#include "chrono_parsers/yaml/ChParserWheelRigYAML.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/utils/ChForceFunctors.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionRepeat.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/fea/ChBeamSectionCableANCF.h"
#undef private
#undef protected
#include "fsi_standin.h"

using namespace chrono;
using namespace chrono::parsers;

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
    void q(const std::string& p, const ChQuaterniond& v) {
        n(p + ".w", v.e0());
        n(p + ".x", v.e1());
        n(p + ".y", v.e2());
        n(p + ".z", v.e3());
    }
    void frame(const std::string& p, const ChFramed& v) {
        v3(p + ".pos", v.GetPos());
        q(p + ".rot", v.GetRot());
    }
    void color(const std::string& p, const ChColor& c) {
        n(p + ".color.r", c.R);
        n(p + ".color.g", c.G);
        n(p + ".color.b", c.B);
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
    void list(const std::string& p, const std::vector<double>& v) {
        n(p + ".n", (double)v.size());
        for (size_t i = 0; i < v.size(); i++)
            n(p + "." + std::to_string(i), v[i]);
    }
};

static void function(Rows& o, const std::string& p, const std::shared_ptr<ChFunction>& f) {
    if (auto c = std::dynamic_pointer_cast<ChFunctionConst>(f)) {
        o.t(p + ".type", "CONSTANT");
        o.n(p + ".value", c->GetConstant());
    } else if (auto c = std::dynamic_pointer_cast<ChFunctionPoly>(f)) {
        o.t(p + ".type", "POLYNOMIAL");
        o.list(p + ".coefficients", c->GetCoefficients());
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
    } else if (std::dynamic_pointer_cast<ChFunctionSetpoint>(f)) {
        o.t(p + ".type", "SETPOINT");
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

static void geometry(Rows& o, const std::string& p, const utils::ChBodyGeometry& g) {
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

static void spring(Rows& o, const std::string& p, const char* type, const utils::SpringForce& s) {
    o.t(p + ".force.type", type);
    o.n(p + ".force.preload", s.m_P);
    o.f(p + ".force.stops", s.m_stops);
    if (s.m_stops) {
        o.n(p + ".force.min_length", s.m_min_length);
        o.n(p + ".force.max_length", s.m_max_length);
    }
}

static void tsda_force(Rows& o, const std::string& p, const std::shared_ptr<ChLinkTSDA::ForceFunctor>& force) {
    o.f(p + ".has_force", force != nullptr);
    if (!force)
        return;
    if (auto f = std::dynamic_pointer_cast<utils::LinearSpringForce>(force)) {
        spring(o, p, "LinearSpring", *f);
        o.n(p + ".force.k", f->m_k);
    } else if (auto f = std::dynamic_pointer_cast<utils::NonlinearSpringForce>(force)) {
        spring(o, p, "NonlinearSpring", *f);
        o.pairs(p + ".force.spring", f->m_mapK.GetTable());
    } else if (auto f = std::dynamic_pointer_cast<utils::LinearDamperForce>(force)) {
        o.t(p + ".force.type", "LinearDamper");
        o.n(p + ".force.c", f->m_c);
    } else if (auto f = std::dynamic_pointer_cast<utils::DegressiveDamperForce>(force)) {
        o.t(p + ".force.type", "DegressiveDamper");
        o.n(p + ".force.c", f->m_c_compression);
        o.n(p + ".force.compression", f->m_degr_compression);
        o.n(p + ".force.expansion", f->m_degr_expansion);
        if (f->m_c_expansion != f->m_c_compression)
            o.t(p + ".force.c_expansion_differs", "1");
    } else if (auto f = std::dynamic_pointer_cast<utils::NonlinearDamperForce>(force)) {
        o.t(p + ".force.type", "NonlinearDamper");
        o.pairs(p + ".force.damper", f->m_mapC.GetTable());
    } else if (auto f = std::dynamic_pointer_cast<utils::LinearSpringDamperForce>(force)) {
        spring(o, p, "LinearSpringDamper", *f);
        o.n(p + ".force.k", f->m_k);
        o.n(p + ".force.c", f->m_c);
    } else if (auto f = std::dynamic_pointer_cast<utils::NonlinearSpringDamperForce>(force)) {
        spring(o, p, "NonlinearSpringDamper", *f);
        o.pairs(p + ".force.spring", f->m_mapK.GetTable());
        o.pairs(p + ".force.damper", f->m_mapC.GetTable());
    } else if (auto f = std::dynamic_pointer_cast<utils::MapSpringDamperForce>(force)) {
        spring(o, p, "MapSpringDamper", *f);
        o.list(p + ".force.deformation", f->m_defs);
        o.n(p + ".force.rows", (double)f->m_data.rows());
        for (int i = 0; i < f->m_data.rows(); i++) {
            std::vector<double> row{f->m_vels[i]};
            for (int j = 0; j < f->m_data.cols(); j++)
                row.push_back(f->m_data(i, j));
            o.list(p + ".force.row." + std::to_string(i), row);
        }
    } else {
        o.t(p + ".force.type", "UNKNOWN");
    }
}

static void rsda_torque(Rows& o, const std::string& p, const std::shared_ptr<ChLinkRSDA::TorqueFunctor>& torque) {
    o.f(p + ".has_torque", torque != nullptr);
    if (!torque)
        return;
    auto type = [&](const char* name) { o.t(p + ".torque.type", name); };
    if (auto f = std::dynamic_pointer_cast<utils::LinearSpringTorque>(torque)) {
        type("LinearSpringTorque");
        o.n(p + ".torque.k", f->m_k);
        o.n(p + ".torque.preload", f->m_P);
    } else if (auto f = std::dynamic_pointer_cast<utils::NonlinearSpringTorque>(torque)) {
        type("NonlinearSpringTorque");
        o.n(p + ".torque.preload", f->m_P);
        o.pairs(p + ".torque.spring", f->m_mapK.GetTable());
    } else if (auto f = std::dynamic_pointer_cast<utils::LinearDamperTorque>(torque)) {
        type("LinearDamperTorque");
        o.n(p + ".torque.c", f->m_c);
    } else if (auto f = std::dynamic_pointer_cast<utils::NonlinearDamperTorque>(torque)) {
        type("NonlinearDamperTorque");
        o.pairs(p + ".torque.damper", f->m_mapC.GetTable());
    } else if (auto f = std::dynamic_pointer_cast<utils::LinearSpringDamperTorque>(torque)) {
        type("LinearSpringDamperTorque");
        o.n(p + ".torque.k", f->m_k);
        o.n(p + ".torque.c", f->m_c);
        o.n(p + ".torque.preload", f->m_P);
    } else if (auto f = std::dynamic_pointer_cast<utils::NonlinearSpringDamperTorque>(torque)) {
        type("NonlinearSpringDamperTorque");
        o.n(p + ".torque.preload", f->m_P);
        o.pairs(p + ".torque.spring", f->m_mapK.GetTable());
        o.pairs(p + ".torque.damper", f->m_mapC.GetTable());
    } else {
        o.t(p + ".torque.type", "UNKNOWN");
    }
}

template <class T>
static std::map<std::string, const T*> sorted(const std::unordered_map<std::string, T>& m) {
    std::map<std::string, const T*> s;
    for (auto& kv : m)
        s[kv.first] = &kv.second;
    return s;
}

static const char* solver_name(ChSolver::Type t) {
    switch (t) {
        case ChSolver::Type::BARZILAIBORWEIN: return "BARZILAI_BORWEIN";
        case ChSolver::Type::PSOR: return "PSOR";
        case ChSolver::Type::APGD: return "APGD";
        case ChSolver::Type::MINRES: return "MINRES";
        case ChSolver::Type::GMRES: return "GMRES";
        case ChSolver::Type::BICGSTAB: return "BICGSTAB";
        case ChSolver::Type::PARDISO_MKL: return "PARDISO";
        case ChSolver::Type::MUMPS: return "MUMPS";
        case ChSolver::Type::SPARSE_LU: return "SPARSE_LU";
        case ChSolver::Type::SPARSE_QR: return "SPARSE_QR";
        default: return "OTHER";
    }
}

static const char* integrator_name(ChTimestepper::Type t) {
    switch (t) {
        case ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED: return "EULER_IMPLICIT_LINEARIZED";
        case ChTimestepper::Type::EULER_IMPLICIT_PROJECTED: return "EULER_IMPLICIT_PROJECTED";
        case ChTimestepper::Type::EULER_IMPLICIT: return "EULER_IMPLICIT";
        case ChTimestepper::Type::HHT: return "HHT";
        default: return "OTHER";
    }
}

static void load(Rows& o, const std::string& p, const ChParserMbsYAML::BodyLoadParams& l) {
    o.n(p + ".type", (int)l.type);
    o.t(p + ".body", l.body);
    o.f(p + ".local_load", l.local_load);
    o.f(p + ".local_point", l.local_point);
    o.v3(p + ".value", l.value);
    o.v3(p + ".point", l.point);
    o.f(p + ".has_modulation", l.modulation != nullptr);
    if (l.modulation)
        function(o, p + ".modulation", l.modulation);
}

static void dump(Rows& o, const ChParserMbsYAML& d, bool sim_loaded, bool model_loaded, bool solver_loaded) {
    if (sim_loaded) {
        o.t("vis_type", utils::ChBodyGeometry::GetVisualizationTypeAsString(d.m_vis_type));
        const auto& v = d.m_vis_settings;
        o.f("visual.render", v.render);
        o.n("visual.render_fps", v.render_fps);
        o.t("visual.camera_vertical", v.camera_vertical == CameraVerticalDir::Y ? "Y" : "Z");
        o.v3("visual.camera_location", v.camera_location);
        o.v3("visual.camera_target", v.camera_target);
        o.f("visual.enable_shadows", v.enable_shadows);
        o.f("visual.write_images", v.write_images);
        o.t("visual.image_type", v.image_type);
        const auto& u = d.m_output_settings;
        o.t("output.format", u.format == ChOutput::Format::ASCII ? "ASCII" : u.format == ChOutput::Format::HDF5 ? "HDF5" : "NONE");
        o.t("output.mode", u.mode == ChOutput::Mode::SERIES ? "SERIES" : "FRAMES");
        o.n("output.fps", u.fps);
        o.f("sim.has_frame_acceleration", d.m_frame_acc != nullptr);
        if (d.m_frame_acc) {
            o.v3("sim.frame_acceleration.direction", d.m_frame_acc_dir);
            function(o, "sim.frame_acceleration.function", d.m_frame_acc);
        }
    }
    const auto& s = d.m_sim;
    if (sim_loaded) {
        o.v3("sim.gravity", s.gravity);
        o.n("sim.threads.chrono", s.num_threads_chrono);
        o.n("sim.threads.collision", s.num_threads_collision);
        o.n("sim.threads.eigen", s.num_threads_eigen);
        o.n("sim.threads.pardiso", s.num_threads_pardiso);
        o.n("sim.end_time", s.end_time);
        o.f("sim.enforce_realtime", s.enforce_realtime);
    }
    if (solver_loaded) {
        o.t("sim.contact_method", s.contact_method == ChContactMethod::SMC ? "SMC" : "NSC");
        const auto& g = s.solver;
        o.t("sim.solver.type", solver_name(g.type));
        o.f("sim.solver.lock_sparsity_pattern", g.lock_sparsity_pattern);
        o.f("sim.solver.use_sparsity_pattern_learner", g.use_sparsity_pattern_learner);
        o.n("sim.solver.tolerance", g.tolerance);
        o.f("sim.solver.enable_diagonal_preconditioner", g.enable_diagonal_preconditioner);
        o.n("sim.solver.max_iterations", g.max_iterations);
        o.n("sim.solver.overrelaxation_factor", g.overrelaxation_factor);
        o.n("sim.solver.sharpness_factor", g.sharpness_factor);
        o.f("sim.solver.warm_start", g.warm_start);
        const auto& i = s.integrator;
        o.t("sim.integrator.type", integrator_name(i.type));
        o.n("sim.integrator.time_step", i.time_step);
        o.n("sim.integrator.rtol", i.rtol);
        o.n("sim.integrator.atol_states", i.atol_states);
        o.n("sim.integrator.atol_multipliers", i.atol_multipliers);
        o.n("sim.integrator.max_iterations", i.max_iterations);
        o.f("sim.integrator.use_stepsize_control", i.use_stepsize_control);
        o.f("sim.integrator.use_modified_newton", i.use_modified_newton);
    }
    if (!model_loaded)
        return;
    o.t("name", d.m_name);
    o.f("use_degrees", d.m_use_degrees);
    o.f("files.relative", d.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t("files.root", d.m_file_handler.m_relative_path);
    for (auto& kv : sorted(d.m_body_params)) {
        auto p = "body." + kv.first;
        const auto& b = *kv.second;
        o.v3(p + ".pos", b.pos);
        o.q(p + ".rot", b.rot);
        o.v3(p + ".lin_vel", b.lin_vel);
        o.v3(p + ".ang_vel", b.ang_vel);
        o.f(p + ".fixed", b.is_fixed);
        o.n(p + ".mass", b.mass);
        o.frame(p + ".com", b.com);
        o.v3(p + ".moments", b.inertia_moments);
        o.v3(p + ".products", b.inertia_products);
        geometry(o, p + ".geometry", *b.geometry);
    }
    for (auto& kv : sorted(d.m_joint_params)) {
        auto p = "joint." + kv.first;
        const auto& j = *kv.second;
        o.n(p + ".type", (int)j.type);
        o.t(p + ".body1", j.body1);
        o.t(p + ".body2", j.body2);
        o.frame(p + ".frame", j.frame);
        o.f(p + ".kinematic", j.is_kinematic);
        o.f(p + ".has_bushing", j.bdata != nullptr);
        if (j.bdata) {
            o.n(p + ".bushing.k_lin", j.bdata->K_lin);
            o.n(p + ".bushing.d_lin", j.bdata->D_lin);
            o.n(p + ".bushing.k_rot", j.bdata->K_rot);
            o.n(p + ".bushing.d_rot", j.bdata->D_rot);
            o.n(p + ".bushing.k_lin_dof", j.bdata->K_lin_dof);
            o.n(p + ".bushing.d_lin_dof", j.bdata->D_lin_dof);
            o.n(p + ".bushing.k_rot_dof", j.bdata->K_rot_dof);
            o.n(p + ".bushing.d_rot_dof", j.bdata->D_rot_dof);
        }
    }
    for (auto& kv : sorted(d.m_distcnstr_params)) {
        auto p = "constraint." + kv.first;
        o.t(p + ".body1", kv.second->body1);
        o.t(p + ".body2", kv.second->body2);
        o.v3(p + ".point1", kv.second->point1);
        o.v3(p + ".point2", kv.second->point2);
    }
    for (auto& kv : sorted(d.m_tsda_params)) {
        auto p = "tsda." + kv.first;
        const auto& t = *kv.second;
        o.t(p + ".body1", t.body1);
        o.t(p + ".body2", t.body2);
        o.v3(p + ".point1", t.point1);
        o.v3(p + ".point2", t.point2);
        o.n(p + ".free_length", t.free_length);
        tsda_force(o, p, t.force);
        o.f(p + ".vis_segment", t.geometry->vis_segment != nullptr);
        o.f(p + ".vis_spring", t.geometry->vis_spring != nullptr);
        if (t.geometry->vis_spring) {
            o.n(p + ".vis_spring.radius", t.geometry->vis_spring->radius);
            o.n(p + ".vis_spring.resolution", t.geometry->vis_spring->resolution);
            o.n(p + ".vis_spring.turns", t.geometry->vis_spring->turns);
        }
    }
    for (auto& kv : sorted(d.m_rsda_params)) {
        auto p = "rsda." + kv.first;
        const auto& r = *kv.second;
        o.t(p + ".body1", r.body1);
        o.t(p + ".body2", r.body2);
        o.v3(p + ".pos", r.pos);
        o.v3(p + ".axis", r.axis);
        o.n(p + ".free_angle", r.free_angle);
        rsda_torque(o, p, r.torque);
    }
    for (auto& kv : sorted(d.m_bodyload_params))
        load(o, "bodyload." + kv.first, *kv.second);
    for (auto& kv : sorted(d.m_load_controller_params))
        load(o, "loadcontroller." + kv.first, *kv.second);
    for (auto& kv : sorted(d.m_motor_params)) {
        auto p = "motor." + kv.first;
        const auto& m = *kv.second;
        o.n(p + ".type", (int)m.type);
        o.n(p + ".guide", (int)m.guide);
        o.n(p + ".spindle", (int)m.spindle);
        o.t(p + ".body1", m.body1);
        o.t(p + ".body2", m.body2);
        o.v3(p + ".pos", m.pos);
        o.v3(p + ".axis", m.axis);
        o.n(p + ".actuation", (int)m.actuation_type);
        function(o, p + ".function", m.actuation_function);
        o.f(p + ".has_controller", m.has_controller);
    }
    for (size_t i = 0; i < d.m_beam_sections.size(); i++) {
        auto s = std::dynamic_pointer_cast<fea::ChBeamSectionCableANCF>(d.m_beam_sections[i]);
        auto p = "section." + std::to_string(i);
        o.n(p + ".area", s->GetArea());
        o.n(p + ".inertia", s->GetInertia());
        o.n(p + ".young_modulus", s->GetYoungModulus());
        o.n(p + ".density", s->GetDensity());
        o.n(p + ".rayleigh_damping", s->GetRayleighDamping());
    }
    for (auto& kv : sorted(d.m_beam_params)) {
        auto p = "beam." + kv.first;
        const auto& b = *kv.second;
        o.n(p + ".type", (int)b.type);
        o.v3(p + ".start", b.start);
        o.v3(p + ".end", b.end);
        o.v3(p + ".up", b.up);
        o.n(p + ".num_elements", b.num_elements);
        const auto& v = b.visualization;
        o.n(p + ".visualization.data_type", (int)v.data_type);
        o.n(p + ".visualization.colormap", (int)v.colormap);
        o.n(p + ".visualization.data_range.0", v.data_range.x());
        o.n(p + ".visualization.data_range.1", v.data_range.y());
        o.f(p + ".visualization.smooth_faces", v.smooth_faces);
        o.f(p + ".visualization.wireframe", v.wireframe);
        o.n(p + ".visualization.glyph_type", (int)v.glyph_type);
        o.n(p + ".visualization.glyph_size", v.glyph_size);
        o.color(p + ".visualization.glyph", v.glyph_color);
        o.f(p + ".output_all_nodes", b.output_all_nodes);
        o.n(p + ".output_nodes.n", (double)b.output_nodes.size());
        for (size_t i = 0; i < b.output_nodes.size(); i++)
            o.n(p + ".output_nodes." + std::to_string(i), b.output_nodes[i]);
        double section = -1;
        for (size_t i = 0; i < d.m_beam_sections.size(); i++)
            if (d.m_beam_sections[i] == b.section) {
                section = (double)i;
                break;
            }
        o.n(p + ".section", section);
    }
    for (auto& kv : sorted(d.m_fea_constraint_params)) {
        auto p = "feaconstraint." + kv.first;
        const auto& c = *kv.second;
        o.n(p + ".type", (int)c.type);
        o.t(p + ".node1", c.node1.first + ":" + std::to_string(c.node1.second));
        if (c.type == ChParserMbsYAML::FEAConstraintType::NODE_NODE)
            o.t(p + ".node2", c.node2.first + ":" + std::to_string(c.node2.second));
        else
            o.t(p + ".body", c.body);
        if (c.type == ChParserMbsYAML::FEAConstraintType::NODESLOPE_FRAME)
            o.v3(p + ".direction", c.direction);
    }
}

static void rig_function(Rows& o, const std::string& p, const std::shared_ptr<ChFunction>& f) {
    if (auto op = std::dynamic_pointer_cast<ChFunctionOperator>(f)) {
        function(o, p, op->GetFirstOperandFunction());
        o.n(p + ".scale", std::static_pointer_cast<ChFunctionConst>(op->GetSecondOperandFunction())->GetConstant());
    } else {
        function(o, p, f);
        o.n(p + ".scale", 1);
    }
}

static void flatten(const std::string& prefix, const YAML::Node& n, std::vector<std::pair<std::string, std::string>>& out) {
    for (auto it = n.begin(); it != n.end(); ++it) {
        auto key = it->first.as<std::string>();
        if (it->second.IsScalar())
            out.push_back({prefix + key, it->second.Scalar()});
        else
            flatten(prefix + key + ".", it->second, out);
    }
}

static void dump_vehicle(Rows& o, const ChParserVehicleYAML& v) {
    dump(o, v, true, false, true);
    o.t("vehicle.name", v.m_name);
    o.f("vehicle.use_degrees", v.m_use_degrees);
    o.f("vehicle.files.relative", v.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t("vehicle.files.root", v.m_file_handler.m_relative_path);
    o.t("vehicle.type", v.GetVehicleTypeAsString());
    o.t("vehicle.vehicle_json", v.m_vehicle_json);
    o.t("vehicle.engine_json", v.m_engine_json);
    o.t("vehicle.transmission_json", v.m_transmission_json);
    o.t("vehicle.tire_json", v.m_tire_json);
    o.t("vehicle.terrain_json", v.m_terrain_json);
    o.v3("vehicle.init_position", v.m_init_position);
    o.n("vehicle.init_yaw", v.m_init_yaw);
    o.v3("vehicle.chassis_point", v.m_chassis_point);
    o.n("vehicle.chase_distance", v.m_chase_distance);
    o.n("vehicle.chase_height", v.m_chase_height);
}

static void dump_rig(Rows& o, const ChParserWheelRigYAML& v) {
    using T = vehicle::ChWheelTestRig::TerrainType;
    dump(o, v, true, false, true);
    o.t("rig.name", v.m_name);
    o.f("rig.files.relative", v.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t("rig.files.root", v.m_file_handler.m_relative_path);
    o.f("rig.custom", v.m_custom);
    o.t("rig.assembly", v.m_assembly_name);
    std::vector<std::pair<std::string, std::string>> params;
    if (v.m_assembly_params.IsDefined() && v.m_assembly_params.IsMap())
        flatten("", v.m_assembly_params, params);
    o.n("rig.parameters.n", (double)params.size());
    for (auto& kv : params)
        o.t("rig.parameters." + kv.first, kv.second);
    o.t("rig.wheel_json", v.m_wheel_json);
    o.t("rig.tire_json", v.m_tire_json);
    o.t("rig.suspension_json", v.m_suspension_json);
    o.f("rig.set_collision_type", v.m_set_collision_type);
    o.n("rig.collision_type", (double)(int)v.m_collision_type);
    o.n("rig.normal_load", v.m_normal_load);
    o.n("rig.camber_angle", v.m_camber_angle);
    o.t("rig.terrain", v.m_terrain_type == T::SCM ? "SCM" : v.m_terrain_type == T::RIGID ? "RIGID" : v.m_terrain_type == T::GRANULAR ? "GRANULAR" : "NONE");
    o.n("rig.patch.length", v.m_patch_size.length);
    o.n("rig.patch.width", v.m_patch_size.width);
    o.n("rig.patch.depth", v.m_patch_size.depth);
    o.n("rig.rigid.friction", v.m_params_rigid.mu);
    o.n("rig.rigid.restitution", v.m_params_rigid.cr);
    o.n("rig.rigid.young_modulus", v.m_params_rigid.Y);
    o.n("rig.scm.bekker_kphi", v.m_params_scm.Bekker_Kphi);
    o.n("rig.scm.bekker_kc", v.m_params_scm.Bekker_Kc);
    o.n("rig.scm.bekker_n", v.m_params_scm.Bekker_n);
    o.n("rig.scm.mohr_cohesion", v.m_params_scm.Mohr_cohesion);
    o.n("rig.scm.mohr_friction", v.m_params_scm.Mohr_friction);
    o.n("rig.scm.janosi_shear", v.m_params_scm.Janosi_shear);
    o.n("rig.scm.grid_spacing", v.m_params_scm.grid_spacing);
    o.f("rig.scm.visualize_mesh", v.m_params_scm.vis_mesh);
    o.n("rig.granular.radius", v.m_params_granular.radius);
    o.n("rig.granular.density", v.m_params_granular.density);
    o.n("rig.granular.friction", v.m_params_granular.friction);
    o.n("rig.granular.cohesion", v.m_params_granular.cohesion);
    o.n("rig.granular.young_modulus", v.m_params_granular.Young_modulus);
    o.f("rig.test.degrees", v.m_test_degrees);
    o.t("rig.test.mode", v.m_mode == vehicle::ChWheelTestRig::Mode::SUSPEND ? "SUSPEND" : v.m_mode == vehicle::ChWheelTestRig::Mode::DROP ? "DROP" : "TEST");
    o.n("rig.test.drop_speed", v.m_drop_speed);
    o.n("rig.test.time_delay", v.m_time_delay);
    o.n("rig.test.settling_time", v.m_settling_time);
    auto fun = [&](const char* key, const std::shared_ptr<ChFunction>& f) {
        std::string p = std::string("rig.test.") + key;
        o.f(p + ".present", f != nullptr);
        if (f)
            rig_function(o, p, f);
    };
    fun("long_speed", v.m_long_speed_fun);
    fun("ang_speed", v.m_ang_speed_fun);
    fun("slip_angle", v.m_slip_angle_fun);
    o.t("rig.test.steering.input", v.m_steering_input == ChParserWheelRigYAML::SteeringInput::ANGLE ? "ANGLE" : v.m_steering_input == ChParserWheelRigYAML::SteeringInput::ACTUATOR ? "ACTUATOR" : "NONE");
    o.f("rig.test.steering.present", v.m_steering_fun != nullptr);
    if (v.m_steering_fun)
        rig_function(o, "rig.test.steering.function", v.m_steering_fun);
    o.f("rig.test.steering.feedback", v.m_steering_feedback);
    o.n("rig.test.steering.time_constant", v.m_steering_time_constant);
    o.f("rig.test.long_slip.present", v.m_long_slip);
    o.n("rig.test.long_slip.value", v.m_long_slip_value);
    o.n("rig.test.long_slip.base_speed", v.m_long_slip_base_speed);
    o.t("rig.active_domain", v.m_active_domain == ChParserWheelRigYAML::ActiveDomain::AUTO ? "AUTO" : v.m_active_domain == ChParserWheelRigYAML::ActiveDomain::BOX ? "BOX" : "NONE");
    o.v3("rig.active_domain_size", v.m_active_domain_size);
    o.n("rig.step", v.m_rig_step);
    o.f("rig.stop_at_patch_end", v.m_stop_at_patch_end);
    o.v3("rig.camera_offset", v.m_camera_offset);
    o.v3("rig.camera_target_offset", v.m_camera_target_offset);
    o.t("rig.plots.output", v.m_plot_output == ChParserWheelRigYAML::PlotOutput::WINDOW ? "WINDOW" : v.m_plot_output == ChParserWheelRigYAML::PlotOutput::PNG ? "PNG" : "PDF");
    o.f("rig.plots.measuring_only", v.m_plot_measuring_only);
    o.n("rig.plots.n", (double)v.m_figures.size());
    for (size_t i = 0; i < v.m_figures.size(); i++) {
        const auto& f = v.m_figures[i];
        std::string p = "rig.plots." + std::to_string(i);
        o.t(p + ".x", f.x);
        o.t(p + ".title", f.title);
        o.f(p + ".set_range", f.set_range);
        o.n(p + ".y_min", f.set_range ? f.y_min : 0);
        o.n(p + ".y_max", f.set_range ? f.y_max : 0);
        o.n(p + ".y.n", (double)f.y.size());
        for (size_t j = 0; j < f.y.size(); j++)
            o.t(p + ".y." + std::to_string(j), f.y[j]);
    }
}

static void dump_fsi(Rows& o, const FsiStandIn& d) {
    o.t("fsi.name", d.m_name);
    o.f("fsi.use_degrees", d.m_use_degrees);
    o.f("fsi.files.relative", d.m_file_handler.m_type == ChYamlFileHandler::Type::REL);
    o.t("fsi.files.root", d.m_file_handler.m_relative_path);
    o.t("fsi.mbs.name", d.m_parserMBS->m_name);
    o.t("fsi.fluid_type", d.m_sysCFD_type == CfdStandIn::FluidSystemType::SPH ? "SPH" : "TDPF");
    using M = fsi::NodeDirectionsMode;
    o.t("fsi.node_directions", d.m_node_directions == M::NONE ? "NONE" : d.m_node_directions == M::AVERAGE ? "AVERAGE" : "EXACT");
    for (size_t i = 0; i < d.m_fsi_bodies.size(); i++) {
        std::string p = "fsi.bodies[" + std::to_string(i) + "]";
        o.t(p + ".name", d.m_fsi_bodies[i].name);
        geometry(o, p + ".geometry", *d.m_fsi_bodies[i].geometry);
    }
    for (size_t i = 0; i < d.m_fsi_meshes.size(); i++) {
        std::string p = "fsi.meshes[" + std::to_string(i) + "]";
        const auto& m = d.m_fsi_meshes[i];
        o.t(p + ".name", m.name);
        o.t(p + ".bce_pattern_1D", m.bce_pattern_1D);
        o.t(p + ".bce_pattern_2D", m.bce_pattern_2D);
        o.f(p + ".remove_center", m.remove_center);
        o.f(p + ".check_embedded", m.check_embedded);
    }
    o.n("fsi.sim.step", d.m_sim.step);
    o.n("fsi.sim.end_time", d.m_sim.end_time);
    o.v3("fsi.sim.gravity", d.m_sim.gravity);
    o.f("fsi.sim.has_frame_acceleration", d.m_frame_acc != nullptr);
    if (d.m_frame_acc) {
        o.v3("fsi.sim.frame_acceleration.direction", d.m_frame_acc_dir);
        function(o, "fsi.sim.frame_acceleration.function", d.m_frame_acc);
    }
    const auto& v = d.m_vis_settings;
    o.f("fsi.visual.render", v.render);
    o.n("fsi.visual.render_fps", v.render_fps);
    o.t("fsi.visual.camera_vertical", v.camera_vertical == CameraVerticalDir::Y ? "Y" : "Z");
    o.v3("fsi.visual.camera_location", v.camera_location);
    o.v3("fsi.visual.camera_target", v.camera_target);
    o.f("fsi.visual.enable_shadows", v.enable_shadows);
    o.f("fsi.visual.write_images", v.write_images);
    o.t("fsi.visual.image_type", v.image_type);
    const auto& u = d.m_output_settings;
    o.t("fsi.output.format", u.format == ChOutput::Format::ASCII ? "ASCII" : u.format == ChOutput::Format::HDF5 ? "HDF5" : "NONE");
    o.t("fsi.output.mode", u.mode == ChOutput::Mode::SERIES ? "SERIES" : "FRAMES");
    o.n("fsi.output.fps", u.fps);
}

int main(int argc, char** argv) {
    // argv: output, then triples: kind label file. Kinds: wrapper, model, solver,
    // fsi, vehicle, wheelrig.
    SetChronoDataPath("");
    std::ofstream out(argv[1]);
    for (int a = 2; a + 2 < argc + 0; a += 3) {
        std::string kind = argv[a], label = argv[a + 1], file = argv[a + 2];
        Rows rows;
        try {
            ChParserMbsYAML parser(false);
            if (kind == "fsi") {
                FsiStandIn f;
                f.LoadFile(file);
                dump_fsi(rows, f);
            } else if (kind == "vehicle") {
                ChParserVehicleYAML v(file);
                dump_vehicle(rows, v);
            } else if (kind == "wheelrig") {
                ChParserWheelRigYAML v(file);
                dump_rig(rows, v);
            } else if (kind == "wrapper") {
                parser.LoadFile(file);
                dump(rows, parser, true, true, true);
            } else if (kind == "model") {
                parser.m_file_handler.SetReferenceDirectory(file);
                parser.LoadModelData(YAML::LoadFile(file));
                dump(rows, parser, false, true, false);
            } else {
                parser.LoadSolverData(YAML::LoadFile(file));
                dump(rows, parser, false, false, true);
            }
        } catch (const std::exception& e) {
            rows.r.clear();
            rows.t("error", "1");
        }
        out << std::setprecision(17);
        for (auto& kv : rows.r)
            out << label << ',' << kv.first << ',' << kv.second << '\n';
    }
}
CPP

# ChParserFsiYAML and ChParserCfdYAML include Chrono::FSI headers. The stand-in keeps
# the members that the readers fill, with the FSI enumerations as stand-ins, and
# compiles the reader bodies cut from the parser sources. The SPH and TDPF parsers
# are empty stand-ins: the fluid files are read by their own readers.
cat > fsi_standin.h <<'CPP'
#pragma once
namespace chrono {
namespace fsi {
enum class NodeDirectionsMode { NONE, AVERAGE, EXACT };
}
namespace parsers {
struct CfdStandIn {
    enum class FluidSystemType { SPH, TDPF };
    static FluidSystemType ReadFluidSystemType(const std::string& yaml_filename);
};
struct ChParserSphYAML {
    ChParserSphYAML(const std::string&, bool) {}
};
struct ChParserTdpfYAML {
    ChParserTdpfYAML(const std::string&, bool) {}
};
class FsiStandIn : public ChParserYAML {
  public:
    using ChParserCfdYAML = CfdStandIn;
    struct FsiBody {
        std::string name;
        std::shared_ptr<utils::ChBodyGeometry> geometry;
    };
    struct FsiMesh {
        std::string name;
        std::string bce_pattern_1D;
        std::string bce_pattern_2D;
        bool remove_center;
        bool check_embedded;
    };
    struct SimParams {
        SimParams() : step(0), end_time(-1), gravity({0, 0, -9.8}) {}
        void PrintInfo() const {}
        double step;
        double end_time;
        ChVector3d gravity;
    };
    void LoadFile(const std::string& yaml_filename);
    void LoadFsiData(const YAML::Node& yaml);
    void LoadSimData(const YAML::Node& yaml) override;
    std::shared_ptr<ChParserMbsYAML> m_parserMBS;
    std::shared_ptr<void> m_parserCFD;
    CfdStandIn::FluidSystemType m_sysCFD_type = CfdStandIn::FluidSystemType::SPH;
    std::vector<FsiBody> m_fsi_bodies;
    std::vector<FsiMesh> m_fsi_meshes;
    fsi::NodeDirectionsMode m_node_directions = fsi::NodeDirectionsMode::NONE;
    SimParams m_sim;
};
}  // namespace parsers
}  // namespace chrono
CPP
{
    printf '#include <filesystem>\n#include <iostream>\n#include "chrono/utils/ChUtils.h"\n#include "chrono_parsers/yaml/ChParserMbsYAML.h"\n#include "fsi_standin.h"\n'
    printf '#define CHRONO_FSI_SPH\n#define CHRONO_FSI_TDPF\n#define CHRONO_FEA\nusing std::cout;\nusing std::cerr;\nusing std::endl;\nnamespace chrono {\nnamespace parsers {\n'
    sed -n '/^void ChParserFsiYAML::LoadFile/,/^void ChParserFsiYAML::CreateFsiSystem/p' "$root/src/chrono_parsers/yaml/ChParserFsiYAML.cpp" | sed '$d' | sed 's/ChParserFsiYAML::/FsiStandIn::/g'
    sed -n '/^ChParserCfdYAML::FluidSystemType ChParserCfdYAML::ReadFluidSystemType/,/^}/p' "$root/src/chrono_parsers/yaml/ChParserCfdYAML.cpp" | sed 's/ChParserCfdYAML::/CfdStandIn::/g'
    printf '}  // namespace parsers\n}  // namespace chrono\n'
} > fsi_standin.cpp
grep -q 'FsiStandIn::LoadSimData' fsi_standin.cpp && grep -q 'CfdStandIn::ReadFluidSystemType' fsi_standin.cpp
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -w -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n' > yaml_settings.h
flags+=(-include "$PWD/yaml_settings.h" -I"$PWD")
"$compiler" "${flags[@]}" -c "$root/src/chrono_parsers/yaml/ChParserYAML.cpp"
"$compiler" "${flags[@]}" -c "$root/src/chrono_parsers/yaml/ChParserMbsYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserVehicleYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserWheelRigYAML.cpp" fsi_standin.cpp reference.cpp
"$compiler" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o reference

here="$root/data/yaml"
tests="$(realpath "$(dirname "$0")/../../../rust/tests")"
mkdir run
ln -s "$root/data" data
args=()
add() { args+=("$1" "$2" "$3"); }
add wrapper data/yaml/mbs/mbs.yaml "$here/mbs/mbs.yaml"
add wrapper data/yaml/mbs/mbs_controller.yaml "$here/mbs/mbs_controller.yaml"
add wrapper data/yaml/fea/mbs.yaml "$here/fea/mbs.yaml"
for m in model_slider_crank model_slider_crank_reduced model_motors model_bushing model_cylindrical_joint model_inverted_pendulum_load model_inverted_pendulum_motor; do
    add model "data/yaml/mbs/$m.yaml" "$here/mbs/$m.yaml"
done
for m in model_cables model_beams; do add model "data/yaml/fea/$m.yaml" "$here/fea/$m.yaml"; done
add solver data/yaml/mbs/solver_nonstiff.yaml "$here/mbs/solver_nonstiff.yaml"
add solver data/yaml/mbs/solver_stiff.yaml "$here/mbs/solver_stiff.yaml"
add solver data/yaml/fea/solver.yaml "$here/fea/solver.yaml"
add vehicle data/yaml/vehicle/vehicle.yaml "data/yaml/vehicle/vehicle.yaml"
for w in wheel_rig_rigid wheel_rig_scm wheel_rig_granular wheel_rig_crm viper_wheel_rig_crm wheel_suspension_rig_rigid wheel_suspension_rig_scm wheel_suspension_rig_crm; do
    add wheelrig "data/yaml/vehicle/wheel_rig/$w.yaml" "data/yaml/vehicle/wheel_rig/$w.yaml"
done
for d in baffle_flow cylinder_drop dam_break flexible_cable flexible_cable_shaking_tank sphere_decay sphere_drop sphere_regular_waves wave_tank; do
    add wrapper "data/yaml/fsi/$d/mbs.yaml" "$here/fsi/$d/mbs.yaml"
    add model "data/yaml/fsi/$d/mbs_model.yaml" "$here/fsi/$d/mbs_model.yaml"
    add solver "data/yaml/fsi/$d/mbs_solver.yaml" "$here/fsi/$d/mbs_solver.yaml"
done
for f in baffle_flow/fsi_baffle_flow cylinder_drop/fsi_cylinder_drop dam_break/fsi_dam_break flexible_cable/fsi_flexible_cable_cfd flexible_cable/fsi_flexible_cable_crm flexible_cable_shaking_tank/fsi_flexible_cable_shaking_tank sphere_decay/fsi_sphere_decay sphere_drop/fsi_sphere_drop sphere_regular_waves/fsi_sphere_regular_waves wave_tank/fsi_wave_tank; do
    add fsi "data/yaml/fsi/$f.yaml" "$here/fsi/$f.yaml"
done
# Synthetic files: every entry type, every force law, every function type.
while read -r kind name; do
    [ -n "$kind" ] && add "$kind" "rust/tests/$name" "$tests/$name"
done < "$tests/parser-mbs-yaml.list"
(cd "$root" && "$tmp/reference" "$out/parser-mbs-yaml.csv" "${args[@]}")
test -s "$out/parser-mbs-yaml.csv"
