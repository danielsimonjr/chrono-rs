#!/usr/bin/env bash
set -euo pipefail
# Usage: bash timestepper-user.sh BUILD OUT
# The timesteppers, static analyses and assembly analysis of Chrono on a
# user-made ChIntegrableIIorder: masses on scalar coordinates with springs,
# dampers, sinusoidal loads and constraints, with a dense LU.
# Lines of timestepper-user.csv, by their first field:
#  0: system s, n, masses, the count of links and (i, j or -1, stiffness,
#     cubic, damping), the count of loads and (i, constant, amplitude,
#     angular frequency), the count of constraints and (type, count, terms)
#     with (i, coefficient) terms: type 0 position (offset, rate), 1
#     distance (length, 0), 2 velocity (speed, 0); then x and v at t = 0.
#  1: run r, s, type (index of ChTimestepper::Type; 13 is
#     ChTimestepperExplicitProjected over the semi-implicit Euler method,
#     whose Advance crashes for a system that is not a ChSystem: the
#     generator repeats its lines without the change of the solver), dt,
#     Jacobian update (0 EVERY_ITERATION, 1 EVERY_STEP, 2 NEVER, 3
#     AUTOMATIC), iterations, relative and absolute tolerance, accept
#     terminated steps, step control, penalty stiffness or -1, recovery
#     speed or -1, count of steps; then for each step 1, the time, x, v, a
#     and L of the system, the three counts of the step and the three totals,
#     the terminated solves, the convergence rate, the internal step size and
#     its successes (seven zeros after the first zero for an explicit
#     method), or 0 and the end of the line when Advance throws; then X, V
#     (and A for explicit methods, Newmark and HHT), or Y and dY/dt, and L of
#     the timestepper.
#  2: run r, s, class (0 linear, 1 nonlinear, 2 rheonomic with a callback, 3
#     automatic rheonomic, 4 incremental), iterations, test (0 correction, 1
#     residual), relative, absolute tolerance, load steps, delay (-1 for
#     SetAdaptiveNewtonOFF), growth, damping; then X, L, v and a of the system and its count of steps.
#  3: run r, s, level mask, dt, iterations, relative update, absolute update
#     and residual tolerance, bias interval; the exit flag, GetLastIters, X,
#     V, A, L.
#  4: s, the accelerations of StateGatherDerivative (its velocities are
#     undefined).
# timestepper-user.txt: sections "@@ name" with the verbose text of the runs
# ("1 r", "2 r") and the names of ChTimestepper::Type ("types").
# timestepper-user.json: the record of ChTimestepper::ArchiveOut.
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <Eigen/LU>
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/timestepper/ChAssemblyAnalysis.h"
#include "chrono/timestepper/ChStaticAnalysis.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
using namespace chrono;
using Vec = ChVectorDynamic<>;
struct Link { int i, j; double k, cubic, c; };
struct Load { int i; double constant, amplitude, w; };
struct Row { int type; std::vector<std::pair<int, double>> terms; double a, b; };

struct Network : ChIntegrableIIorder {
    std::vector<double> m;
    std::vector<Link> links;
    std::vector<Load> loads;
    std::vector<Row> rows;
    Vec x, v, a, l;
    double t = 0;
    int steps = 0;
    double scale = 1;
    bool modified = false;
    Eigen::PartialPivLU<Eigen::MatrixXd> lu;
    unsigned int GetNumCoordsPosLevel() override { return m.size(); }
    unsigned int GetNumCoordsVelLevel() override { return m.size(); }
    unsigned int GetNumConstraints() override { return rows.size(); }
    void StateGather(ChState& X, ChStateDelta& V, double& T) override { X = ChState(x, this); V = ChStateDelta(v, this); T = t; }
    void StateScatter(const ChState& X, const ChStateDelta& V, const double T, UpdateFlags) override { x = X; v = V; t = T; }
    void StateGatherAcceleration(ChStateDelta& A) override { A = ChStateDelta(a, this); }
    void StateScatterAcceleration(const ChStateDelta& A) override { a = A; }
    void StateGatherReactions(Vec& L) override { L = l; }
    void StateScatterReactions(const Vec& L) override { l = L; }
    void StateOnEndStep(double) override { steps++; modified = false; }
    bool StateModified() const override { return modified; }
    using ChIntegrableIIorder::StateGather;
    using ChIntegrableIIorder::StateScatter;
    using ChIntegrableIIorder::StateSolveCorrection;
    double c(int r, int i) const {
        double value = 0;
        for (auto& [j, k] : rows[r].terms) if (j == i) value += rows[r].type == 1 ? x(j) / rows[r].a : k;
        return value;
    }
    void LoadResidual_F(Vec& R, const double c) override {
        for (auto& s : links) {
            const double d = x(s.i) - (s.j < 0 ? 0 : x(s.j)), rate = v(s.i) - (s.j < 0 ? 0 : v(s.j));
            const double f = -(s.k * d + s.cubic * d * d * d + s.c * rate);
            R(s.i) += c * f;
            if (s.j >= 0) R(s.j) -= c * f;
        }
        for (auto& p : loads) R(p.i) += c * scale * (p.constant + p.amplitude * std::sin(p.w * t));
    }
    void LoadResidual_Mv(Vec& R, const Vec& w, const double c) override { for (size_t i = 0; i < m.size(); i++) R(i) += c * m[i] * w(i); }
    void LoadResidual_CqL(Vec& R, const Vec& L, const double k) override {
        for (size_t r = 0; r < rows.size(); r++) for (size_t i = 0; i < m.size(); i++) R(i) += k * c(r, i) * L(r);
    }
    void LoadConstraint_C(Vec& Qc, const double k, const double k_vel, const bool clamp, const double limit) override {
        for (size_t r = 0; r < rows.size(); r++) {
            double value = 0;
            for (auto& [j, f] : rows[r].terms) value += rows[r].type == 0 ? f * x(j) : rows[r].type == 1 ? x(j) * x(j) : f * v(j);
            if (rows[r].type == 0) value = k * (value - rows[r].a - rows[r].b * t);
            if (rows[r].type == 1) value = k * ((value - rows[r].a * rows[r].a) / (2 * rows[r].a));
            if (rows[r].type == 2) value = k_vel * (value - rows[r].a);
            if (clamp) value = std::min(std::max(value, -limit), limit);
            Qc(r) += value;
        }
    }
    void LoadConstraint_Ct(Vec& Qc, const double k, const double) override {
        for (size_t r = 0; r < rows.size(); r++) if (rows[r].type == 0) Qc(r) -= k * rows[r].b;
    }
    void LoadConstraint_Cqv(Vec& Qc, const Vec& w, const double k) override {
        for (size_t r = 0; r < rows.size(); r++) for (size_t i = 0; i < m.size(); i++) Qc(r) += k * c(r, i) * w(i);
    }
    bool StateSolveCorrection(ChStateDelta& Dv, Vec& L, const Vec& R, const Vec& Qc, const double c_a, const double c_v, const double c_x, const ChState&,
                              const ChStateDelta&, const double, bool, UpdateFlags, bool setup, bool) override {
        const int n = m.size(), k = rows.size();
        if (setup) {
            Eigen::MatrixXd K = Eigen::MatrixXd::Zero(n + k, n + k);
            for (int i = 0; i < n; i++) K(i, i) = c_a * m[i];
            for (auto& s : links) {
                const double d = x(s.i) - (s.j < 0 ? 0 : x(s.j));
                const double h = -c_x * (s.k + 3 * s.cubic * d * d) - c_v * s.c;
                K(s.i, s.i) += h;
                if (s.j >= 0) { K(s.j, s.j) += h; K(s.i, s.j) -= h; K(s.j, s.i) -= h; }
            }
            for (int r = 0; r < k; r++) for (int i = 0; i < n; i++) K(n + r, i) = K(i, n + r) = c(r, i);
            lu.compute(K);
        }
        Vec b(n + k);
        b << R, -Qc;
        Vec y = lu.solve(b);
        Dv = ChStateDelta(y.head(n), this);
        L = -y.tail(k);
        return true;
    }
};

std::ofstream csv, txt;
void put(const Vec& v) { for (int i = 0; i < v.size(); i++) csv << ',' << v(i); }
struct Capture {
    std::stringstream text;
    std::streambuf *a, *b;
    Capture() : a(std::cout.rdbuf(text.rdbuf())), b(std::cerr.rdbuf(text.rdbuf())) {}
    ~Capture() { std::cout.rdbuf(a); std::cerr.rdbuf(b); }
};

std::unique_ptr<Network> network(int s) {
    auto p = std::make_unique<Network>();
    if (s == 0) {
        p->m = {1, 2, 1.5};
        p->links = {{0, -1, 40, 5, 0.3}, {0, 1, 60, 200, 0.2}, {1, 2, 30, 0, 0.1}};
        p->loads = {{2, 1.5, 4, 6}, {0, -0.5, 0, 0}};
        p->x = Vec::Zero(3); p->x << 0.1, -0.05, 0.2;
        p->v = Vec::Zero(3); p->v << 0, 0.5, -0.3;
    } else if (s == 1) {
        p->m = {1, 2, 1.5, 0.8};
        p->links = {{0, -1, 40, 5, 0.3}, {0, 1, 60, 20, 0.2}, {1, 2, 30, 0, 0.1}, {2, 3, 25, 0, 0.4}, {3, -1, 10, 0, 0}};
        p->loads = {{2, 1.5, 4, 6}};
        p->rows = {{0, {{0, 1}, {2, -1}}, 0.02, 0.1}, {2, {{3, 1}}, 0.25, 0}};
        p->x = Vec::Zero(4); p->x << 0.12, -0.05, 0.1, 0;
        p->v = Vec::Zero(4); p->v << 0.1, 0.5, 0, 0.25;
    } else {
        p->m = {1.2, 1.2, 0.5};
        p->links = {{2, 0, 80, 0, 0.5}, {1, -1, 3, 0, 0.05}};
        p->loads = {{1, -11.772, 0, 0}, {2, 0, 2, 9}};
        p->rows = {{1, {{0, 1}, {1, 1}}, 0.7, 0}};
        p->x = Vec::Zero(3); p->x << 0.7 * std::cos(0.4), -0.7 * std::sin(0.4), 0.6;
        p->v = Vec::Zero(3);
    }
    p->a = Vec::Zero(p->m.size());
    p->l = Vec::Zero(p->rows.size());
    return p;
}

struct Settings { int jacobian = 1, iterations = 6; double rtol = 1e-4, atol = 1e-10; bool accept = true, control = true; double penalty = -1, clamp = -1; int steps = 4; };

// ChTimestepperExplicitProjected::Advance after its use of the ChSystem solver.
void projected_advance(ChTimestepperExplicitProjected& s, double dt) {
    auto* p = s.integrable;
    s.explicit_stepper->Advance(dt);
    p->StateSetup(s.X, s.V, s.A);
    s.L_expl.setZero(p->GetNumConstraints());
    p->StateGatherReactions(s.L_expl);
    s.Qc.setZero(p->GetNumConstraints());
    s.R.setZero(p->GetNumCoordsVelLevel());
    s.Vend.setZero(p->GetNumCoordsVelLevel(), p);
    p->StateGather(s.X, s.V, s.T);
    p->StateGatherAcceleration(s.A);
    s.L = s.L_expl;
    s.L *= dt;
    p->LoadResidual_Mv(s.R, s.V, 1.0);
    p->LoadConstraint_C(s.Qc, s.stab_factor * 1.0 / dt, s.stab_factor * 1.0, true, s.Qc_clamping);
    p->LoadConstraint_Ct(s.Qc, 1.0, dt);
    p->StateSolveCorrection(s.Vend, s.L, s.R, s.Qc, 1.0, 0, 0, s.X, s.V, s.T, false, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true);
    s.L *= (1.0 / dt);
    s.X += (s.Vend - s.V) * dt;
    s.A += (s.Vend - s.V) * (1 / dt);
    s.V = s.Vend;
    s.L += s.L_expl;
    p->StateScatter(s.X, s.V, s.T, UpdateFlags::UPDATE_ALL);
    p->StateScatterAcceleration(s.A);
    p->StateScatterReactions(s.L);
}

int run_index = 0;
void step(int s, int type, double dt, Settings o = {}) {
    auto p = network(s);
    std::shared_ptr<ChTimestepper> base;
    std::shared_ptr<ChTimestepperExplicit> inner;
    switch (type) {
        case 0: base = std::make_shared<ChTimestepperEulerExplicitIorder>(p.get()); break;
        case 1: base = std::make_shared<ChTimestepperEulerExplicitIIorder>(p.get()); break;
        case 2: base = std::make_shared<ChTimestepperEulerSemiImplicit>(p.get()); break;
        case 3: base = std::make_shared<ChTimestepperRungeKutta>(p.get()); break;
        case 4: base = std::make_shared<ChTimestepperHeun>(p.get()); break;
        case 5: base = std::make_shared<ChTimestepperLeapfrog>(p.get()); break;
        case 6: base = std::make_shared<ChTimestepperEulerImplicit>(p.get()); break;
        case 7: base = std::make_shared<ChTimestepperEulerImplicitLinearized>(p.get()); break;
        case 8: base = std::make_shared<ChTimestepperEulerImplicitProjected>(p.get()); break;
        case 9: base = std::make_shared<ChTimestepperTrapezoidal>(p.get()); break;
        case 10: base = std::make_shared<ChTimestepperTrapezoidalLinearized>(p.get()); break;
        case 11: base = std::make_shared<ChTimestepperNewmark>(p.get()); break;
        case 12: base = std::make_shared<ChTimestepperHHT>(p.get()); break;
        default: inner = std::make_shared<ChTimestepperEulerSemiImplicit>(p.get());
            base = std::make_shared<ChTimestepperExplicitProjected>(p.get(), inner);
            std::static_pointer_cast<ChTimestepperExplicitProjected>(base)->SetMaxPenetrationRecoverySpeed(0.5);
    }
    if (base->GetIntegrable() != p.get()) throw std::runtime_error("integrable");
    base->SetVerbose(true);
    auto implicit = std::dynamic_pointer_cast<ChTimestepperImplicit>(base);
    if (implicit) {
        const ChTimestepperImplicit::JacobianUpdate modes[] = {ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION, ChTimestepperImplicit::JacobianUpdate::EVERY_STEP,
                                                              ChTimestepperImplicit::JacobianUpdate::NEVER, ChTimestepperImplicit::JacobianUpdate::AUTOMATIC};
        implicit->SetJacobianUpdateMethod(modes[o.jacobian]);
        implicit->SetMaxIters(o.iterations);
        implicit->SetRelTolerance(o.rtol);
        implicit->SetAbsTolerances(o.atol);
        implicit->AcceptTerminatedStep(o.accept);
        implicit->SetStepControl(o.control);
        implicit->Qc_do_clamp = o.clamp >= 0;
        implicit->Qc_clamping = std::max(o.clamp, 0.);
    }
    if (auto e = std::dynamic_pointer_cast<ChTimestepperExplicit>(base); e && o.penalty >= 0) e->SetConstraintsAsPenaltyON(o.penalty, 0);
    csv << "1," << run_index << ',' << s << ',' << type << ',' << dt << ',' << o.jacobian << ',' << o.iterations << ',' << o.rtol << ',' << o.atol << ',' << o.accept << ','
        << o.control << ',' << o.penalty << ',' << o.clamp << ',' << o.steps;
    std::string log;
    bool ok = true;
    for (int k = 0; k < o.steps && ok; k++) {
        if (k == 2) p->modified = true;
        Capture capture;
        try { if (type == 13) projected_advance(*std::static_pointer_cast<ChTimestepperExplicitProjected>(base), dt); else base->Advance(dt); } catch (const std::exception&) { ok = false; }
        log += capture.text.str();
        csv << ',' << ok;
        if (!ok) break;
        csv << ',' << p->t; put(p->x); put(p->v); put(p->a); put(p->l);
        if (implicit) csv << ',' << implicit->GetNumStepIterations() << ',' << implicit->GetNumStepSetupCalls() << ',' << implicit->GetNumStepSolveCalls() << ',' << implicit->GetNumIterations()
            << ',' << implicit->GetNumSetupCalls() << ',' << implicit->GetNumSolveCalls() << ',' << implicit->GetNumTerminated() << ',' << implicit->GetEstimatedConvergenceRate() << ',' << implicit->h
            << ',' << implicit->num_successful_steps;
        else csv << ",0,0,0,0,0,0,0,0,0,0";
    }
    if (ok) {
        if (auto two = std::dynamic_pointer_cast<ChTimestepperIIorder>(base)) {
            if (two->GetIntegrableIIorder() != p.get()) throw std::runtime_error("integrable");
            put(two->GetStatePos()); put(two->GetStateVel());
            if (!implicit || type >= 11) put(two->GetStateAcc());
        } else {
            auto one = std::dynamic_pointer_cast<ChTimestepperIorder>(base);
            if (one->GetIntegrableIorder() != p.get()) throw std::runtime_error("integrable");
            put(one->GetState()); put(one->GetStateDt());
        }
        if (auto projected = std::dynamic_pointer_cast<ChTimestepperExplicitProjected>(base)) {
            if (base->GetLagrangeMultipliers().size()) throw std::runtime_error("the getter sees the hidden member");
            put(projected->L);
        } else put(base->GetLagrangeMultipliers());
    }
    csv << '\n';
    txt << "@@ 1 " << run_index++ << '\n' << log;
}

struct Motion : ChStaticNonLinearRheonomicAnalysis::IterationCallback {
    Network* p;
    void OnIterationBegin(const int, ChStaticNonLinearRheonomicAnalysis*) override {
        for (int i = 0; i < p->v.size(); i++) { p->v(i) = 0.1 * (i + 1); p->a(i) = 0.5 - 0.3 * i; }
    }
};
struct Loads : ChStaticNonLinearAnalysisIncremental::LoadIncrementCallback {
    Network* p;
    void OnLoadScaling(const double scale, const int, ChStaticNonLinearAnalysisIncremental*) override { p->scale = scale; }
};
int static_index = 0;
void statics(int s, int kind, int iterations, bool residual, double rtol, double atol, int steps = 6, int delay = 1, double growth = 1, double damping = 1) {
    auto p = network(s);
    if (kind > 0) for (auto& row : p->rows) if (row.type == 2) row = {0, {{3, 1}}, 0.05, 0.25};
    std::shared_ptr<ChStaticAnalysis> base;
    auto test = [&](auto& a) { if (residual) a->SetResidualTolerance(atol); else a->SetCorrectionTolerance(rtol, atol); a->SetVerbose(true); };
    if (kind == 0) base = std::make_shared<ChStaticLinearAnalysis>();
    if (kind == 1) { auto a = std::make_shared<ChStaticNonLinearAnalysis>(); test(a); a->SetMaxIterations(iterations); base = a; }
    if (kind == 2 || kind == 3) {
        auto a = std::make_shared<ChStaticNonLinearRheonomicAnalysis>(); test(a); a->SetMaxIterations(iterations);
        if (kind == 2) { auto c = std::make_shared<Motion>(); c->p = p.get(); a->SetCallbackIterationBegin(c); }
        else a->SetAutomaticSpeedAndAccelerationComputation(true);
        base = a;
    }
    if (kind == 4) {
        auto a = std::make_shared<ChStaticNonLinearAnalysisIncremental>(); test(a); a->SetMaxIterationsNewton(iterations); a->SetIncrementalSteps(steps);
        if (delay < 0) a->SetAdaptiveNewtonOFF(); else a->SetAdaptiveNewtonON(delay, growth);
        a->SetNewtonDamping(damping);
        auto c = std::make_shared<Loads>(); c->p = p.get(); a->SetLoadIncrementCallback(c);
        base = a;
    }
    base->SetIntegrable(p.get());
    Capture capture;
    base->StaticAnalysis();
    if (base->GetIntegrable() != p.get()) throw std::runtime_error("integrable");
    csv << "2," << static_index << ',' << s << ',' << kind << ',' << iterations << ',' << residual << ',' << rtol << ',' << atol << ',' << steps << ',' << delay << ',' << growth << ',' << damping;
    put(base->GetStatePos()); put(base->GetLagrangeMultipliers()); put(p->v); put(p->a);
    csv << ',' << p->steps << '\n';
    txt << "@@ 2 " << static_index++ << '\n' << capture.text.str();
}
int assembly_index = 0;
void assembly(int s, int level, double dt = 1e-7, int iterations = 10, double rel = 1e-6, double abs = 1e-6, double res = 1e-10, double bias = 0) {
    auto p = network(s);
    p->x(0) += 0.03;
    p->v(1) += 0.2;
    ChAssemblyAnalysis a(*p);
    a.SetMaxAssemblyIters(iterations); a.SetRelToleranceUpdate(rel); a.SetAbsToleranceUpdate(abs); a.SetAbsToleranceResidual(res); a.SetBiasInterval(bias);
    const auto flag = a.AssemblyAnalysis(level, dt);
    if (a.GetIntegrable() != p.get()) throw std::runtime_error("integrable");
    csv << "3," << assembly_index++ << ',' << s << ',' << level << ',' << dt << ',' << iterations << ',' << rel << ',' << abs << ',' << res << ',' << bias << ',' << int(flag) << ',' << a.GetLastIters();
    put(p->x); put(p->v); put(p->a); put(a.GetLagrangeMultipliers());
    csv << '\n';
}
struct Custom : ChTimestepper {
    Type GetType() const override { return Type::CUSTOM; }
    ChIntegrable* GetIntegrable() const override { return nullptr; }
    void Advance(double) override {}
};

int main(int, char** argv) {
    const std::string out = argv[1];
    csv.open(out + "/timestepper-user.csv");
    csv << std::setprecision(17);
    txt.open(out + "/timestepper-user.txt");
    for (int s = 0; s < 3; s++) {
        auto p = network(s);
        csv << "0," << s << ',' << p->m.size();
        for (double m : p->m) csv << ',' << m;
        csv << ',' << p->links.size();
        for (auto& l : p->links) csv << ',' << l.i << ',' << l.j << ',' << l.k << ',' << l.cubic << ',' << l.c;
        csv << ',' << p->loads.size();
        for (auto& l : p->loads) csv << ',' << l.i << ',' << l.constant << ',' << l.amplitude << ',' << l.w;
        csv << ',' << p->rows.size();
        for (auto& r : p->rows) { csv << ',' << r.type << ',' << r.terms.size(); for (auto& [i, c] : r.terms) csv << ',' << i << ',' << c; csv << ',' << r.a << ',' << r.b; }
        put(p->x); put(p->v);
        csv << '\n';
    }
    for (int s = 0; s < 3; s++) for (int type = 0; type < 14; type++) step(s, type, 0.01);
    for (int s = 1; s < 3; s++) for (int type : {0, 2, 3, 5}) { Settings o; o.penalty = 500; step(s, type, 0.005, o); }
    for (int type : {11, 12}) for (int jacobian = 0; jacobian < 4; jacobian++) {
        Settings o; o.jacobian = jacobian; o.iterations = 12; o.steps = 8; step(0, type, 0.05, o); step(2, type, 0.02, o);
    }
    { Settings o; o.iterations = 3; o.steps = 9; o.rtol = 1e-7; step(0, 12, 0.3, o); step(2, 12, 0.1, o); o.control = false; step(0, 12, 0.3, o); }
    for (int type : {6, 9, 11, 12}) { Settings o; o.iterations = 2; o.accept = false; o.control = false; step(0, type, 0.3, o); o.accept = true; step(0, type, 0.3, o); }
    for (int type : {6, 7, 8, 9, 10, 11, 12}) { Settings o; o.clamp = 0.01; step(1, type, 0.01, o); }
    statics(0, 0, 0, false, 1e-4, 1e-8);
    statics(2, 0, 0, false, 1e-4, 1e-8);
    for (int s : {0, 1, 2}) for (bool residual : {false, true}) {
        statics(s, 1, 20, residual, 1e-4, 1e-8);
        statics(s, 2, 20, residual, 1e-4, 1e-8);
        statics(s, 3, 20, residual, 1e-4, 1e-8);
        if (s < 2) statics(s, 4, 5, residual, 1e-4, 1e-8);
    }
    statics(0, 1, 2, true, 1e-4, 1e-12);
    statics(0, 4, 12, true, 1e-4, 1e-8, 2, 0, 0.05, 1.5);
    statics(1, 4, 4, false, 1e-6, 1e-9, 3, 2, 0.5, 0.7);
    statics(0, 4, 9, true, 1e-4, 1e-8, 1, -1, 1, 2.6);
    for (int s : {1, 2}) for (int level : {1, 2, 3, 4, 5, 6, 7}) assembly(s, level);
    assembly(2, 1, 1e-7, 2);
    assembly(2, 7, 1e-5, 20, 1e-3, 1e-14, 1e-14, 1e-4);
    assembly(2, 1, 1e-7, 20, 0, 1e-3, 0);
    for (int s = 0; s < 3; s++) {
        auto p = network(s);
        const int n = p->m.size();
        for (int i = 0; i < n; i++) p->a(i) = 0.25 * i - 0.1;
        ChStateDelta d(2 * n, p.get());
        p->StateGatherDerivative(d);
        csv << "4," << s;
        put(d.tail(n));
        csv << '\n';
    }
    txt << "@@ types\n";
    for (int t = 0; t <= int(ChTimestepper::Type::CUSTOM); t++) txt << ChTimestepper::GetTypeAsString(ChTimestepper::Type(t)) << '\n';
    Custom timestepper;
    timestepper.SetVerbose(true);
    std::ofstream json(out + "/timestepper-user.json");
    ChArchiveOutJSON archive(json);
    archive << CHNVP(timestepper);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" "$out"
sed -i 's/[[:blank:]]*$//' "$out"/timestepper-user.json
