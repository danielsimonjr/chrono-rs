#!/usr/bin/env bash
# bash sph-logging.sh BUILD OUT   (shared Chrono_core build)
# Reference of the loggers of the SPH module: src/chrono_fsi/sph/utils/SphUtilsLogging.cuh is included unchanged. The
# body of ChFsiFluidSystemSPH::PrintStats and PrintTimeSteps (one call each) is cut out of ChFsiFluidSystemSPH.cpp.
# Rows (texts are written as their byte codes; a name is an index into the rows 0):
#   0 index, bytes of a name
#   1 logger (0 count, 1 quantity), what (0 AddCount or AddValue, 1 Increment, 2 SetValue, 3 Increment with its default
#     delta, 4 SetEnabled, 5 Clear), name, value     one call, in order
#   2 0, name, min, max, avg, total, call_count      CountLogger::GetStats
#   2 1, name, min, max, avg, total, call_count, last_value   QuantityLogger::GetStats
#   3 logger (0, 1, 2 PrintAllStats, 3 ChFsiFluidSystemSPH::PrintStats), bytes of PrintStats
#   4 logger, extra (0 or 1), bytes of PrintStatsJson on the console, 5 the same in a file; row 6 the extra text
#   7 names; then 8 the bytes of the file of WriteQuantityValuesToFile; 9 the bytes of the file of PrintTimeSteps
#   10 names, bytes of the console error of a quantity that is not logged
#   11 logger, IsEnabled
#   12 index, then the arguments of a verbose step of SphForceISPH::ForceSPH: end of the fluid, wall, rigid and mesh markers,
#     seconds, residual and iterations of the velocity predictor and of the pressure solve, whether the linear solver
#     converged, Ave_RHS, Ave_after, Ave_pressure, seconds of the update, Ave_density_Err, Re; 13 index, bytes of its text.
#     The statements are cut out of SphForceISPH.cu, with the seconds given instead of read from the clock.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
system="$root/src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp"
{
cat <<'CPP'
#include <cstdio>
#include <iomanip>
#include "chrono_fsi/sph/utils/SphUtilsLogging.cuh"
namespace chrono::fsi::sph {
struct ChFsiFluidSystemSPH {
    void PrintStats() const;
    void PrintTimeSteps(const std::string& path) const;
};
CPP
sed -n '/^void ChFsiFluidSystemSPH::PrintStats/,/^}/p; /^void ChFsiFluidSystemSPH::PrintTimeSteps/,/^}/p' "$system"
cat <<'CPP'
}
using namespace chrono::fsi::sph;
using std::cout;
using std::endl;
struct Portion { int x, y, z, w; };
struct Solver {
    double residual; int iterations;
    double GetResidual() const { return residual; }
    int GetNumIterations() const { return iterations; }
};
static void force_text(const std::vector<double>& a, bool m_verbose = true) {
    const Portion updatePortion{int(a[0]), int(a[1]), int(a[2]), int(a[3])};
    const double V_star_Predictor = a[4], Pressure_Computation = a[7], updateComputation = a[14];
    const double Ave_RHS = a[11], Ave_after = a[12], Ave_pressure = a[13], Ave_density_Err = a[15], Re = a[16];
    double MaxRes = a[5];
    int Iteration = int(a[6]);
CPP
isph="$root/src/chrono_fsi/sph/physics/SphForceISPH.cu"
sed -n '/cout << "update portion: "/p; /printf("| V_star_Predictor Equation/p' "$isph"
cat <<'CPP'
    MaxRes = a[8];
    Iteration = int(a[9]);
    const Solver solver{MaxRes, Iteration}, *myLinearSolver = &solver;
    if (a[10] != 0) {
CPP
sed -n '/cout << " Linear solver converged to "/p; /cout << " after " << myLinearSolver/p' "$isph"
cat <<'CPP'
    }
CPP
sed -n '/printf("Ave RHS =%.3e, Ave after/p; /printf("| Pressure Poisson Equation/p; /printf("| Velocity_Correction_and_update/p' "$isph"
cat <<'CPP'
    fflush(stdout);
}
static std::ofstream csv;
static std::string folder;
static std::vector<std::string> names{"HydroelasticQuery", "time_step", "min_courant_viscous_time_step", "min_acceleration_time_step", "faces inserted",
                                      "Zeta", "a\"quote\\and\ttab", "alone", "unlogged"};
static CountLogger& C = CountLogger::GetInstance();
static QuantityLogger& Q = QuantityLogger::GetInstance();
static void bytes(const std::string& s) {
    for (unsigned char c : s) csv << ',' << int(c);
    csv << '\n';
}
template <typename F> static std::string console(std::ostream& stream, F f) {
    std::ostringstream text;
    auto* old = stream.rdbuf(text.rdbuf());
    f();
    stream.rdbuf(old);
    return text.str();
}
static std::string content(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}
static void call(int logger, int what, int name, double v) {
    csv << 1 << ',' << logger << ',' << what << ',' << name << ',' << v << '\n';
    const std::string& n = names[name];
    if (logger == 0) {
        if (what == 0) C.AddCount(n, int64_t(v));
        if (what == 1) C.Increment(n, int64_t(v));
        if (what == 2) C.SetValue(n, int64_t(v));
        if (what == 3) C.Increment(n);
        if (what == 4) C.SetEnabled(v != 0);
        if (what == 5) C.Clear();
    } else {
        if (what == 0) Q.AddValue(n, v);
        if (what == 1) Q.Increment(n, v);
        if (what == 2) Q.SetValue(n, v);
        if (what == 3) Q.Increment(n);
        if (what == 4) Q.SetEnabled(v != 0);
        if (what == 5) Q.Clear();
    }
}
static void files(std::vector<int> which) {
    std::vector<std::string> list;
    for (int i : which) list.push_back(names[i]);
    const std::string path = folder + "/new/dir/values.csv";
    std::string error = console(std::cerr, [&] { Q.WriteQuantityValuesToFile(path, list); });
    csv << (error.empty() ? 7 : 10);
    for (int i : which) csv << ',' << i;
    if (error.empty()) {
        csv << "\n8";
        bytes(content(path));
    } else {
        csv << ",-1";
        bytes(error);
    }
}
static void report() {
    for (int n = 0; n < int(names.size()); n++) {
        auto c = C.GetStats(names[n]);
        csv << "2,0," << n << ',' << c.min << ',' << c.max << ',' << c.avg << ',' << c.total << ',' << c.call_count << '\n';
        auto q = Q.GetStats(names[n]);
        csv << "2,1," << n << ',' << q.min << ',' << q.max << ',' << q.avg << ',' << q.total << ',' << q.call_count << ',' << q.last_value << '\n';
    }
    csv << "11,0," << C.IsEnabled() << "\n11,1," << Q.IsEnabled() << '\n';
    csv << "3,0", bytes(console(std::cout, [] { C.PrintStats(); }));
    csv << "3,1", bytes(console(std::cout, [] { Q.PrintStats(); }));
    csv << "3,2", bytes(console(std::cout, [] { PrintAllStats(); }));
    csv << "3,3", bytes(console(std::cout, [] { ChFsiFluidSystemSPH().PrintStats(); }));
    const std::string extra = "  \"solver\": {\"steps\": 3}";
    csv << 6, bytes(extra);
    csv << "4,0,0", bytes(console(std::cout, [] { C.PrintStatsJson(); }));
    csv << "4,1,0", bytes(console(std::cout, [] { Q.PrintStatsJson(); }));
    csv << "4,0,1", bytes(console(std::cout, [&] { C.PrintStatsJson("", extra); }));
    csv << "4,1,1", bytes(console(std::cout, [&] { Q.PrintStatsJson("", extra); }));
    const std::string path = folder + "/stats.json";
    C.PrintStatsJson(path, extra);
    csv << "5,0,1", bytes(content(path));
    Q.PrintStatsJson(path);
    csv << "5,1,0", bytes(content(path));
}
// The text of force_text in a file: printf and cout share the standard output.
static void verbose_steps(const char* path) {
    const std::vector<std::vector<double>> steps = {
        {1331, 2744, 2800, 2900, 0.0123456789, 9.87654321e-11, 12, 1.5, 3.25e-6, 1000, 0, -1.2345678e-3, 4.5e-19, 1234.5678, 0.25, -2.5e-4, 1250.04},
        {5, 5, 5, 5, 0, 0, 3, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0},
        {32768, 32768, 32768, 32768, 123.4567895, 100, 0, 1e-7, 1.23456789e-7, 17, 1, 9.9995e10, -1e-300, -1e5, 59.9999996, 1.7, 1e6},
        {1, 2, 3, 4, 1, 1e-5, 4, 2, 0.000012345678, 1, 1, 1, 2, 3, 4, 5, 0.05}};
    if (!freopen(path, "w", stdout)) throw std::runtime_error(path);
    for (const auto& a : steps) {
        force_text(a);
        cout << '\001' << std::flush;
    }
    fflush(stdout);
    const std::string all = content(path);
    for (size_t i = 0, at = 0; i < steps.size(); i++) {
        const size_t end = all.find('\001', at);
        csv << 12 << ',' << i;
        for (double x : steps[i]) csv << ',' << x;
        csv << "\n13," << i;
        bytes(all.substr(at, end - at));
        at = end + 1;
    }
}
int main(int, char** argv) {
    folder = argv[2];
    csv.open(argv[1]);
    csv << std::setprecision(17);
    for (size_t i = 0; i < names.size(); i++) csv << 0 << ',' << i, bytes(names[i]);
    report();
    // Without HydroelasticQuery the average divides by the calls of the name.
    for (double v : {5., -3., 12., 1234567., 0.}) call(0, 0, 4, v);
    call(0, 1, 4, 7);
    call(0, 3, 4, 0);
    call(0, 1, 5, -4);
    call(0, 3, 6, 0);
    call(0, 2, 5, 9007199254740991.);
    for (double v : {1e-4, 3.3333333333333335e-5, 0.1, 123456.789, 1e17, -2.5}) call(1, 0, 5, v);
    call(1, 1, 5, 0.25);
    call(1, 3, 5, 0);
    call(1, 1, 6, -1.5e-300);
    call(1, 3, 7, 0);
    report();
    files({5, 7});
    files({7, 5, 6, 7});
    files({});
    files({5, 8, 0});
    // With HydroelasticQuery its calls divide every total.
    call(0, 0, 0, 1);
    call(0, 0, 0, 1);
    call(0, 0, 0, 1);
    // SetValue on a new name, then on a name with values: the C++ appends where its comment says "overwrites".
    call(1, 2, 0, 4.5);
    call(1, 2, 0, 6.5);
    call(1, 2, 5, 8.25);
    // A disabled logger ignores every addition, keeps its values and still clears.
    call(0, 4, 0, 0);
    call(1, 4, 0, 0);
    for (int what = 0; what < 4; what++) call(0, what, 4, 3), call(1, what, 5, 3);
    report();
    call(0, 5, 0, 0);
    call(1, 5, 0, 0);
    report();
    call(0, 4, 0, 1);
    call(1, 4, 0, 1);
    // The three quantities of SphFluidDynamics::computeTimeStep.
    for (int i = 0; i < 4; i++) {
        const double courant = 1e-3 / (i + 3.), acceleration = 4e-4 * (1 + i % 2);
        call(1, 0, 1, 0.3 * std::min(courant, acceleration));
        call(1, 0, 2, courant);
        call(1, 0, 3, acceleration);
    }
    report();
    const std::string path = folder + "/steps.csv";
    ChFsiFluidSystemSPH().PrintTimeSteps(path);
    csv << 9, bytes(content(path));
    verbose_steps((folder + "/verbose.txt").c_str());
}
CPP
} > "$tmp/logging.cpp"
"$compiler" -std=c++17 -O2 -I"$tmp/shim" -I"$root/src" "$tmp/logging.cpp" -o "$tmp/logging"
"$tmp/logging" "$out/sph-logging.csv" "$tmp"
