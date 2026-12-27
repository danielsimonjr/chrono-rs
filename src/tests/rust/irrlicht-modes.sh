#!/usr/bin/env bash
# Usage: bash src/tests/rust/irrlicht-modes.sh BUILD OUT (shared Chrono_core and Irrlicht 1.8.5, see irrlicht-line.sh).
# The REAL ChModalVisualSystemIrrlicht.h with its panel moves two bodies on the null driver of Irrlicht. Only the reading of
# the timer is replaced by a given time. Rows of irrlicht-modes.csv, the first number is the kind:
#   1 case, damped, frequency, damping ratio, real part (12), imaginary part (12)     the modes of a case, in order;
#                          case 0: a real matrix, 1: a complex one, 2: a complex one with damping ratios
#   2 case, step, poses (2 x 7)    the poses that ResetInitialState or AttachAssembly takes
#   3 case, mode, amplitude, speed factor, fixed frequency, time, shown mode, poses (2 x 7)    one BeginScene
#   4 the characters of the three panel texts after that call: mode, amplitude, speed factor, with 0 after each
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/irrlicht-modes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
source=$root/src/chrono_irrlicht/ChModalVisualSystemIrrlicht.h
[ "$(grep -c 'm_timer.GetTimeSeconds()' "$source")" = 1 ]
sed 's/m_timer.GetTimeSeconds()/test_time/' "$source" > "$tmp/modal.h"
cat > "$tmp/main.cpp" <<'CPP'
#include <complex>
#include "chrono/core/ChDataPath.h"
#include <iomanip>
#include <iostream>
#include <random>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
static double test_time = 0;
#include "modal.h"
using namespace chrono;
static std::mt19937 engine(7);
static double random(double a, double b) { return a + (b - a) * (engine() / 4294967296.0); }
struct Row {
    Row(int kind) { std::cout << kind; }
    ~Row() { std::cout << '\n'; }
    Row& operator()(double x) { std::cout << ',' << x; return *this; }
    Row& operator()(const ChBody& b) {
        auto p = b.GetPos(); auto q = b.GetRot();
        return (*this)(p.x())(p.y())(p.z())(q.e0())(q.e1())(q.e2())(q.e3());
    }
};
template <class T> struct View : irrlicht::ChModalVisualSystemIrrlicht<T> {
    int Shown() const { return this->m_gui_selected_mode->getPos(); }
    void Texts() const {
        Row r(4);
        for (const wchar_t* t : {this->m_gui_selected_mode_info->getText(), this->m_gui_amplitude->getText(), this->m_gui_speed_factor->getText()}) {
            for (; *t; t++) r(*t);
            r(0);
        }
    }
};
static void part(double& to, std::complex<double> x) { to = x.real(); }
static void part(std::complex<double>& to, std::complex<double> x) { to = x; }
template <class T> static void run(int c) {
    ChSystemNSC sys;
    std::vector<std::shared_ptr<ChBody>> bodies;
    auto place = [&](int step) {
        Row r(2);
        r(c)(step);
        for (auto& b : bodies) {
            b->SetPos({random(-2, 2), random(-2, 2), random(-2, 2)});
            b->SetRot(ChQuaterniond(random(-1, 1), random(-1, 1), random(-1, 1), random(-1, 1)).GetNormalized());
            r(*b);
        }
    };
    for (int i = 0; i < 2; i++) {
        bodies.push_back(chrono_types::make_shared<ChBody>());
        sys.AddBody(bodies.back());
    }
    place(0);
    sys.Setup();
    const int n = 4;
    ChMatrixDynamic<T> shapes(12, n);
    ChVectorDynamic<double> frequency(n), damping(n);
    for (int m = 0; m < n; m++) {
        frequency(m) = m == 3 ? 12345.678 : 0.7 + m;
        damping(m) = m == 2 ? 0.0001234 : 0.017 * (m + 1);
        Row r(1);
        r(c)(c == 2)(frequency(m))(damping(m));
        std::vector<std::complex<double>> x;
        for (int i = 0; i < 12; i++) x.push_back(m == 2 && c == 0 ? 0 : std::complex<double>(random(-1, 1), c ? random(-1, 1) : 0));
        for (int i = 0; i < 12; i++) part(shapes(i, m), x[i]);
        for (auto& v : x) r(v.real());
        for (auto& v : x) r(v.imag());
    }
    View<T> view;
    view.SetDriverType(irr::video::EDT_NULL);
    view.AttachSystem(&sys);
    view.AttachAssembly(sys.GetAssembly(), shapes, frequency);
    view.Initialize();
    if constexpr (std::is_same<T, std::complex<double>>::value)
        if (c == 2) view.UpdateModes(shapes, frequency, damping);
    auto show = [&](int mode, double amplitude, double speed, bool fixed, double time) {
        view.SetMode(mode);
        view.SetAmplitude(amplitude);
        view.SetSpeedFactor(speed);
        view.SetFixedFrequency(fixed);
        test_time = time;
        view.BeginScene(true, true);
        { Row r(3); r(c)(mode)(amplitude)(speed)(fixed)(time)(view.Shown())(*bodies[0])(*bodies[1]); }
        view.Texts();
    };
    for (int i = 0; i < 12; i++)
        show(i == 11 ? 9 : i % 6 - 1, i == 3 ? -1 : 0.2 + 0.1 * i, i == 4 ? -1 : 0.5 + 0.2 * i, i % 2, 0.13 * i);
    // The motion starts at the poses that the assembly has at ResetInitialState.
    place(1);
    view.ResetInitialState();
    show(2, 1234567, 1e-5, true, 0.3);
    show(1, 0.75, 1, false, 0.4);
    // New modes select the first one.
    view.SetMode(3);
    view.UpdateModes(shapes, frequency);
    if (view.Shown() != 1) throw std::runtime_error("mode");
}
int main(int, char** argv) {
    // Without the color maps the visual system writes a warning between the rows.
    chrono::SetChronoDataPath(argv[1]);
    std::cout << std::setprecision(17);
    run<double>(0);
    run<std::complex<double>>(1);
    run<std::complex<double>>(2);
}
CPP
flags=(-std=c++17 -O0 -w -DNDEBUG -DCH_API_COMPILE_IRRLICHT -DIGNORE_DEPRECATED_WARNING -I"$tmp" -I"$root/src"
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "${IRRLICHT_INCLUDE_DIR:-/usr/include/irrlicht}")
printf '%s\n' "$tmp/main.cpp" "$root"/src/chrono_irrlicht/*.cpp | xargs -P 4 -I{} sh -c \
    'source=$1; dir=$2; shift 2; "$@" -c "$source" -o "$dir/$(basename "$source" .cpp).o"' _ {} "$tmp" "${CXX:-$compiler}" "${flags[@]}"
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lIrrlicht -o "$tmp/modes"
"$tmp/modes" "$root/data/" > "$out/irrlicht-modes.csv"
