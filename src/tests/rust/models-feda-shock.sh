#!/usr/bin/env bash
# Run without arguments for stdout, or with BUILD OUT for regen-map.tsv.
# BUILD is unused because this isolated probe needs only a C++17 compiler.
# Compile the private FEDA callbacks and their interpolation methods directly from the
# reference sources. Only the link accessors and vector storage are test doubles.
set -euo pipefail
if [ "$#" -eq 2 ]; then
    mkdir -p "$2"
    exec > "$2/models-feda-shock.csv"
elif [ "$#" -ne 0 ]; then
    echo "Usage: bash models-feda-shock.sh [BUILD OUT]" >&2
    exit 2
fi
cd "$(dirname "$(realpath "$0")")/../../.."
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
{
cat <<'CPP'
#include <algorithm>
#include <array>
#include <cassert>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>

struct ChFunctionInterp {
    std::map<double, double> m_table;
    mutable decltype(m_table)::const_iterator m_last_greater = m_table.end();
    bool m_extrapolate = false;
    void AddPoint(double x, double y, bool overwrite_if_existing = false);
    void Reset();
    double GetVal(double x) const;
    double GetDer(double x) const;
};
CPP
sed -n '/^void ChFunctionInterp::AddPoint/,/^double ChFunctionInterp::GetDer2/{ /^double ChFunctionInterp::GetDer2/!p; }' src/chrono/functions/ChFunctionInterp.cpp
cat <<'CPP'
template<class T = double>
struct ChVectorDynamic {
    std::array<T, 2> data;
    T& operator()(int i) { return data[i]; }
    T operator()(int i) const { return data[i]; }
};
struct ChLinkTSDA {
    double velocity;
    ChVectorDynamic<> state;
    double GetVelocity() const { return velocity; }
    const ChVectorDynamic<>& GetStates() const { return state; }
    struct ForceFunctor {
        virtual double evaluate(double, double, double, double, const ChLinkTSDA&) = 0;
    };
    struct ODE {
        virtual unsigned int GetNumStates() const = 0;
        virtual void SetInitialConditions(ChVectorDynamic<>&, const ChLinkTSDA&) = 0;
        virtual void CalculateRHS(double, const ChVectorDynamic<>&, ChVectorDynamic<>&, const ChLinkTSDA&) = 0;
    };
};
CPP
sed -n '/^class FEDA_ShockForce /,/^class FEDA_ShockODE /p; /^class FEDA_ShockODE /,/^};/{ /^class FEDA_ShockODE /!p; }' src/chrono_models/vehicle/feda/FEDA_DoubleWishbone.cpp
cat <<'CPP'
int main() {
    FEDA_ShockODE ode;
    FEDA_ShockForce force;
    ChLinkTSDA link{};
    ode.SetInitialConditions(link.state, link);
    std::cout << std::setprecision(17);
    // Prescribed velocity [m/s], delayed velocity [m/s], delayed force [N], reaction [N].
    for (double v : {0., -8., -0.33, -0.095, 0., 0.05, 0.8, 6., 0.01, 0.13, 0.33, 0.25, 5., 5., 5., 5., 5., 5., 0.02, 0.05, 0.13, 0.22, 0.33, -0.01, 0.}) {
        link.velocity = v;
        ChVectorDynamic<> rates;
        ode.CalculateRHS(0, link.state, rates, link);
        for (int i = 0; i < 2; ++i)
            link.state(i) += 0.0005 * rates(i);
        std::cout << v << ',' << link.state(0) << ',' << link.state(1) << ','
                  << force.evaluate(0, 0, 1, v, link) << '\n';
    }
}
CPP
} > "$tmp/reference.cpp"
"${CXX:-c++}" -std=c++17 "$tmp/reference.cpp" -o "$tmp/reference"
"$tmp/reference"
