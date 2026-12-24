#!/usr/bin/env bash
# Usage: bash core-function-law.sh BUILD OUT (shared Chrono_core)
# Getters, setters, defaults and GetType of the ChFunction classes.
# cpp.csv rows, without header:
#   0,case,x,value,first,second,third   a sample
#   1,case,step,values...               getter values after a step
#   2,class,type                        GetType as the C++ integer value
#   3,case,step                         a setter that threw
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-function-law.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionBSpline.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionConstAcc.h"
#include "chrono/functions/ChFunctionConstJerk.h"
#include "chrono/functions/ChFunctionCycloidal.h"
#include "chrono/functions/ChFunctionDerivative.h"
#include "chrono/functions/ChFunctionFillet3.h"
#include "chrono/functions/ChFunctionIntegral.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionLambda.h"
#include "chrono/functions/ChFunctionMirror.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionPoly23.h"
#include "chrono/functions/ChFunctionPoly345.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRepeat.h"
#include "chrono/functions/ChFunctionRotationBSpline.h"
#include "chrono/functions/ChFunctionRotationSQUAD.h"
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace chrono;

void sample(int id, const ChFunction& f, double x) {
    std::cout << "0," << id;
    for (double a : {x, f.GetVal(x), f.GetDer(x), f.GetDer2(x), f.GetDer3(x)})
        std::cout << ',' << a;
    std::cout << '\n';
}

void samples(int id, const ChFunction& f, std::initializer_list<double> xs) {
    for (double x : xs)
        sample(id, f, x);
}

void values(int id, int step, std::initializer_list<double> v) {
    std::cout << "1," << id << ',' << step;
    for (double a : v)
        std::cout << ',' << a;
    std::cout << '\n';
}

void reject(int id, int step, const std::function<void()>& call) {
    try {
        call();
    } catch (const std::exception&) {
        std::cout << "3," << id << ',' << step << '\n';
    }
}

void type(int id, const ChFunction& f) {
    std::cout << "2," << id << ',' << static_cast<int>(f.GetType()) << '\n';
}

const std::initializer_list<double> xs = {-0.5, 0., 0.25, 0.5, 1., 1.5, 2.5, 3., 4.};

int main() {
    std::cout << std::setprecision(17);

    // 1 ChFunctionConst
    ChFunctionConst c;
    values(1, 0, {c.GetConstant()});
    c.SetConstant(2.5);
    values(1, 1, {c.GetConstant()});
    samples(1, c, {-1., 3.});

    // 2 ChFunctionRamp
    ChFunctionRamp r;
    values(2, 0, {r.GetStartVal(), r.GetAngularCoeff()});
    r.SetStartVal(-1.);
    r.SetAngularCoeff(3.);
    values(2, 1, {r.GetStartVal(), r.GetAngularCoeff()});
    samples(2, r, {-2., 0.5});

    // 3 ChFunctionSine
    ChFunctionSine s;
    values(3, 0, {s.GetAmplitude(), s.GetFrequency(), s.GetAngularRate(), s.GetPhase(), s.GetShift()});
    samples(3, s, {0.7});
    ChFunctionSine s2(2., 0.5, 0.3, 1.);
    values(3, 1, {s2.GetAmplitude(), s2.GetFrequency(), s2.GetAngularRate(), s2.GetPhase(), s2.GetShift()});
    samples(3, s2, xs);
    s2.SetAngularRate(4.);
    values(3, 2, {s2.GetAmplitude(), s2.GetFrequency(), s2.GetAngularRate(), s2.GetPhase(), s2.GetShift()});
    s2.SetFrequency(1.25);
    s2.SetPhase(-0.4);
    s2.SetShift(-2.);
    s2.SetAmplitude(-1.5);
    values(3, 3, {s2.GetAmplitude(), s2.GetFrequency(), s2.GetAngularRate(), s2.GetPhase(), s2.GetShift()});
    samples(3, s2, xs);

    // 4 ChFunctionPoly
    ChFunctionPoly p;
    values(4, 0, {(double)p.GetOrder(), (double)p.GetDegree(), p.GetCoefficients()[0]});
    samples(4, p, {1.});
    p.SetCoefficients({1., -2., 0.5, 0.25});
    values(4, 1, {(double)p.GetOrder(), (double)p.GetDegree()});
    samples(4, p, xs);
    reject(4, 2, [&] { p.SetCoefficients({}); });
    values(4, 3, {(double)p.GetOrder(), p.GetCoefficients()[3]});

    // 5 ChFunctionPoly23
    ChFunctionPoly23 p23;
    values(5, 0, {p23.GetAmplitude(), p23.GetStart(), p23.GetEnd()});
    samples(5, p23, xs);
    p23.SetStartArg(1.);
    p23.SetEndArg(3.);
    p23.SetAmplitude(-2.);
    values(5, 1, {p23.GetAmplitude(), p23.GetStart(), p23.GetEnd(), p23.GetPositiveAccelerationCoeff(),
                  p23.GetNegativeAccelerationCoeff(), p23.GetVelocityCoefficient()});
    samples(5, p23, xs);

    // 6 ChFunctionPoly345 and 7 ChFunctionCycloidal
    ChFunctionPoly345 p345;
    values(6, 0, {p345.GetHeight(), p345.GetWidth()});
    p345.SetWidth(2.);
    p345.SetHeight(-3.);
    reject(6, 1, [&] { p345.SetWidth(0.); });
    reject(6, 2, [&] { p345.SetWidth(-1.); });
    values(6, 3, {p345.GetHeight(), p345.GetWidth(), p345.GetPositiveAccelerationCoeff(),
                  p345.GetNegativeAccelerationCoeff(), p345.GetVelocityCoefficient()});
    samples(6, p345, xs);
    ChFunctionCycloidal cy;
    values(7, 0, {cy.GetHeight(), cy.GetWidth()});
    cy.SetWidth(2.);
    cy.SetHeight(-3.);
    reject(7, 1, [&] { cy.SetWidth(0.); });
    reject(7, 2, [&] { cy.SetWidth(-1.); });
    values(7, 3, {cy.GetHeight(), cy.GetWidth()});
    samples(7, cy, xs);

    // 8 ChFunctionConstAcc
    ChFunctionConstAcc ca;
    auto acc = [&](int step) {
        values(8, step, {ca.GetDisplacement(), ca.GetFirstAccelerationEnd(), ca.GetSecondAccelerationStart(),
                         ca.GetDuration()});
    };
    acc(0);
    values(8, 1, {ca.GetPositiveAccelerationCoeff(), ca.GetNegativeAccelerationCoeff(), ca.GetVelocityCoefficient()});
    samples(8, ca, xs);
    ca.SetDuration(2.);
    ca.SetFirstAccelerationEnd(0.3);
    acc(2);
    ca.SetSecondAccelerationStart(0.2);
    acc(3);
    ca.SetFirstAccelerationEnd(0.6);
    acc(4);
    ca.SetAccelerationPoints(0.25, 0.75);
    ca.SetDisplacement(-2.);
    acc(5);
    samples(8, ca, xs);
    reject(8, 6, [&] { ca.SetAccelerationPoints(0.8, 0.2); });
    reject(8, 7, [&] { ca.SetFirstAccelerationEnd(1.5); });
    reject(8, 8, [&] { ca.SetSecondAccelerationStart(-0.1); });
    reject(8, 9, [&] { ca.SetDuration(-1.); });
    reject(8, 10, [&] { ca.SetAccelerationPoints(0.5, 1.5); });
    acc(11);
    ChFunctionConstAcc ca2(1.5, 0.2, 0.9, 3.);
    values(8, 12, {ca2.GetDisplacement(), ca2.GetFirstAccelerationEnd(), ca2.GetSecondAccelerationStart(),
                   ca2.GetDuration()});
    samples(8, ca2, xs);
    // The C++ accepts a zero duration despite its message.
    ca.SetDuration(0.);
    acc(13);

    // 9 ChFunctionFillet3
    ChFunctionFillet3 fl;
    auto fil = [&](int step) {
        values(9, step, {fl.GetWidth(), fl.GetStartVal(), fl.GetEndVal(), fl.GetStartDer(), fl.GetEndDer()});
    };
    fil(0);
    samples(9, fl, {0.5});
    fl.SetWidth(2.);
    fl.SetStartVal(1.);
    fl.SetEndVal(3.);
    fl.SetStartDer(0.5);
    fl.SetEndDer(-1.);
    fil(1);
    samples(9, fl, xs);
    fl.Setup();
    // Setup leaves seven entries of its 4x4 matrix uninitialized, so the
    // cubic inside the interval is indeterminate: print only the ends.
    samples(9, fl, {-0.5, 0., 2., 2.5});
    reject(9, 2, [&] { fl.SetWidth(-1.); });
    fil(3);
    // Only a negative width throws. With a zero width Setup solves a singular
    // system, but the samples at the ends do not read the cubic.
    ChFunctionFillet3 fz;
    fz.SetStartVal(1.);
    fz.SetEndVal(3.);
    fz.SetWidth(0.);
    values(9, 4, {fz.GetWidth(), fz.GetStartVal(), fz.GetEndVal()});
    fz.Setup();
    samples(9, fz, {-0.5, 0., 0.5});

    // 10 ChFunctionSineStep
    ChFunctionSineStep ss({1., 3.}, {3., 1.});
    samples(10, ss, xs);
    ss.SetFirstPoint({0., 0.});
    samples(10, ss, xs);
    ss.SetSecondPoint({2., 5.});
    samples(10, ss, xs);

    // 11 ChFunctionConstJerk
    ChFunctionConstJerk cj;
    double q0, q1, v0, v1;
    cj.GetBoundaryConditions(q0, q1, v0, v1);
    values(11, 0, {cj.GetDuration(), cj.GetDisplacement(), q0, q1, v0, v1});
    samples(11, cj, {0.5});
    cj.Setup(2., -1., 1., 2., 4.);
    cj.GetBoundaryConditions(q0, q1, v0, v1);
    values(11, 1, {cj.GetDuration(), cj.GetDisplacement(), q0, q1, v0, v1});
    samples(11, cj, xs);

    // 12 ChFunctionInterp
    ChFunctionInterp in;
    samples(12, in, {0.5});
    in.AddPoint(1., 2.);
    in.AddPoint(-1., -3.);
    in.AddPoint(0.3, 0.7);
    in.AddPoint(2.5, -1.);
    reject(12, 0, [&] { in.AddPoint(0.3, 9.); });
    in.AddPoint(1., 0.1, true);
    values(12, 1, {in.GetStart(), in.GetEnd(), in.GetMax(), in.GetMin(), (double)in.GetTable().size()});
    {
        std::cout << "1,12,2";
        for (auto& pt : in.GetTable())
            std::cout << ',' << pt.first << ',' << pt.second;
        std::cout << '\n';
    }
    // Interior knots after a lookup to their left, then from the right.
    samples(12, in, {0.2, 0.3, 1., 1.4, 1., 0.3, -1., 2.5, -2., 3.});
    in.SetExtrapolate(true);
    samples(12, in, {-2., 3., 0.3});
    in.Reset();
    samples(12, in, {0.5});
    in.AddPoint(0., 1.);
    samples(12, in, {-1., 0., 1.});
    in.AddPoint(2., 5.);
    in.AddPoint(1., 0.);
    samples(12, in, {-1., 0.5, 1., 1.5, 3.});

    // 13 ChFunctionLambda
    ChFunctionLambda la;
    la.SetFunction([](double x) { return x * x * x; });
    samples(13, la, {0.5, 2.});

    // 14 ChFunctionMirror, 15 ChFunctionRepeat and 16 ChFunctionOperator
    auto poly = chrono_types::make_shared<ChFunctionPoly>();
    poly->SetCoefficients({0.5, 1., -0.25});
    ChFunctionMirror mi;
    values(14, 0, {mi.GetMirrorAxis()});
    samples(14, mi, {1.});
    mi.SetOperandFunction(poly);
    mi.SetMirrorAxis(1.5);
    values(14, 1, {mi.GetMirrorAxis()});
    samples(14, mi, xs);
    ChFunctionRepeat re;
    values(15, 0, {re.GetSliceStart(), re.GetSliceWidth(), re.GetSliceShift()});
    samples(15, re, {1.});
    re.SetRepeatedFunction(poly);
    re.SetSliceStart(0.5);
    re.SetSliceWidth(1.25);
    re.SetSliceShift(0.3);
    values(15, 1, {re.GetSliceStart(), re.GetSliceWidth(), re.GetSliceShift()});
    samples(15, re, xs);
    ChFunctionOperator op;
    values(16, 0, {(double)op.GetOperationType()});
    auto ramp = chrono_types::make_shared<ChFunctionRamp>(1., 2.);
    op.SetFirstOperandFunction(poly);
    op.SetSecondOperandFunction(ramp);
    for (int k = 0; k <= 9; k++) {
        op.SetOperationType(static_cast<ChFunctionOperator::OpType>(k));
        values(16, 1 + k, {(double)op.GetOperationType()});
        samples(16, op, {0.25, 1.5});
    }

    // 17 rotation B-spline and 18 SQUAD knot maps
    std::vector<ChQuaternion<>> q = {QUNIT, {0.8, 0.6, 0., 0.}, {0.5, 0.5, 0.5, -0.5}, {-0.6, 0., 0.8, 0.},
                                     {0.8, 0., 0., -0.6}};
    ChVectorDynamic<> kb(8);
    kb << -2., -2., -2., -1., 2., 3., 3., 3.;
    ChFunctionRotationBSpline rb(2, q, &kb);
    values(17, 0, {(double)rb.GetOrder(), (double)rb.GetClosed(), (double)rb.Rotations().size(),
                   (double)rb.Knots().size()});
    for (double u : {-0.5, 0., 0.25, 1., 1.75})
        values(17, 1, {u, rb.ComputeKnotUfromU(u), rb.ComputeUfromKnotU(u)});
    ChVectorDynamic<> ks(5);
    ks << -2., -1., 0.5, 1., 4.;
    ChFunctionRotationSQUAD rs(q, &ks);
    values(18, 0, {(double)rs.GetClosed(), (double)rs.Rotations().size(), (double)rs.Knots().size()});
    for (double u : {-0.5, 0., 0.25, 1., 1.75})
        values(18, 1, {u, rs.ComputeKnotUfromU(u), rs.ComputeUfromKnotU(u)});

    // GetType of each class
    type(1, c);
    type(2, r);
    type(3, s);
    type(4, p);
    type(5, p23);
    type(6, p345);
    type(7, cy);
    type(8, ca);
    type(9, fl);
    type(10, ss);
    type(11, cj);
    type(12, in);
    type(13, la);
    type(14, mi);
    type(15, re);
    type(16, op);
    ChVectorDynamic<> cb(3);
    cb << 0., 1., 0.5;
    ChFunctionBSpline bs(2, cb);
    type(19, bs);
    ChFunctionDerivative de;
    type(20, de);
    ChFunctionIntegral ig;
    type(21, ig);
    ChFunctionSequence sq;
    type(22, sq);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
