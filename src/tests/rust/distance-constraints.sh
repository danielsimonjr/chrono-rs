#!/usr/bin/env bash
# Usage: bash distance-constraints.sh BUILD OUT
# Per row model, stage, scale, clamp (-1 means off), interval, time, x,
# v, trial velocity, multipliers, initial Qc and R, gap and scaled/clamped C,
# Ct, Cq*v, Cq'*L, centered/forward bias, then Jacobian in column order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/distance.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"

using namespace chrono;

void emit(ChVectorConstRef value) {
    for (int i = 0; i < value.size(); ++i)
        std::cout << ',' << value[i];
}

void initialize(ChSystemNSC& sys, int model) {
    sys.SetNumThreads(1,1,1);
    for (int i = 0; i < 3; ++i) {
        auto b = std::make_shared<ChBody>();
        b->SetFixed(i == 1);
        b->SetMass(1.25 + i);
        b->SetInertiaXX({0.75+i,1.5+i,2.25+i});
        sys.AddBody(b);
    }
    auto link = [&](int a, int b, ChVector3d ra, ChVector3d rb, double length, int mode) {
        auto rod = std::make_shared<ChLinkDistance>();
        rod->Initialize(sys.GetBodies()[a], sys.GetBodies()[b], true, ra, rb, false, length,
                        static_cast<ChLinkDistance::Mode>(mode));
        sys.AddLink(rod);
    };
    link(0,1,{0.25,-0.125,0.375},{0.75,0.25,0},1.5,model);
    link(0,2,{-0.5,0.25,0.125},{0.125,0.5,0.25},2.125,model == 0 ? 0 : 3-model);
    link(2,1,{0,0,0},{0,0,0},2.25,0);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    sys.DescriptorPrepareInject();
    if (sys.GetNumConstraints()!=3 || sys.GetNumCoordsVelLevel()!=12)
        throw std::runtime_error("incorrect state dimensions");
}

void rows(ChSystemNSC& sys, int model) {
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys);
    sys.StateSetup(x,v,a);
    ChVectorDynamic<> w(12), lambda(3), qc(3), r(12);
    lambda << -0.75, 2.25, 0.125;
    qc << 0.125, -0.25, 0.375;
    for (int i=0; i<12; ++i) {
        r[i] = i*0.0625 - 0.25;
        w[i] = (5-i)*0.375;
    }
    for (int stage=0; stage<4; ++stage) {
        const double t = stage == 3 ? 1e8 : 0.125*stage;
        const double interval = stage==0 ? 0. : stage==3 ? 1e-8 : 0.00025;
        for (int i=0; i<2; ++i) {
            x.segment<3>(7*i) = ChVector3d(-0.5+2.875*i, 0.25+stage*0.25, 0.25*i-0.125*stage).eigen();
            auto q = QuatFromAngleY(0.3+0.4*i)*QuatFromAngleX(-0.2*stage+0.1);
            x.segment<4>(7*i+3) = q.eigen();
        }
        for (int i=0; i<12; ++i)
            v[i] = (i-6)*0.25+0.125*stage;
        sys.StateScatter(x,v,t,UpdateFlags::UPDATE_ALL);
        for (double scale : {-1.25,0.75}) {
            double clamp = stage == 0 ? -1. : 0.25;
            ChVectorDynamic<> gap(3), c(qc), ct(qc), product(qc), transpose(r), bias(qc), ahead(qc);
            gap.setZero();
            sys.LoadConstraint_C(gap,1.,0.);
            sys.LoadConstraint_C(c,scale,2.,clamp>=0,clamp);
            sys.LoadConstraint_Ct(ct,scale,3.);
            sys.LoadConstraint_Cqv(product,w,scale);
            sys.LoadResidual_CqL(transpose,lambda,scale);
            sys.LoadConstraint_Bias(bias,x,v,t,scale,interval,false,UpdateFlags::UPDATE_ALL);
            sys.LoadConstraint_Bias(ahead,x,v,t,scale,interval,true,UpdateFlags::UPDATE_ALL);
            std::cout << model << ',' << stage << ',' << scale << ',' << clamp << ',' << interval << ',' << t;
            emit(x);
            emit(v);
            emit(w);
            emit(lambda);
            emit(qc);
            emit(r);
            emit(gap);
            emit(c);
            emit(ct);
            emit(product);
            emit(transpose);
            emit(bias);
            emit(ahead);
            for (int k=0; k<12; ++k) {
                ChVectorDynamic<> basis(12), column(3);
                basis.setZero();
                column.setZero();
                basis[k] = 1;
                sys.LoadConstraint_Cqv(column,basis,1.);
                emit(column);
            }
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int model : {0,1,2}) {
        ChSystemNSC sys;
        initialize(sys,model);
        rows(sys,model);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/distance.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/distance"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$out/distance" > "$out/distance-constraints.csv"
