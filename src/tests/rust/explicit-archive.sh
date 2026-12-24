#!/usr/bin/env bash
# bash explicit-archive.sh BUILD OUT [REWRITTEN_DIR]
# CSV: case, frame, method, acceleration calls, time, observed penalty
# stiffness and damping, model-supplied lumping error, x[2], v[2], a[2].
# Direct callbacks supply accelerations to isolate the explicit method.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/explicit-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace chrono;

template<class T>
std::string save(T& timestepper) {
    std::ostringstream out;
    {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(timestepper);
    }
    return out.str();
}

class System : public ChIntegrableIIorder {
  public:
    double time = 0;
    int calls = 0;
    double stiffness = 0, damping = 0;
    std::array<double,2> x={.25,-.5}, v={-1.2,.7}, a={.1,-.3};
    unsigned int GetNumCoordsPosLevel() override { return 2; }
    unsigned int GetNumCoordsVelLevel() override { return 2; }
    void StateGather(ChState& X, ChStateDelta& V, double& T) override {
        for (int i=0;i<2;i++) { X(i)=x[i]; V(i)=v[i]; }
        T=time;
    }
    void StateScatter(const ChState& X, const ChStateDelta& V, double T, UpdateFlags) override {
        for (int i=0;i<2;i++) { x[i]=X(i); v[i]=V(i); }
        time=T;
    }
    void StateGatherAcceleration(ChStateDelta& A) override {
        for (int i=0;i<2;i++) A(i)=a[i];
    }
    void StateScatterAcceleration(const ChStateDelta& A) override {
        for (int i=0;i<2;i++) a[i]=A(i);
    }
    bool StateSolveA(ChStateDelta& result, ChVectorDynamic<>&, const ChState& X, const ChStateDelta& V,
                     double t, double, bool scatter, UpdateFlags flags, ChConstrParms* penalty) override {
        if (scatter) StateScatter(X,V,t,flags);
        ++calls;
        if (penalty) {
            stiffness=penalty->Ck_penalty;
            damping=penalty->Cr_penalty;
            // Probe a model-provided lumping error, independent of dynamics.
            penalty->error += .125;
        }
        result(0)=(1+std::cos(t)-3.5*X(0)-.25*V(0)+.75*X(1))/2;
        result(1)=(.5*t-2*X(1)-.125*V(1)+.75*X(0))/3;
        return true;
    }
};

template<class T>
void run(int method, int argc, char** argv) {
    for (int variant=0;variant<3;variant++){
        System model;
        int id=3*method+variant;
        auto original=std::make_shared<T>(&model);
        original->SetTime(2.5);
        original->SetConstraintsAsPenaltyON();
        if (variant==0) original->SetConstraintsAsPenaltyOFF();
        if (variant==2) original->SetConstraintsAsPenaltyON(125.,3.5);
        const bool pointer=id%2;
        auto json=pointer ? save(original) : save(*original);
        auto name="/explicit-archive-"+std::to_string(id)+".json";
        if (argc==2) std::ofstream(std::string(argv[1])+name)<<json;
        std::ifstream in(std::string(argv[argc-1])+name);
        if (!in) throw std::runtime_error("Missing "+name);
        ChArchiveInJSON archive(in);
        std::shared_ptr<T> timestepper;
        if (pointer) archive >> CHNVP(timestepper);
        else {
            timestepper=std::make_shared<T>();
            archive >> CHNVP(*timestepper,"timestepper");
        }
        const char* names[]={"EULER_EXPLICIT_I","EULER_EXPLICIT_II","EULER_SEMI_IMPLICIT",
                             "RUNGE_KUTTA","HEUN","LEAPFROG"};
        if (!timestepper || timestepper->GetTypeAsString()!=names[method] || timestepper->GetTime()!=0 ||
            timestepper->GetIntegrable() || timestepper->GetLumpingError()!=0)
            throw std::runtime_error("Unexpected restored controls");
        if ((pointer ? save(timestepper) : save(*timestepper))!=json)
            throw std::runtime_error("Changed fields "+name);
        timestepper->SetIntegrable(&model);
        for (int frame=1;frame<=16;frame++) {
            if (frame==9) timestepper->ResetLumpingError();
            timestepper->Advance(frame<=8 ? 1./32 : 1./64);
            std::cout<<id<<','<<frame<<','<<method<<','<<model.calls<<','<<timestepper->GetTime()<<','
                     <<model.stiffness<<','<<model.damping<<','<<timestepper->GetLumpingError();
            for (auto fields : {model.x,model.v,model.a}) for(double value:fields) std::cout<<','<<value;
            std::cout<<'\n';
        }
        if ((pointer ? save(timestepper) : save(*timestepper))!=json)
            throw std::runtime_error("Transient state unexpectedly archived");
    }
}
int main(int argc,char** argv){
    std::cout<<std::setprecision(17);
    run<ChTimestepperEulerExplicitIorder>(0,argc,argv);
    run<ChTimestepperEulerExplicitIIorder>(1,argc,argv);
    run<ChTimestepperEulerSemiImplicit>(2,argc,argv);
    run<ChTimestepperRungeKutta>(3,argc,argv);
    run<ChTimestepperHeun>(4,argc,argv);
    run<ChTimestepperLeapfrog>(5,argc,argv);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" "$out" "${@:3}" > "$out/explicit-archive.csv"
if [[ $# == 2 ]]; then
    sed -i 's/[[:blank:]]*$//' "$out"/explicit-archive-*.json
fi
