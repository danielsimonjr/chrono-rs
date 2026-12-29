#!/usr/bin/env bash
# Usage: bash core-factory.sh BUILD OUT [REWRITTEN_SEQUENCE.json]
# cpp.csv contains exact factory tags, version, traits and archive methods.
# sample.csv exercises a shared ChFunctionRamp created by registered name.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if [[ -n ${3:-} && "$3" -ef "$out/core-factory.json" ]]; then
    echo "Use a separate output directory when checking an exported sequence." >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-factory.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include "chrono/physics/ChAssembly.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChForce.h"
#include "chrono/physics/ChMarker.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionConstAcc.h"
#include "chrono/functions/ChFunctionCycloidal.h"
#include "chrono/functions/ChFunctionFillet3.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionPoly23.h"
#include "chrono/functions/ChFunctionPoly345.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationAxis.h"
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMask.h"
#include "chrono/solver/ChConstraintTwoBodies.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/physics/ChPhysicsItem.h"
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChVariablesBodyOwnMass.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace chrono;

template<class T>
void probe(const std::string& tag) {
    auto id = std::type_index(typeid(T));
    auto cls = ChClassFactory::GetClass(tag);
    if (!cls || !ChClassFactory::IsClassRegistered(tag) || !ChClassFactory::IsClassRegistered(id) ||
        cls->get_type_index()!=id || cls->get_tag_name()!=tag || ChClassFactory::GetClassTagName(id)!=tag)
        throw std::runtime_error(tag);
    std::cout << tag << ',' << class_factory::ChClassVersion<T>::version
        << ',' << cls->is_polymorphic() << ',' << cls->is_default_constructible()
        << ',' << cls->is_abstract() << ',' << cls->has_ArchiveInConstructor()
        << ',' << cls->has_ArchiveIn() << ',' << cls->has_ArchiveOutConstructor()
        << ',' << cls->has_ArchiveOut() << ',' << cls->has_GetTag()
        << ',' << ChDetect_SetTag<T>::value << ',' << ChDetect_ArchiveContainerName<T>::value << '\n';
}

int main(int argc, char** argv) {
    probe<ChAssembly>("ChAssembly");
    probe<ChBody>("ChBody");
    probe<ChBodyAuxRef>("ChBodyAuxRef");
    probe<ChBodyEasyBox>("ChBodyEasyBox");
    probe<ChBodyEasyClusterOfSpheres>("ChBodyEasyClusterOfSpheres");
    probe<ChBodyEasyConvexHull>("ChBodyEasyConvexHull");
    probe<ChBodyEasyConvexHullAuxRef>("ChBodyEasyConvexHullAuxRef");
    probe<ChBodyEasyCylinder>("ChBodyEasyCylinder");
    probe<ChBodyEasyEllipsoid>("ChBodyEasyEllipsoid");
    probe<ChBodyEasyMesh>("ChBodyEasyMesh");
    probe<ChBodyEasySphere>("ChBodyEasySphere");
    probe<ChConstraintTwoBodies>("ChConstraintTwoBodies");
    probe<ChForce>("ChForce");
    probe<ChFunctionConst>("ChFunctionConst");
    probe<ChFunctionConstAcc>("ChFunctionConstAcc");
    probe<ChFunctionCycloidal>("ChFunctionCycloidal");
    probe<ChFunctionFillet3>("ChFunctionFillet3");
    probe<ChFunctionOperator>("ChFunctionOperator");
    probe<ChFunctionPoly>("ChFunctionPoly");
    probe<ChFunctionPoly23>("ChFunctionPoly23");
    probe<ChFunctionPoly345>("ChFunctionPoly345");
    probe<ChFunctionPositionXYZFunctions>("ChFunctionPositionXYZFunctions");
    probe<ChFunctionRamp>("ChFunctionRamp");
    probe<ChFunctionRotationAxis>("ChFunctionRotationAxis");
    probe<ChFunctionSequence>("ChFunctionSequence");
    probe<ChFunctionSine>("ChFunctionSine");
    probe<ChLinkLock>("ChLinkLock");
    probe<ChLinkLockPrismatic>("ChLinkLockPrismatic");
    probe<ChLinkLockRevolute>("ChLinkLockRevolute");
    probe<ChLinkLockSpherical>("ChLinkLockSpherical");
    probe<ChLinkMask>("ChLinkMask");
    probe<ChLinkMaskLF>("ChLinkMaskLF");
    probe<ChLinkMate>("ChLinkMate");
    probe<ChLinkMateGeneric>("ChLinkMateGeneric");
    probe<ChLinkMotorRotationAngle>("ChLinkMotorRotationAngle");
    probe<ChLinkMotorRotationSpeed>("ChLinkMotorRotationSpeed");
    probe<ChLinkMotorRotationTorque>("ChLinkMotorRotationTorque");
    probe<ChLinkRSDA>("ChLinkRSDA");
    probe<ChLinkRevolute>("ChLinkRevolute");
    probe<ChLinkTSDA>("ChLinkTSDA");
    probe<ChMarker>("ChMarker");
    probe<ChPhysicsItem>("ChPhysicsItem");
    probe<ChSolverADMM>("ChSolverADMM");
    probe<ChSolverAPGD>("ChSolverAPGD");
    probe<ChSolverBB>("ChSolverBB");
    probe<ChSolverPJacobi>("ChSolverPJacobi");
    probe<ChSolverPSOR>("ChSolverPSOR");
    probe<ChSystemDescriptor>("ChSystemDescriptor");
    probe<ChSystemNSC>("ChSystemNSC");
    probe<ChSystemSMC>("ChSystemSMC");
    probe<ChTimestepperHHT>("ChTimestepperHHT");
    probe<ChTriangleMeshConnected>("ChTriangleMeshConnected");
    probe<ChVariablesBodyOwnMass>("ChVariablesBodyOwnMass");
    if (ChClassFactory::GetClass("ChFunction") || ChClassFactory::IsClassRegistered("chbody"))
        return 1;
    {
        ChFunctionRamp* ptr = nullptr;
        ChClassFactory::create("ChFunctionRamp", &ptr);
        auto ramp = std::shared_ptr<ChFunctionRamp>(ptr);
        ramp->SetStartVal(2.);
        ramp->SetAngularCoeff(-.5);
        ChFunctionSequence sequence;
        sequence.InsertFunct(ramp,1.);
        sequence.InsertFunct(ramp,2.);
        std::ofstream out(argv[1]);
        ChArchiveOutJSON archive(out);
        archive << CHNVP(sequence);
    }
    ChFunctionSequence sequence;
    std::ifstream in(argv[argc-1]);
    ChArchiveInJSON archive(in);
    archive >> CHNVP(sequence);
    auto ramp = std::dynamic_pointer_cast<ChFunctionRamp>(sequence.GetFunction(1));
    if (!ramp || ramp != sequence.GetFunction(2)) return 2;
    std::ofstream samples(argv[2]);
    samples << std::setprecision(17);
    for (int phase=0; phase<2; ++phase) {
        if (phase) {
            ramp->SetAngularCoeff(3.);
            sequence.Setup();
        }
        for (double t : {0.,.5,1.,1.5,2.75})
            samples << phase << ',' << t << ',' << sequence.GetVal(t) << ',' << sequence.GetDer(t) << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out/core-factory.json" "$out/sample.csv" "${3:-$out/core-factory.json}" > "$out/cpp.csv"
sed 's/[[:space:]]*$//' "$out/core-factory.json" > "$tmp/clean"
mv "$tmp/clean" "$out/core-factory.json"
