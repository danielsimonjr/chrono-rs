#!/usr/bin/env bash
# Usage: bash core-rebind.sh BUILD OUT [EXPORTED_DIRECTORY]
# Three separate ChArchiveJSON documents. Optional input is a set of
# rewritten owner/client/flat files with identical state and external IDs.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
input=$(realpath "${3:-$out}")
if [[ -n ${3:-} && "$input" == "$out" ]]; then
    echo "Use a separate directory when reading an export" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/rebind.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>

using namespace chrono;
using F = std::shared_ptr<ChFunction>;
using Op = ChFunctionOperator;

F create(const std::string& type) {
    ChFunction* raw = nullptr;
    ChClassFactory::create(type, &raw);
    F f(raw);
    auto base = ChCastingMap::Convert(type, std::type_index(typeid(ChFunction*)), std::shared_ptr<void>(f));
    auto by_name = ChCastingMap::Convert(type, "ChFunction", std::shared_ptr<void>(f));
    if (by_name.get() != raw || by_name.owner_before(f) || f.owner_before(by_name) ||
        base.get() != raw || base.owner_before(f) || f.owner_before(base) ||
        ChClassFactory::GetClassTagName(typeid(*raw)) != type)
        throw std::runtime_error(type);
    return f;
}

F op(Op::OpType kind, F a, F b) {
    auto f = std::dynamic_pointer_cast<Op>(create("ChFunctionOperator"));
    f->SetOperationType(kind);
    f->SetFirstOperandFunction(a);
    f->SetSecondOperandFunction(b);
    return f;
}

std::shared_ptr<Op> operation(F f) {
    auto result = std::dynamic_pointer_cast<Op>(f);
    if (!result) throw std::runtime_error("Missing operation");
    return result;
}

void write(const std::string& file, F function, F sum={}, F ramp={}) {
    std::ofstream stream(file);
    ChArchiveOutJSON out(stream);
    if (sum) out.UnbindExternalPointer(sum,17);
    if (ramp) out.UnbindExternalPointer(ramp,18);
    out << CHNVP(function);
}

F read(const std::string& file, F sum={}, F ramp={}) {
    F function;
    std::ifstream stream(file);
    ChArchiveInJSON in(stream);
    if (sum) in.RebindExternalPointer(sum,17,"ChFunctionOperator");
    if (ramp) in.RebindExternalPointer(ramp,18,"ChFunctionRamp");
    in >> CHNVP(function);
    return function;
}

int main(int argc, char** argv) {
    std::string out=argv[1], dir=argv[2];
    std::ofstream defaults(out+"/core-rebind-defaults.csv");
    defaults << std::setprecision(17);
    for (std::string type : {"ChFunctionConst","ChFunctionRamp","ChFunctionSine","ChFunctionPoly",
                             "ChFunctionPoly23","ChFunctionPoly345","ChFunctionConstAcc",
                             "ChFunctionCycloidal","ChFunctionOperator"}) {
        auto f=create(type);
        for (double t : {-.25,.125,.625,1.25})
            defaults << type << ',' << t << ',' << f->GetVal(t) << ',' << f->GetDer(t) << '\n';
    }
    {
        auto ramp=std::dynamic_pointer_cast<ChFunctionRamp>(create("ChFunctionRamp"));
        ramp->SetStartVal(1.25);
        ramp->SetAngularCoeff(-.5);
        auto c=std::make_shared<ChFunctionConst>(.375);
        auto sum=op(Op::ADD,ramp,c);
        auto owner=op(Op::MUL,sum,ramp);
        auto client=op(Op::SUB,op(Op::FUNCT,sum,ramp),op(Op::ADD,sum,std::make_shared<ChFunctionConst>(.75)));
        write(out+"/core-owner.json",owner);
        write(out+"/core-client.json",client,sum,ramp);
        write(out+"/core-flat.json",client);
    }
    // Registration is by canonical RTTI as well as by the given string.
    // Restore the original RTTI entry after unregistering the extra name.
    auto registered = ChClassFactory::GetClass("ChFunctionRamp");
    ChClassFactory::ClassRegister("TestRamp", registered);
    ChFunction* alias = nullptr;
    ChClassFactory::create("TestRamp", &alias);
    F held(alias);
    // Redirect the nested ramp definition and its back-reference to the
    // registered alias. Keep the version key of the concrete class.
    std::ifstream stream(dir + "/core-owner.json");
    std::string json((std::istreambuf_iterator<char>(stream)), {});
    const std::string tag = R"("ChFunctionRamp")";
    for (size_t pos = json.find(tag); pos != std::string::npos; pos = json.find(tag))
        json.replace(pos, tag.size(), R"("TestRamp")");
    std::istringstream redirected(json);
    ChArchiveInJSON in(redirected);
    F function;
    in >> CHNVP(function);
    auto nested = operation(function);
    if (nested->GetSecondOperandFunction() !=
        operation(nested->GetFirstOperandFunction())->GetFirstOperandFunction()) return 4;
    ChClassFactory::ClassUnregister("TestRamp");
    ChClassFactory::ClassRegister("ChFunctionRamp", registered);
    if (!std::dynamic_pointer_cast<ChFunctionRamp>(held) || held->GetVal(.5) != .5 ||
        ChClassFactory::IsClassRegistered("TestRamp")) return 3;
    auto owner=operation(read(dir+"/core-owner.json"));
    auto sum=operation(owner->GetFirstOperandFunction());
    auto ramp=std::dynamic_pointer_cast<ChFunctionRamp>(owner->GetSecondOperandFunction());
    auto c=std::dynamic_pointer_cast<ChFunctionConst>(sum->GetSecondOperandFunction());
    auto client=operation(read(dir+"/core-client.json",sum,ramp));
    auto left=operation(client->GetFirstOperandFunction());
    auto right=operation(client->GetSecondOperandFunction());
    auto flat=operation(read(dir+"/core-flat.json"));
    if (!ramp || !c || ramp!=sum->GetFirstOperandFunction() || left->GetFirstOperandFunction()!=sum ||
        right->GetFirstOperandFunction()!=sum || left->GetSecondOperandFunction()!=ramp ||
        operation(flat->GetFirstOperandFunction())->GetFirstOperandFunction()!=
        operation(flat->GetSecondOperandFunction())->GetFirstOperandFunction()) return 2;
    std::cout << std::setprecision(17);
    for (int phase=0; phase<3; ++phase) {
        if (phase==1) {
            auto r=std::dynamic_pointer_cast<ChFunctionRamp>(left->GetSecondOperandFunction());
            r->SetStartVal(-2.);
            r->SetAngularCoeff(1.5);
        }
        if (phase==2) c->SetConstant(-.125);
        for (double t : {-.5,0.,.25,1.,2.}) {
            std::cout << phase << ',' << t;
            for (F f : {F(owner),F(client),F(sum),F(ramp),F(c),F(flat)})
                std::cout << ',' << f->GetVal(t) << ',' << f->GetDer(t);
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out" "$input" > "$out/core-rebind.csv"
for file in "$out"/core-{owner,client,flat}.json; do
    sed 's/[[:space:]]*$//' "$file" > "$tmp/clean"
    mv "$tmp/clean" "$file"
done
