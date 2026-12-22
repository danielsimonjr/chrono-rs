#!/usr/bin/env bash
# Usage: bash distance-archive.sh BUILD OUT [EXPORTED_DIRECTORY]
# Write six by-value/shared ChLinkDistance JSON archives. Rebind the two
# external bodies, read the originals or exports, then reserialize and check.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
input=$(realpath "${3:-$out}")
if [[ -n ${3:-} && "$input" == "$out" ]]; then
    echo "Provide a separate input directory" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/distance-archive.cpp" <<'CPP'
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChBody.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
using namespace chrono;

using Link = std::shared_ptr<ChLinkDistance>;
using Body = std::shared_ptr<ChBody>;

std::string save(Link link, Body a, Body b, bool pointer) {
    std::ostringstream stream;
    {
        ChArchiveOutJSON out(stream);
        out.UnbindExternalPointer(a,17);
        out.UnbindExternalPointer(b,42);
        if (pointer)
            out << CHNVP(link);
        else
            out << CHNVP(*link,"link");
    }
    return stream.str();
}

Link load(const std::string& path, Body a, Body b, bool pointer) {
    std::ifstream stream(path);
    if (!stream)
        throw std::runtime_error("missing archive: "+path);
    ChArchiveInJSON in(stream);
    in.RebindExternalPointer(a,17,"ChBody");
    in.RebindExternalPointer(b,42,"ChBody");
    Link link;
    if (pointer)
        in >> CHNVP(link);
    else {
        link=std::make_shared<ChLinkDistance>();
        in >> CHNVP(*link,"link");
    }
    if (!link || link->GetBody1()!=a.get() || link->GetBody2()!=b.get())
        throw std::runtime_error("incorrect body references");
    return link;
}

int main(int argc, char** argv) {
    for (int i=0; i<6; ++i) {
        auto a=std::make_shared<ChBody>();
        auto b=std::make_shared<ChBody>();
        auto link=std::make_shared<ChLinkDistance>();
        link->Initialize(a,b,true,{0.125,-0.25,0.375},{-0.5,0.625,1.25},false,
                         1.75+i*0.125,static_cast<ChLinkDistance::Mode>(i%3));
        link->SetName("distance "+std::to_string(i));
        link->SetTag(i-2);
        link->SetChTime(0.125*i);
        link->SetDisabled(i==3);
        link->SetBroken(i==4);
        link->SetValid(i!=5);
        bool pointer=(i%2)!=0;
        std::string name="/distance-archive-"+std::to_string(i)+".json";
        auto record=save(link,a,b,pointer);
        std::ofstream(std::string(argv[1])+name) << record;
        a->SetPos({-0.25,0.5,0.75});
        b->SetPos({1.,0.25,-0.125});
        auto copy=load(std::string(argv[2])+name,a,b,pointer);
        if (save(copy,a,b,pointer)!=record)
            throw std::runtime_error("archive changed: "+name);
    }
    std::cout << "Rebound and round-tripped six distance link archives\n";
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/distance-archive.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/distance-archive"
OMP_NUM_THREADS=1 "$out/distance-archive" "$out" "$input"
sed -i 's/[[:blank:]]*$//' "$out"/distance-archive-{0..5}.json
