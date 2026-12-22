#!/usr/bin/env bash
# bash line-bezier.sh BUILD OUT [REWRITE_DIR]
# Capture original ChLineBezier properties and by-pointer JSON fields.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/line-bezier.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChLineBezier.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
using Points = std::vector<ChVector3d>;
// ChBezierCurve::ArchiveIn targets static const tolerances and omits
// m_closed. Read the same fields with Chrono into writable storage.
struct CurveFields {
    Points m_points, m_inCV, m_outCV;

    void ArchiveIn(ChArchiveIn& ar) {
        if (ar.VersionRead<ChBezierCurve>() != 0) throw std::runtime_error("version");
        size_t m_maxNumIters = 0;
        double m_sqrDistTol = 0, m_cosAngleTol = 0, m_paramTol = 0;
        ar >> CHNVP(m_points);
        ar >> CHNVP(m_inCV);
        ar >> CHNVP(m_outCV);
        ar >> CHNVP(m_maxNumIters);
        ar >> CHNVP(m_sqrDistTol);
        ar >> CHNVP(m_cosAngleTol);
        ar >> CHNVP(m_paramTol);
        if (m_maxNumIters != 50 || m_sqrDistTol != 1e-6 || m_cosAngleTol != 1e-4 || m_paramTol != 1e-5 ||
            m_points.size() < 2 || m_points.size() != m_inCV.size() || m_points.size() != m_outCV.size())
            throw std::runtime_error("invalid curve");
    }
};

struct LineFields : ChLineBezier {
    std::shared_ptr<CurveFields> m_path;
    void ArchiveIn(ChArchiveIn& ar) override {
        if (ar.VersionRead<ChLineBezier>() != 0) throw std::runtime_error("bad version");
        ChLine::ArchiveIn(ar);
        ar >> CHNVP(m_path);
        if (!m_path || int(m_path->m_points.size()) != GetComplexity() || IsClosed())
            throw std::runtime_error("bad line");
    }
};

void xyz(ChVector3d p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

void emit(int k,const ChLineBezier& source,const std::string& out) {
    std::unique_ptr<ChLineBezier> copy(source.Clone());
    auto& line=*copy;
    line.SetClosed(true);
    line.SetComplexity(88);
    auto bounds=line.GetBoundingBox();
    for (double u : {-.5, 0., .125, .25, .5, .625, .875, 1., 1.1}) {
        std::cout << k << ',' << u << ',' << line.GetComplexity() << ',' << line.IsClosed()
                  << ',' << line.Length(1) << ',' << line.Length(8);
        xyz(bounds.min);
        xyz(bounds.max);
        xyz(line.Evaluate(u));
        xyz(line.GetTangent(u));
        double t=0;
        bool converged=line.FindNearestLinePoint({u,0.2,0.1},t,0.,2e-5);
        std::cout << ',' << t << ',' << converged << '\n';
    }
    // Only write here: ChBezierCurve::ArchiveIn targets static constants.
    std::ofstream json(out+"/line-bezier-"+std::to_string(k)+".json");
    if (!json) throw std::runtime_error("opening line archive");
    ChArchiveOutJSON archive(json);
    archive << CHNVP(line);
}

int main(int argc,char** argv) {
    if (argc!=2 && argc!=3) return 1;
    std::cout << std::setprecision(17);
    if (argc==3) {
        for (int i=0;i<3;++i) {
            std::ifstream file(std::string(argv[2])+"/line-bezier-"+std::to_string(i)+".json");
            if (!file) return 2;
            ChArchiveInJSON archive(file);
            LineFields fields;
            archive >> CHNVP(fields, "line");
            const auto& data=*fields.m_path;
            auto curve=std::make_shared<ChBezierCurve>(data.m_points,data.m_inCV,data.m_outCV);
            emit(i,ChLineBezier(curve),argv[1]);
        }
        return 0;
    }
    const Points points{{0,0,0},{2,1,.25},{1,2,.5}};
    const Points in{{0,1,2},{1,-3,-2},{-2,2,.75}};
    const Points out{{0,0,5},{4,4,0},{1,2,3}};
    for (int k=0;k<2;k++) {
        auto path=std::make_shared<ChBezierCurve>(points,in,out,k!=0);
        emit(k,ChLineBezier(path),argv[1]);
    }
    auto filename=std::string(argv[1])+"/line-bezier.txt";
    std::ofstream file(filename);
    file << "4 3\n0 0 0\n1 1 .25\n2 -.25 .75\n3 1 0\n";
    file.close();
    emit(2,ChLineBezier(filename),argv[1]);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" > "$out/line-bezier.csv"
cp "$tmp/line-bezier.txt" "$out/"
for n in 0 1 2;do
    sed 's/[[:blank:]]*$//' "$tmp/line-bezier-$n.json" > "$out/line-bezier-$n.json"
done
mkdir -p "$tmp/reload"
"$tmp/reference" "$tmp/reload" "${3:-$tmp}" > "$tmp/check.csv"
cmp "$out/line-bezier.csv" "$tmp/check.csv"
for n in 0 1 2;do
    cmp "$tmp/line-bezier-$n.json" "$tmp/reload/line-bezier-$n.json"
done
