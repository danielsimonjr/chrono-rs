#!/usr/bin/env bash
# Usage: bash assets-visual-model.sh BUILD OUT
# ChVisualModel::Erase, EnableWireframe(bool), AddShapeFEA, GetNumShapesFEA, GetShapeFEA and
# Clear of the real class. Lines of cpp.txt:
#   erase NAME COUNT then, per remaining instance, the shape letter, the frame x and the
#     wireframe flag, after erasing shape NAME from the model A(x=1) B(x=2) A(x=3) C(x=4, wire)
#   wireframe VAL then the flag of each instance after EnableWireframe(VAL)
#   fea COUNT then the data type of each FEA shape and whether GetShapesFEA holds the second
#   shapes COUNT of GetNumShapes with four instances and the two FEA shapes
#   clear SHAPES FEA after Clear
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-visual-model.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iostream>
#include <map>
#include <memory>
#include "chrono/assets/ChVisualModel.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeFEA.h"

using namespace chrono;

struct Model {
    std::shared_ptr<ChVisualModel> model = chrono_types::make_shared<ChVisualModel>();
    std::map<std::shared_ptr<ChVisualShape>, char> names;
    std::shared_ptr<ChVisualShape> a, b, c;
    Model() {
        a = chrono_types::make_shared<ChVisualShapeBox>(1, 1, 1);
        b = chrono_types::make_shared<ChVisualShapeBox>(1, 2, 1);
        c = chrono_types::make_shared<ChVisualShapeBox>(1, 1, 3);
        names = {{a, 'A'}, {b, 'B'}, {c, 'C'}};
        model->AddShape(a, ChFrame<>(ChVector3d(1, 0, 0)));
        model->AddShape(b, ChFrame<>(ChVector3d(2, 0, 0)));
        model->AddShape(a, ChFrame<>(ChVector3d(3, 0, 0)));
        model->AddShape(c, ChFrame<>(ChVector3d(4, 0, 0)), true);
    }
    void Print() {
        std::cout << ' ' << model->GetNumShapes();
        for (unsigned int i = 0; i < model->GetNumShapes(); i++)
            std::cout << ' ' << names[model->GetShape(i)] << ' ' << model->GetShapeFrame(i).GetPos().x() << ' '
                      << model->UseWireframe(i);
        std::cout << '\n';
    }
};

int main() {
    for (char name : {'A', 'B', 'C', 'D'}) {
        Model m;
        auto shape = name == 'A' ? m.a : name == 'B' ? m.b : name == 'C' ? m.c
                                       : std::shared_ptr<ChVisualShape>(chrono_types::make_shared<ChVisualShapeBox>(1, 1, 1));
        m.model->Erase(shape);
        std::cout << "erase " << name;
        m.Print();
    }
    for (bool val : {true, false}) {
        Model m;
        m.model->EnableWireframe(val);
        std::cout << "wireframe " << val;
        for (unsigned int i = 0; i < m.model->GetNumShapes(); i++)
            std::cout << ' ' << m.model->UseWireframe(i);
        std::cout << '\n';
    }
    Model m;
    auto f0 = chrono_types::make_shared<ChVisualShapeFEA>();
    auto f1 = chrono_types::make_shared<ChVisualShapeFEA>();
    f1->SetFEMdataType(ChVisualShapeFEA::DataType::NODE_SPEED_NORM);
    m.model->AddShapeFEA(f0);
    m.model->AddShapeFEA(f1);
    std::cout << "fea " << m.model->GetNumShapesFEA();
    for (unsigned int i = 0; i < m.model->GetNumShapesFEA(); i++) {
        auto f = m.model->GetShapeFEA(i);
        std::cout << ' ' << static_cast<int>(f->GetFEMdataType());
    }
    std::cout << ' ' << (m.model->GetShapesFEA()[1] == f1) << '\n';
    std::cout << "shapes " << m.model->GetNumShapes() << '\n';
    m.model->Clear();
    std::cout << "clear " << m.model->GetNumShapes() << ' ' << m.model->GetNumShapesFEA() << '\n';
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
(cd "$root/src" && "$tmp/reference") > "$out/cpp.txt"
