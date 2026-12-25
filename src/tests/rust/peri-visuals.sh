#!/usr/bin/env bash
# Usage: bash peri-visuals.sh BUILD OUT [chrono_rs.wasm]
# The ChGlyphs classes of Chrono::Peridynamics on a cloud of 3 x 3 x 2 nodes
# 0.1 m apart (horizon 0.15 m, collision radius 0.01 m, volume 1e-3 m3, mass
# 1 kg; nodes 0 and 5 fixed, nodes 2 and 15 boundary but in the liquid, where
# the collision points of the other nodes would touch them), in a ChSystemNSC with
# Bullet, PSOR and EULER_IMPLICIT_LINEARIZED, gravity (0, 0, -9.81), steps of
# 1/256 s, initial velocity (3 x, -y, 2 z) x rate of the free nodes.
# The nodes lie in one array, so that their address order is their index.
# Scene 0: ChMatterPeriBB, ChVisualPeriBB, ChVisualPeriBBBonds.
# Scene 1: ChMatterPeriBBimplicit with fractured and broken bonds, its two
# visual classes, a colour and named ranges.
# Scene 2: ChMatterPeriLinearElastic (no broken bonds: nothing sets them).
# Scene 3: ChMatterPeriLiquid; AttachDensity writes its maximum and its name
# into the acceleration property (ChMatterPeriLiquid.h:109-111).
# Scene 4: ChMatterPeriSpringsBreakable on nine pairs of nodes 0.1 m apart on
# x and 0.5 m on y, one spring per node: a break zeroes the forces of its
# nodes in the order of the hash map (ChMatterPeriSprings.cpp:62-63).
# Scenes 1 and 4 stop at the step that breaks the first bond: the next one
# erases it inside a range loop (ChMatterPeriBBimplicit.cpp:131,
# ChMatterPeriSprings.cpp:71).
# Rows of 21 columns (unused ones 0): scene, step, kind, then
# kind 0: node glyphs, bond glyphs with the default flags, bond glyphs with
#   every flag, bonds in the map;
# kind 1, one per node glyph: node, point, colour, velocity, acceleration,
#   scalar (dilation or density), is_colliding, is_boundary, is_fluid,
#   is_requiring_bonds;
# kind 2 and 3, one per bond glyph with the default and with every flag:
#   nodes a and b, point, vector, colour;
# kind 4 at step 0, one per attached property: order, name (0 Velocity,
#   1 Acceleration, 2 Dilation, 3 Density, 4 speed, 5 push, 6 none), min, max;
# kind 5, scene 1: the node glyphs with draw_colliding alone, one node per
#   row; kind 6 with draw_noncolliding alone;
# kind 7, scenes 0 to 2, one per bond: a, b, the per-bond force density of
#   the class (F_density, force_density_val, F_per_bond), state (0 active,
#   1 fractured, 2 broken).
# The dilation, density and force density of step k come from the forces at
# the start of that step. The last digits of a new run can differ: the bonds
# are summed in the order of a hash map of addresses.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-visuals.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include "chrono_peridynamics/ChMatterPeriBBimplicit.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriLiquid.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;
constexpr double dt=1./256.;
using Row=std::vector<double>;

void put(int scene,int step,int kind,Row v){
    v.insert(v.begin(),{(double)scene,(double)step,(double)kind});
    if(v.size()>21) throw std::runtime_error("row");
    v.resize(21,0.);
    for(size_t i=0;i<v.size();i++) std::cout<<(i?",":"")<<v[i];
    std::cout<<'\n';
}
void add(Row& r,const ChVector3d& v){r.insert(r.end(),{v.x(),v.y(),v.z()});}
void add(Row& r,const ChColor& c){r.insert(r.end(),{c.R,c.G,c.B});}
int name(const std::string& s){
    const char* all[]={"Velocity","Acceleration","Dilation","Density","speed","push",""};
    for(int i=0;i<7;i++) if(s==all[i]) return i;
    throw std::runtime_error("name "+s);
}
template<class V> struct Open : V {
    using V::V;
    void refresh(){V::Update(nullptr,ChFrame<>());}
    std::vector<ChColor>& hues(){return *this->colors;}
    std::vector<ChVector3d>& arrows(){return *this->vectors;}
};
int state(const ChMatterDataPerBondBBimplicit& b){return (int)b.state;}
template<class B> int state(const B& b){return b.broken?2:0;}
int state(const ChMatterDataPerBond&){return 0;}
double density(const ChMatterDataPerBondBB& b){return b.F_density;}
double density(const ChMatterDataPerBondBBimplicit& b){return b.force_density_val;}
double density(const ChMatterDataPerBondLinearElastic& b){return b.F_per_bond;}
double density(const ChMatterDataPerBond&){return 0;}  // no such member
template<class V> void every(V& v){
    if constexpr(std::is_base_of_v<ChVisualPeriBBimplicitBonds,V>) v.draw_active=v.draw_fractured=true;
    else v.draw_unbroken=true;
}

// The liquid has no visual class of its bonds.
struct None {};

template<class M> struct Scene {
    ChSystemNSC sys;
    std::vector<ChNodePeri> store{18};
    std::shared_ptr<ChPeridynamics> cloud=chrono_types::make_shared<ChPeridynamics>();
    std::shared_ptr<M> matter=chrono_types::make_shared<M>();
    int id(const ChNodePeri* p){return (int)(p-store.data());}
    void start(double rate){
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0,0,-9.81});
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        auto solver=chrono_types::make_shared<ChSolverPSOR>();
        solver->SetMaxIterations(20000);
        solver->SetTolerance(1e-15);
        sys.SetSolver(solver);
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        sys.Add(cloud);
        cloud->AddMatter(matter);
        for(int i=0;i<18;i++){
            auto& n=store[i];
            ChVector3d p(.1*(i%3),.1*(i/3%3),.1*(i/9));
            if(std::is_same_v<M,ChMatterPeriSpringsBreakable>) p=ChVector3d(.1*(i%2),.5*(i/2),0);
            n.SetX0(p); n.SetPos(p); n.SetMass(1.); n.volume=1e-3;
            n.is_fluid=false; n.h_rad=.15; n.coll_rad=.01; n.vol_size=.1;
            n.is_boundary=(i==2||i==15)&&!std::is_same_v<M,ChMatterPeriLiquid>;
            n.SetFixed(i==0||i==5);
            if(!n.IsFixed()) n.SetPosDt(ChVector3d(3*p.x(),-p.y(),2*p.z())*rate);
            std::shared_ptr<ChNodePeri> shared(&n,[](ChNodePeri*){});
            cloud->AddNode(shared); matter->AddNode(shared);
        }
        ChPeridynamics::SetupInitialBonds(&sys,cloud);
    }
    template<class V,class B> void run(int scene,int steps,V& nodes,B& bonds,bool stop){
        auto props=nodes.getProperties();
        for(size_t k=0;k<props.size();k++){
            auto s=dynamic_cast<ChPropertyScalar*>(props[k]);
            auto v=dynamic_cast<ChPropertyVector*>(props[k]);
            put(scene,0,4,{(double)k,(double)name(props[k]->name),s?s->min:v->min,s?s->max:v->max});
        }
        for(int step=0;step<=steps;step++){
            if(step) sys.DoStepDynamics(dt);
            nodes.refresh();
            std::vector<std::pair<int,int>> pairs;
            std::vector<Row> rows;
            auto sorted=[&](int kind){std::sort(rows.begin(),rows.end()); for(auto& r:rows) put(scene,step,kind,r);
                int n=(int)rows.size(); rows.clear(); return n;};
            auto draw=[&](bool all){
                if constexpr(!std::is_same_v<B,None>){
                B copy(bonds); if(all) every(copy);
                copy.refresh();
                size_t k=0;
                for(auto& [key,b]:matter->GetMapOfBonds()){
                    int s=state(b);
                    if(!(all||s==2)) continue;
                    Row r{(double)id(b.nodeA),(double)id(b.nodeB)};
                    add(r,copy.points[k]); add(r,copy.arrows()[k]); add(r,copy.hues()[k]);
                    rows.push_back(r); k++;
                }
                if(copy.points.size()!=k) throw std::runtime_error("bond count");
                }
            };
            draw(false); int few=(int)rows.size(); rows.clear();
            draw(true); int many=(int)rows.size(); rows.clear();
            put(scene,step,0,{(double)nodes.points.size(),(double)few,(double)many,(double)matter->GetNbonds()});
            size_t k=0;
            for(auto& [n,data]:matter->GetMapOfNodes()){
                Row r{(double)id(n)};
                add(r,nodes.points[k]); add(r,nodes.hues()[k]);
                add(r,dynamic_cast<ChPropertyVector*>(props[0])->data[k]);
                add(r,dynamic_cast<ChPropertyVector*>(props[1])->data[k]);
                r.push_back(props.size()>2?dynamic_cast<ChPropertyScalar*>(props[2])->data[k]:0.);
                r.insert(r.end(),{(double)n->is_colliding,(double)n->is_boundary,(double)n->is_fluid,
                    (double)n->is_requiring_bonds});
                rows.push_back(r); k++;
            }
            sorted(1);
            draw(false); sorted(2);
            draw(true); sorted(3);
            if constexpr(std::is_same_v<M,ChMatterPeriBBimplicit>) for(int kind:{5,6}){
                Open<ChVisualPeriBBimplicit> v(matter);
                (kind==5?v.draw_noncolliding:v.draw_colliding)=false;
                v.refresh();
                for(auto& p:v.points) for(auto& n:store) if(n.GetPos()==p) rows.push_back({(double)id(&n)});
                if(rows.size()!=v.points.size()) throw std::runtime_error("node match");
                sorted(kind);
            }
            bool broke=false;
            for(auto& [key,b]:matter->GetMapOfBonds()){
                if(scene<3) rows.push_back({(double)id(b.nodeA),(double)id(b.nodeB),density(b),(double)state(b)});
                broke|=state(b)==2;
            }
            sorted(7);
            if(stop&&broke) break;
        }
    }
};

int main(){
    std::cout<<std::setprecision(17);
    {
        Scene<ChMatterPeriBB> s;
        s.matter->SetYoungModulus(2e4); s.matter->damping=.002; s.matter->max_stretch=.05;
        s.start(3);
        Open<ChVisualPeriBB> n(s.matter); n.AttachVelocity(); n.AttachAcceleration();
        Open<ChVisualPeriBBBonds> b(s.matter);
        s.run(0,12,n,b,false);
    }
    {
        Scene<ChMatterPeriBBimplicit> s;
        s.matter->SetYoungModulus(2e4); s.matter->damping=.002;
        s.matter->max_stretch_fracture=.03; s.matter->max_stretch_break=.09;
        s.start(3);
        Open<ChVisualPeriBBimplicit> n(s.matter);
        n.SetColor(ChColor(.2f,.4f,.6f));
        n.AttachVelocity(-2,3,"speed"); n.AttachAcceleration(-4,5,"push");
        Open<ChVisualPeriBBimplicitBonds> b(s.matter);
        s.run(1,12,n,b,true);
    }
    {
        Scene<ChMatterPeriLinearElastic> s;
        s.matter->SetYoungModulusPoisson(2e4,.3);
        s.start(1);
        Open<ChVisualPeriLinearElastic> n(s.matter); n.AttachVelocity(); n.AttachAcceleration(); n.AttachDilation();
        Open<ChVisualPeriLinearElasticBonds> b(s.matter);
        s.run(2,8,n,b,false);
    }
    {
        Scene<ChMatterPeriLiquid> s;
        s.matter->viscosity=.01; s.matter->pressure_stiffness=.5; s.matter->density=1000;
        s.start(1);
        Open<ChVisualPeriLiquid> n(s.matter);
        n.SetColor(ChColor(.2f,.4f,.6f));
        n.AttachVelocity(); n.AttachAcceleration(); n.AttachDensity();
        None b;
        s.run(3,8,n,b,false);
    }
    {
        Scene<ChMatterPeriSpringsBreakable> s;
        s.matter->k=600; s.matter->r=4; s.matter->max_stretch=.06;
        s.start(3);
        Open<ChVisualPeriSpringsBreakable> n(s.matter); n.AttachVelocity(); n.AttachAcceleration();
        Open<ChVisualPeriSpringsBreakableBonds> b(s.matter);
        s.run(4,12,n,b,true);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriBBimplicit,ChMatterPeriLinearElastic,ChMatterPeriLiquid,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-visuals.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_visuals.mjs" "$3" "$out/peri-visuals.csv"
fi
