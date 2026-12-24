#!/usr/bin/env bash
# Run from a full Chrono checkout with Bash, Python 3, C++17 and Node >=20:
#   bash src/tests/rust/smc.sh /path/to/unpacked-wasm
#   bash src/tests/rust/smc.sh --checkout   # rust/web and an existing release Wasm build
#   bash src/tests/rust/smc.sh --shell-fixture > shell-smc.csv
#   bash src/tests/rust/smc.sh --host       # just the C++ and analytic checks
#
# The original mixed-precision material and contact algorithms run on the
# CPU for Hooke, Hertz, PlainCoulomb and Flores. Cross material and explicit
# coefficients with None, OneStep and MultiStep, Constant, DMT and Perko.
# Check the three upstream fallbacks against their canonical settings. Prescribe one
# exact contact per case and compare forces and moments at both witnesses.
# The second check runs each model with material properties and uses
# the sequential COR test's two spheres in a scalar semi-implicit Euler
# integrator with prescribed reduced radius 0.25 m. No Bullet detection,
# collision margins or full ChSystemSMC simulation are involved.
set -euo pipefail
mode=${1:?Supply the unpacked Wasm directory or --checkout or --host}
d=$(mktemp -d)
trap 'rm -rf -- "${d:?}"' EXIT
python3 - "$d" <<'PY'
from pathlib import Path
import sys
root=Path('src/chrono')
physics=root/'physics'
v=(root/'core/ChVector3.h').read_text()
material=(physics/'ChContactMaterial.h').read_text()
smc=(physics/'ChContactMaterialSMC.h').read_text()
source=(physics/'ChContactMaterialSMC.cpp').read_text()
system=(physics/'ChSystemSMC.h').read_text()
law=(physics/'ChContactSMC.cpp').read_text()
test=Path('src/tests/unit_tests/smc_contact/sequential/utest_SMC_cor_normal.cpp').read_text()

def span(text,start,stop):
    i=text.index(start)
    return text[i:text.index(stop,i)]

def method(text,start):
    return span(text,start,'\n}')+'\n}\n'

# Small vector declarations avoid the serialization and Eigen dependencies.
# Pull the actual Chrono math operators and constants from their headers.
cpp=r"""
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <type_traits>
#include "chrono/utils/ChConstants.h"
namespace chrono {
template<class Real> struct ChVector3{
    Real m_data[3];
    ChVector3(Real x=0,Real y=0,Real z=0):m_data{x,y,z}{}
    Real& x(){return m_data[0];} Real& y(){return m_data[1];} Real& z(){return m_data[2];}
    const Real& x()const{return m_data[0];} const Real& y()const{return m_data[1];} const Real& z()const{return m_data[2];}
    ChVector3 operator-() const;
    ChVector3 operator+(const ChVector3&) const;
    ChVector3 operator-(const ChVector3&) const;
    ChVector3& operator-=(const ChVector3&);
    Real Dot(const ChVector3&) const;
    Real Length()const;
    Real Length2()const;
};
using ChVector3d=ChVector3<double>;
const ChVector3d VNULL;
"""
for op in ('operator-()','operator+(','operator-(','operator-=(','Dot(','Length(','Length2('):
    start=next(line for line in v.splitlines() if line.startswith('inline ') and
               'ChVector3<Real>::'+op in line and (op not in ('operator+(','operator-(') or 'const ChVector3<Real>&' in line))
    cpp+='template<class Real>\n'+method(v,start)
cpp+='template<class Real>\n'+method(v,'ChVector3<Real> operator*(typename std::common_type<Real>::type s')
cpp+='template<class RealA,class RealB>\n'+method(v,'ChVector3<RealA> Vcross(')
cpp+=span(v,'template <class Real = double>\nstruct ChWrench','/// Alias for single-precision wrenches.')
cpp+='struct ChContactMaterial {\n'+span(material,'    float static_friction;', '  protected:')+'    ChContactMaterial();\n};\n'
cpp+=span((physics/'ChContactMaterial.cpp').read_text(),'ChContactMaterial::ChContactMaterial()','ChContactMaterial::ChContactMaterial(const')
cpp+='struct ChContactMaterialSMC : ChContactMaterial {\n'+span(smc,'    float young_modulus;', '\n};')+'\n    ChContactMaterialSMC();\n};\n'
cpp+=span(source,'ChContactMaterialSMC::ChContactMaterialSMC()','ChContactMaterialSMC::ChContactMaterialSMC(const')
cpp+='struct ChContactMaterialCompositionStrategy {\n'+span(material,'    virtual float CombineFriction(', '    /// Method to allow serialization')+'};\n'
cpp+='struct ChContactMaterialCompositeSMC {\n'+span(smc,'    float E_eff;', '\n};')+'\n};\n'
cpp+=method(source,'ChContactMaterialCompositeSMC::ChContactMaterialCompositeSMC(ChContactMaterialCompositionStrategy*')
cpp+='struct ChSystemSMC {\n'+span(system,'    enum ContactForceModel {','    /// Constructor for ChSystemSMC.')
cpp+=r"""
    double dt;
    int model=Hertz;
    bool properties=true;
    int displacement=OneStep,adhesion=Constant;
    double threshold=1e-4,impact=1;
    double GetStep()const{return dt;}
    bool UsingMaterialProperties()const{return properties;}
    ContactForceModel GetContactForceModel()const{return static_cast<ContactForceModel>(model);}
    AdhesionForceModel GetAdhesionForceModel()const{return static_cast<AdhesionForceModel>(adhesion);}
    TangentialDisplacementModel GetTangentialDisplacementModel()const{return static_cast<TangentialDisplacementModel>(displacement);}
    double GetSlipVelocityThreshold()const{return threshold;}
    double GetCharacteristicImpactVelocity()const{return impact;}
};
struct ChContactable{};
struct ChDefaultContactForceTorqueSMC {
"""
start='ChWrenchd ChDefaultContactForceTorqueSMC::CalculateForceTorque('
cpp+=span(law,start,') const {').replace('ChDefaultContactForceTorqueSMC::','')+') const;\n};\n'
cpp+=method(law,start)
cpp+=r"""
using V=ChVector3d;
std::istream& operator>>(std::istream& in,V& a){return in>>a.x()>>a.y()>>a.z();}
std::ostream& operator<<(std::ostream& out,const V& a){return out<<a.x()<<' '<<a.y()<<' '<<a.z();}
struct Body{
    double mass;
    V center,linear,spin;
    std::shared_ptr<ChContactMaterialSMC> mat=std::make_shared<ChContactMaterialSMC>();
    void read(){
        double young,poisson,mu,cr,kn,kt,gn,gt,adh,dmt;
        std::cin>>mass>>center>>linear>>spin>>young>>poisson>>mu>>cr>>kn>>kt>>gn>>gt>>adh>>dmt;
        if(young>=0){mat->young_modulus=young;mat->poisson_ratio=poisson;}
        if(mu>=0) mat->static_friction=mu;
        if(cr>=0) mat->restitution=cr;
        if(kn>=0){
            mat->kn=kn; mat->kt=kt; mat->gn=gn; mat->gt=gt;
            mat->constant_adhesion=adh;
            mat->adhesionMultDMT=dmt;
        }
    }
    V velocity(V p)const{return linear+Vcross(spin,p-center);}
};
}
using namespace chrono;
void rebound(){
    ChContactMaterialCompositionStrategy strategy;
    double time_step;
"""
# Use the same material, masses, initial y coordinates and speeds as the
# sequential test. For a head-on collision MultiStep and OneStep coincide.
for marker in ['float y_modulus =', 'float p_ratio =', 'float s_frict =',
               'time_step =', 'double srad =', 'double smass =',
               'ChVector3d spos(', 'ChVector3d init_v(', 'double t_end =']:
    cpp+=span(test,marker,';')+';\n'
cpp+=r"""
    for(int model:{ChSystemSMC::Hooke,ChSystemSMC::Hertz,ChSystemSMC::PlainCoulomb,ChSystemSMC::Flores})
    for(float cor:{0.f,.25f,.5f,.75f,1.f}){
        auto surface=std::make_shared<ChContactMaterialSMC>();
        surface->young_modulus=y_modulus;
        surface->poisson_ratio=p_ratio;
        surface->static_friction=s_frict;
        surface->restitution=cor;
        ChContactMaterialCompositeSMC mat(&strategy,surface,surface);
        // Upper sphere A and lower sphere B stay mirror images. Resolve
        // their complete encounter without reading any state from Wasm.
        double y=spos.y(),v=init_v.y();
        for(double t=0;t<t_end;t+=time_step){
            const double overlap=2*(srad-y);
            auto w=ChDefaultContactForceTorqueSMC{}.CalculateForceTorque(
                {time_step,model},{0,-1,0},{0,y-srad,0},{0,srad-y,0},{0,v,0},{0,-v,0},
                mat,overlap,srad/2,smass,smass,nullptr,nullptr);
            const double f=-w.force.y();
            v+=time_step*f/smass;
            y+=time_step*v;
            std::cout<<model<<' '<<cor<<' '<<y<<' '<<v<<' '<<f<<' '<<overlap<<'\n';
        }
    }
}
int main(int argc,char**){
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::cout<<std::setprecision(17);
    if(argc>1){rebound();return 0;}
    ChSystemSMC sys{};
    double delta,radius;
    V n,pa,pb;
    ChContactMaterialCompositionStrategy strategy;
    while(std::cin>>sys.dt>>sys.model>>sys.properties>>sys.displacement>>sys.adhesion
                  >>sys.threshold>>sys.impact>>delta>>radius>>n>>pa>>pb){
        Body a,b;
        a.read(); b.read();
        if(!std::cin) return 1;
        ChContactMaterialCompositeSMC mat(&strategy,a.mat,b.mat);
        auto va=a.velocity(pa),vb=b.velocity(pb);
        // ChBody::GetContactableMass returns GetMass even when fixed.
        auto calculate=[&](const ChSystemSMC& settings){
            return ChDefaultContactForceTorqueSMC{}.CalculateForceTorque(
                settings,n,pa,pb,va,vb,mat,delta,radius,a.mass,b.mass,nullptr,nullptr);
        };
        auto w=calculate(sys);
        // Exercise the original enum branches, then independently verify
        // each fallback on the same contact, including nonzero slip.
        auto matches=[&](ChSystemSMC canonical){
            auto expected=calculate(canonical);
            return (w.force-expected.force).Length2()==0 && (w.torque-expected.torque).Length2()==0;
        };
        if(sys.model==ChSystemSMC::Flores){
            auto other=sys; other.model=ChSystemSMC::Hooke;
            if(!matches(other)) return 2;
        }
        if(sys.adhesion==ChSystemSMC::Perko){
            auto other=sys; other.adhesion=ChSystemSMC::Constant;
            if(!matches(other)) return 3;
        }
        if(sys.displacement==ChSystemSMC::MultiStep){
            auto other=sys; other.displacement=ChSystemSMC::OneStep;
            if(!matches(other)) return 4;
        }
        auto v=vb-va;
        auto slip=(v-v.Dot(n)*n).Length();
        std::cout<<-w.force<<' '<<Vcross(pa-a.center,-w.force)<<' '
                 <<w.force<<' '<<Vcross(pb-b.center,w.force)<<' '
                 <<mat.mu_eff<<' '<<slip<<' '<<mat.E_eff<<' '<<mat.adhesion_eff<<' '
                 <<mat.adhesionMultDMT_eff<<' '<<mat.kn<<' '<<mat.kt<<' '<<mat.gn<<' '<<mat.gt<<' '<<v.Dot(n)<<'\n';
    }
}
"""
(Path(sys.argv[1])/'reference.cpp').write_text(cpp)
PY
"${CXX:-c++}" -O2 -std=c++17 -ffp-contract=off -Isrc "$d/reference.cpp" -o "$d/reference"
node --input-type=module - "$d/reference" "$mode" <<'JS'
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {execFileSync} from 'node:child_process';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';

const [exe,dir]=process.argv.slice(2);
const api=['--host','--shell-fixture'].includes(dir)?null:await import(pathToFileURL(resolve(dir==='--checkout'?'rust/web':dir,'chrono.mjs')));
const world=api?await api.createSystem(readFileSync(resolve(dir==='--checkout'?'target/wasm32-unknown-unknown/release':dir,'chrono_rs.wasm'))):null;
const zero=[0,0,0],normal=[0,0,1];
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const norm=v=>Math.hypot(...v);
const minus=v=>v.map(x=>-x);
function scene(kind,delta) {
    // Horizontal witnesses and binary dimensions isolate the force algorithm.
    const sphere={radius:1/8},x=1/8,y=-1/16;
    const layout=(a,b,radius,pa,bz)=>({
        a,b,radius,pa,pb:[pa[0],pa[1],pa[2]-delta],positionB:[pa[0],pa[1],bz-delta]
    });
    switch(kind){
        case 'spheres': return layout({radius:1/4},sphere,1/12,[0,0,1/4],3/8);
        case 'capsule': return layout({capsule:[1/16,1/2]},sphere,1/24,[0,0,5/16],7/16);
        case 'box': return layout({box:[1,1,1/4]},sphere,1/8,[x,y,1/8],1/4);
        case 'cylinder': return layout({cylinder:[1/2,1/4]},{radius:1/16},1/16,[x,y,1/8],3/16);
        case 'meshes': {
            const swept=(vertices,sweepRadius)=>({mesh:{vertices,triangles:[[0,1,2]],sweepRadius}});
            return layout(swept([[-2,-2,0],[2,-2,0],[0,2,0]],1/32),
                swept([[0,0,0],[.5,0,.5],[0,.5,.5]],1/64),.1,[x,y,1/32],3/64);
        }
    }
}
// Negative sentinels leave an upstream default untouched.
// Columns are E, nu, friction, restitution, kn, kt, gn, gt, adhesion, DMT.
const defaults=[-1,0,-1,-1,-1,0,0,0,0,0];
const materials=[
    [defaults,defaults],
    [[1e5,.25,.3,.8,11000,9000,22,7,13.25,65.4],[3e5,.1,.75,.25,83000,30000,41,4,25.3,19.8]],
    [[9.1e6,.37,.15,0,110000,220000,0,0,0,7],[2.5e7,.43,.1,.09,230000,94000,0,0,23,9]],
    [[8e4,.2,.55,1,4e4,3e4,12,2,.2,90],[5e5,.41,1,1,9e5,8e5,4,44,8,4]],
    [[139231,-.2,.01,1e-20,1.2e4,2.1e5,250,270,80,400],[621713,.45,.4,.67,4600,1800,58,30,34,600]],
    [[3.2e5,.35,0,.61,1000,1200,150,100,3,22],defaults],
    [defaults,[9e5,.31,.86,.88,13587.7,11111.4,.3,2.1,10,8]],
    [[580000,.32,.52,.72,2e4,3e4,12.1,6.9,5,90],[2.7e6,.21,.65,.96,4e4,8e4,15.5,3,10,50]],
];
const models=['hooke','hertz','plainCoulomb','flores'];
// One unit of contactable mass on each side, as returned by
// ChContactTriangleXYZ. Use the contact geometry of shell_self_contact.
if(dir==='--shell-fixture'){
    const dt=1/1024, radius=1/32;
    const body=v=>[1,...zero,...v,...zero,...defaults];
    const inputs=[],keys=[];
    for(const [code,model] of models.entries())
    for(const properties of [0,1])
    for(const [slide,speed] of [[0,0],[1,-.25],[4,.5]]){
        const delta=radius-dt*speed;
        inputs.push([dt,code,properties,1,0,1e-4,1,delta,.1,...normal,
            slide*dt,0,radius,slide*dt,0,radius-delta,
            ...body(zero),...body([slide,0,speed])].join(' '));
        keys.push([model,properties,slide,speed]);
    }
    const output=execFileSync(exe,{input:inputs.join('\n')+'\n',encoding:'utf8'}).trim().split('\n');
    assert.equal(output.length,keys.length);
    for(const [i,row] of output.entries()){
        const force=row.split(' ').map(Number).slice(6,9);
        assert(force.length===3 && force.every(Number.isFinite));
        console.log([...keys[i],...force].join(','));
    }
    process.exit(0);
}
const fallbacks={flores:0,perko:0,multiStep:0};
const maxima={},branches={clipped:0,threshold:0,atThreshold:0,capped:0,uncapped:0,frictionless:0,
    tension:0,tensionFriction:0,dampingOnly:0,coulomb:0};
let failures=0,total=0;
function check(key,error,limit){
    maxima[key]=Math.max(maxima[key]??0,error);
    assert(error<=limit,key+' error '+error+' exceeds '+limit);
}
function verifyLaw(c,values){
    const {bodies,delta,dt,radius,settings}=c;
    const {model,oneStep,adhesion,useMaterialProperties,slipThreshold,impactVelocity,effectiveRadius}=settings;
    const R=effectiveRadius??radius;
    const [{mass:ma},{mass:mb}]=bodies, mass=ma*mb/(ma+mb);
    const [mu,slip,E,constant,dmt,kn,kt,gn,gt,speed]=values.slice(12);
    const fn=values[8],ft=Math.hypot(values[6],values[7]);
    const pull=adhesion==='dmt'?dmt*Math.sqrt(R):constant, push=fn+pull;
    const plain=model==='plainCoulomb';
    assert(push>=-1e-10);
    if(!useMaterialProperties){
        // PlainCoulomb does not mass-scale the prescribed normal damping.
        const scale=plain?Math.sqrt(delta):model==='hertz'?R*Math.sqrt(delta):1;
        const raw=scale*(kn*delta-(plain?1:mass)*gn*speed);
        check('coefficientNormal',Math.abs(push-Math.max(0,raw)),1e-10);
        if(!plain){
            const trial=scale*((oneStep?kt*dt:0)+mass*gt)*slip;
            const expected=raw<0 || slip<slipThreshold?0:Math.min(trial,mu*Math.abs(fn));
            check('coefficientFriction',Math.abs(ft-expected),1e-10);
            if(!oneStep && ft>0) branches.dampingOnly++;
        }
    }else if(speed===0){
        const k=16/15*Math.sqrt(R)*E;
        const elastic=(model==='hooke'||model==='flores')?k*(mass*impactVelocity**2/k)**.2:4/3*E*Math.sqrt((plain?1:R)*delta);
        check('elastic',Math.abs(push-elastic*delta),1e-10);
    }
    if(plain){
        // PlainCoulomb regularizes the *compressive* load before adhesion.
        const expected=slip<slipThreshold?0:mu*Math.tanh(5*slip)*push;
        check('coulombFriction',Math.abs(ft-expected),1e-10);
        if(ft>0) branches.coulomb++;
    }else{
        const cap=mu*Math.abs(fn);
        assert(ft<=cap+1e-10);
        if(ft>0) branches[Math.abs(ft-cap)<1e-10?'capped':'uncapped']++;
    }
    if(fn<0){branches.tension++;if(ft>0) branches.tensionFriction++;}
    if(push===0 && speed>0){assert.equal(ft,0);branches.clipped++;}
    if(!mu){assert.equal(ft,0);branches.frictionless++;}
    if(slip<slipThreshold){assert.equal(ft,0);branches.threshold++;}
    if(slip===slipThreshold && ft>0) branches.atThreshold++;
}
// Process each model configuration independently to bound the transcript size.
for(const [code,model] of models.entries())
for(const useMaterialProperties of [true,false])
for(const displacement of [0,1,2])
for(const [law,adhesion] of ['constant','dmt','perko'].entries()){
    // C++ MultiStep currently has exactly the OneStep displacement law.
    const oneStep=displacement!==0;
    const input=[],cases=[];
    for(const kind of ['spheres','capsule','box','cylinder','meshes'])
    for(const [ma,mb,fix,delta,dt,slipThreshold,impactVelocity,effectiveRadius] of [
        [2,3,-1,1/1024,2e-5,1e-4,1,null],
        [.625,9,0,1/64,5e-4,.007,.17,.35],
        [1.25,2,1,1/64,2e-4,4e-5,5.2,1/32],
    ])
    for(const [sa,sb] of materials)
    for(const speed of [-2,-.125,0,.25,8])
    for(const slide of [0,.99*slipThreshold,slipThreshold,.005,.25,20,'spin']){
        const settings={model,useMaterialProperties,oneStep,adhesion,slipThreshold,impactVelocity,effectiveRadius};
        const {a,b,radius,pa,pb,positionB}=scene(kind,delta);
        const spin=slide==='spin',t=spin ? .15 : slide;
        const body=(shape,mass,position,id,material)=>{
            const fixed=fix===id;
            const weight=fixed?0:(id===0?-1:1)*(fix<0?.5:1);
            const v=[weight*t,0,weight*speed];
            const w=spin&&!fixed?(id===0?[.5,1,-.4]:[-1.5,2,1.125]):zero;
            return {shape,mass,position,material,fixed,v,w};
        };
        const bodies=[body(a,ma,zero,0,sa),body(b,mb,positionB,1,sb)];
        input.push([dt,code,+useMaterialProperties,displacement,law,slipThreshold,impactVelocity,
            delta,effectiveRadius??radius,...normal,...pa,...pb,...bodies.flatMap(o=>[
                o.mass,...o.position,...o.v,...o.w,...o.material,
            ])].join(' '));
        cases.push({kind,bodies,delta,dt,speed,slide,radius,pa,pb,settings});
    }
    const rows=execFileSync(exe,{input:input.join('\n')+'\n',encoding:'utf8',maxBuffer:8*1024*1024}).trim().split('\n');
    assert.equal(rows.length,cases.length);
    total+=cases.length;
    if(model==='flores') fallbacks.flores+=cases.length;
    if(adhesion==='perko') fallbacks.perko+=cases.length;
    if(displacement===2) fallbacks.multiStep+=cases.length;
    for(const [i,c] of cases.entries()){
        const {kind,bodies,delta,dt,speed,slide,radius,pa,pb,settings}=c;
        const values=rows[i].split(' ').map(Number);
        assert(values.length===22 && values.every(Number.isFinite));
        verifyLaw(c,values);
        if(!world) continue;
        world.reset();
        world.setSmc(settings);
        if(i===0) assert.deepEqual(world.smc(),settings);
        for(const {shape,mass,position,fixed,material,v,w} of bodies){
            const id=world.addBody({...shape,mass,position,fixed});
            const [young,poisson,friction,restitution,kn,kt,gn,gt,adhesion,adhesionDmt]=material;
            if(young>0) world.setHertzMaterial(id,{young,poisson});
            if(friction>=0) world.setMaterial(id,{friction,restitution});
            if(kn>=0) world.setSmcMaterial(id,{kn,kt,gn,gt,adhesion,adhesionDmt});
            if(!fixed){
                world.setVelocity(id,v);
                world.setAngularVelocity(id,w);
            }
        }
        const hits=world.contacts();
        assert.equal(hits.length,1,kind+' case '+i);
        const h=hits[0];
        check('effectiveRadius',Math.abs(h.effectiveRadius-radius),1e-15);
        check('depth',Math.abs(h.depth+delta),1e-15);
        check('normal',norm(sub(h.a===0?h.normal:minus(h.normal),normal)),1e-15);
        check('pointA',norm(sub(h.a===0?h.pointA:h.pointB,pa)),1e-15);
        check('pointB',norm(sub(h.a===0?h.pointB:h.pointA,pb)),1e-15);
        world.step(dt);
        for(const [id,{fixed,v,mass}] of bodies.entries()){
            const load=world.contactLoad(id);
            try{
                for(const [j,key] of ['force','torque'].entries()){
                    const offset=6*id+3*j;
                    const expected=values.slice(offset,offset+3);
                    const error=norm(sub(load[key],expected));
                    check(key,error,1e-8);
                    check(key+'Scaled',error/Math.max(1,norm(expected)),1e-10);
                }
                const target=v.map((u,j)=>u+(fixed?0:load.force[j]*dt/mass));
                check('velocity',norm(sub(world.state(id).velocity,target)),1e-11);
            }catch(e){
                if(failures++<3)console.error({i,kind,id,settings,delta,dt,speed,slide,load,values,message:e.message});
            }
        }
    }
}
assert(Object.values(branches).every(x=>x>0));
const trajectory=execFileSync(exe,['rebound'],{encoding:'utf8',maxBuffer:64*1024*1024}).trim().split('\n');
const rebound=[];
let cursor=0;
for(const [code,model] of models.entries())
for(const restitution of [0,.25,.5,.75,1]){
    const dt=3e-5;
    if(world){
        world.reset();
        world.setSmc({model});
        for(const sign of [1,-1]){
            const id=world.addBody({mass:1,radius:.5,position:[0,sign*.625,0]});
            world.setHertzMaterial(id,{young:2e5,poisson:.3});
            world.setMaterial(id,{friction:.3,restitution});
            world.setVelocity(id,[0,-sign,0]);
        }
    }
    let speed,peak=0,clipped=0,loaded=0;
    for(let t=0;t<.5;t+=dt){
        const [m,cr,y,v,f,overlap]=trajectory[cursor++].split(' ').map(Number);
        assert.equal(m,code);
        assert.equal(cr,restitution);
        assert(f>=0);
        if(overlap>0){
            peak=Math.max(peak,overlap);
            if(f===0) clipped++; else loaded++;
        } else assert(f===0);
        speed=v;
        if(!world) continue;
        world.step(dt);
        for(const id of [0,1]){
            const sign=id===0?1:-1;
            const state=world.state(id),load=world.contactLoad(id);
            check('impactPosition',norm(sub(state.position,[0,sign*y,0])),1e-10);
            check('impactVelocity',norm(sub(state.velocity,[0,sign*v,0])),1e-10);
            check('impactForce',norm(sub(load.force,[0,sign*f,0])),1e-8);
        }
    }
    assert(speed>=0 && peak>0 && loaded>0);
    const measured=world?norm(sub(world.state(1).velocity,world.state(0).velocity))/2:null;
    rebound.push({model,input:restitution,cpp:speed,wasm:measured,loaded,clipped,peak});
}
assert.equal(cursor,trajectory.length);
console.log(world?'Wasm vs ChContactSMC':'ChContactSMC only',{cases:total,fallbacks,branches,impactSteps:cursor,rebound,maxima,failures});
assert.equal(failures,0);
JS
