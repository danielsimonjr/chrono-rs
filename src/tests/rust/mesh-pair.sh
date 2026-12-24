#!/usr/bin/env bash
# From a full Chrono checkout: bash src/tests/rust/mesh-pair.sh <unpacked-viewer-or-runtime-dir>
# Or use --checkout for rust/web and the compiled release Wasm, --host
# for just the upstream C++ and analytic checks, --raw for
# stdin/stdout access to the C++ oracle. Requires Python 3, C++17, Eigen 3
# and Node.js >=20 (except --raw). Set EIGEN_INCLUDE_DIR if necessary.
#
# This tests the connected-mesh Bullet narrow phase in double precision
# (CH_USE_BULLET_DOUBLE=ON), including the original per-triangle-pair
# cbtPersistentManifold cache. Zero envelope. All test radii are exact f32.
# For zero threshold (at least one unswept mesh), compare to the cache
# before refresh and report any losses from zero-tolerance reprojection.
# No broadphase, dispatch, material, solver or dynamics comparison.
set -euo pipefail
mode=${1:?Supply the unpacked Wasm directory or --host or --raw}
eigen=${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}
test -r "$eigen/Eigen/Core" || { echo "Set EIGEN_INCLUDE_DIR to your Eigen 3 headers" >&2; exit 1; }
bullet=src/chrono/collision/bullet
d=$(mktemp -d)
trap 'rm -rf -- "${d:?}"' EXIT
mkdir "$d/chrono"
sed -E 's/@[A-Z_0-9]+@//g' src/ChConfig.h.in >"$d/chrono/ChConfig.h"
sed -e 's/@CHRONO_VERSION@/11.0.0/g' -e 's/@CHRONO_VERSION_MAJOR@/11/g' -e 's/@CHRONO_VERSION_MINOR@/0/g' -e 's/@CHRONO_VERSION_PATCH@/0/g' -e 's/@CH_VERSION@/0x000b0000/g' src/ChVersion.h.in >"$d/chrono/ChVersion.h"
python3 - "$d" <<'PY'
from pathlib import Path
import sys
root = Path("src/chrono")
bullet = root/'collision/bullet'
algo = (bullet/'ChCollisionAlgorithmsBullet.cpp').read_text()
model = (bullet/'ChCollisionModelBullet.cpp').read_text()
system = (bullet/'ChCollisionSystemBullet.cpp').read_text()
shape = bullet/'BulletCollision/CollisionShapes/cbtChTriangleShape'
header = shape.with_suffix('.h').read_text()
rules = (bullet/'BulletCollision/CollisionShapes/cbtCollisionShape.cpp').read_text()
ctor = shape.with_suffix('.cpp').read_text()
connected = (root/'geometry/ChTriangleMeshConnected.cpp').read_text()
manifold = (bullet/'BulletCollision/CollisionDispatch/cbtManifoldResult.cpp').read_text()
def span(text, start, stop):
    i = text.index(start)
    return text[i:text.index(stop,i)]
def method(text, start):
    return span(text, start, '\n}') + '\n}\n'

# Supply a minimal model and transform adapter around the original
# connected triangle accessors, geometry helpers and collision algorithm.
cpp = r"""
#include <algorithm>
#include <array>
#include <cassert>
#include <iomanip>
#include <iostream>
#include <map>
#include <vector>
#include "chrono/core/ChMatrix33.h"
#include "chrono/utils/ChUtilsGeometry.h"
#include "LinearMath/cbtTransform.h"
#include "BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
using namespace chrono;
struct ChTriangleMeshConnected {
    std::vector<ChVector3d> m_vertices;
    std::vector<ChVector3i> m_face_v_indices;
    bool ComputeNeighbouringTriangleMap(std::vector<std::array<int,4>>&) const;
    bool ComputeWingedEdges(std::map<std::pair<int,int>,std::pair<int,int>>&,bool) const;
};
"""
cpp += method(connected, 'bool ChTriangleMeshConnected::ComputeNeighbouringTriangleMap(')
cpp += method(connected, 'bool ChTriangleMeshConnected::ComputeWingedEdges(')
cpp += r"""
struct cbtChTriangleShape;
struct ChCollisionModelBullet {
    float margin;
    float GetEnvelope() const {return 0;}
    cbtScalar getMargin() const {return GetEnvelope()+GetSafeMargin();}
    cbtScalar getContactBreakingThreshold(cbtScalar) const;
    float GetSafeMargin() const {return margin;}
    struct ShapeData {
        const ChCollisionModelBullet* bt_model;
        const cbtChTriangleShape* ch_shape;
    };
};
struct cbtChTriangleShape {
    const ChCollisionModelBullet::ShapeData* data{};
    const void* getUserPointer() const {return data;}
    const void* GetParentShape() const {return this;}
"""
cpp += span(header, '    cbtChTriangleShape(', '    // cbtCollisionShape interface')
cpp += span(header, '    // access vertex points', '\n#endif')
cpp += span(ctor, 'cbtChTriangleShape::cbtChTriangleShape(', '    m_shapeType =') + '}\n'
cpp += r"""
struct Body : ChTriangleMeshConnected {
    ChCollisionModelBullet model;
    std::vector<cbtChTriangleShape> faces;
    cbtTransform pose;
    const cbtTransform& getWorldTransform() const{return pose;}
    bool read(){
        int nv, nf;
        double radius, x,y,z,w,qx,qy,qz;
        if(!(std::cin>>nv>>nf>>radius>>x>>y>>z>>w>>qx>>qy>>qz)) return false;
        assert(nv>0 && nf>0 && nv<=65536 && nf<=65536);
        pose=cbtTransform(cbtQuaternion(qx,qy,qz,w),cbtVector3(x,y,z));
        for(int i=0;i<nv;i++){
            std::cin>>x>>y>>z; assert(std::cin);
            m_vertices.emplace_back(x,y,z);
        }
        for(int i=0;i<nf;i++){
            int a,b,c;
            std::cin>>a>>b>>c;
            assert(std::cin && a>=0 && b>=0 && c>=0 && a<nv && b<nv && c<nv);
            m_face_v_indices.emplace_back(a,b,c);
        }
        model.margin=static_cast<float>(radius); // InjectTriangleProxy sets safe margin
        auto mesh=this;
"""
# Reuse the actual ordering, vertex and edge ownership and wing selection.
# Emplace the Bullet proxy directly instead of constructing a material.
cpp += span(model, '        std::vector<std::array<int, 4>> neighb_trimap;', '            auto shape_triangle =')
cpp += '            faces.emplace_back(\n'
cpp += span(model, '                &mesh->m_vertices[tri_verts_indices.x()]', '            // Inject connected triangle')
cpp += span(model, '            // Mark added vertices', '        return;')
cpp += r"""
        return true;
    }
};
struct cbtCollisionObjectWrapper {
    Body* body;
    cbtChTriangleShape* shape;
    const Body* getCollisionObject() const {return body;}
    const cbtChTriangleShape* getCollisionShape() const {return shape;}
};
struct cbtDispatcherInfo{};
struct cbtManifoldResult {
    const cbtCollisionObjectWrapper *m_body0Wrap, *m_body1Wrap;
    cbtPersistentManifold* m_manifoldPtr;
    int raw=0, merged=0, pruned=0;
    std::vector<cbtManifoldPoint> pre;
    cbtPersistentManifold* getPersistentManifold(){return m_manifoldPtr;}
    void setPersistentManifold(cbtPersistentManifold* p){m_manifoldPtr=p;}
    void refreshContactPoints(){
        for(int i=0;i<m_manifoldPtr->getNumContacts();i++)
            pre.push_back(m_manifoldPtr->getContactPoint(i));
        m_manifoldPtr->refreshContactPoints(m_body0Wrap->body->pose,m_body1Wrap->body->pose);
    }
    void addContactPoint(const cbtVector3& normalOnBInWorld,const cbtVector3& pointInWorld,cbtScalar depth){
        bool isSwapped=false;
        raw++;
"""
# Cache geometry is passed through Bullet's own manifold. Material callbacks
# and friction anchors are inactive for these isolated first-step contacts.
cpp += span(manifold,'cbtVector3 pointA = pointInWorld','newPt.m_combinedFriction')
cpp += r"""
        if(insertIndex>=0) merged++;
        else if(m_manifoldPtr->getNumContacts()==MANIFOLD_CACHE_SIZE) pruned++;
"""
cpp += span(manifold,'if (insertIndex >= 0)','//User can override friction')
cpp += r"""
    }
};
struct cbtChTriangleShapeCollisionAlgorithm {
    bool m_isSwapped=false;
    cbtPersistentManifold* m_manifoldPtr=nullptr;
    void processCollision(const cbtCollisionObjectWrapper*,const cbtCollisionObjectWrapper*,
                          const cbtDispatcherInfo&,cbtManifoldResult*);
    void _add_contact(const ChVector3d&,const ChVector3d&,double,cbtManifoldResult*,double,double);
};
"""
cpp += method(rules, 'cbtScalar cbtCollisionShape::getContactBreakingThreshold(').replace('cbtCollisionShape::','ChCollisionModelBullet::')
cpp += method(algo, 'void cbtChTriangleShapeCollisionAlgorithm::processCollision(')
cpp += method(algo, 'void cbtChTriangleShapeCollisionAlgorithm::_add_contact(')
cpp += r"""
struct Contact { ChVector3d vpA,vpB,vN; double distance; };
int main(int argc, char** argv){
    const bool self=argc==2 && std::string(argv[1])=="--self";
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::cout<<std::setprecision(17);
    for(;;){
        Body a,other;
        Body& b=self?a:other;
        if(!a.read()) break;
        if(!self && !b.read()) return 1;
        int raw=0,merged=0,pruned=0;
        std::vector<cbtManifoldPoint> pre,post;
        // cbtCollisionDispatcher: relative thresholds are enabled by default.
        // cbtCollisionShape::getContactBreakingThreshold returns 0.3 * margin.
        const double threshold=std::min(a.model.getContactBreakingThreshold(gContactBreakingThreshold),
                                        b.model.getContactBreakingThreshold(gContactBreakingThreshold));
        for(auto& u:a.faces) for(auto& v:b.faces){
            // In self mode the two references address the same vector.
            // Let Chrono reject shared vertices by pointer identity.
            if(self && &u>=&v) continue;
            ChCollisionModelBullet::ShapeData ad{&a.model,&u},bd{&b.model,&v};
            u.data=&ad;v.data=&bd;
            cbtCollisionObjectWrapper A{&a,&u}, B{&b,&v};
            // CreateFunc passes null, so each connected pair gets a separate
            // manifold. processCollision clears that manifold before each pass.
            cbtPersistentManifold pool(nullptr,nullptr,0,threshold,1e10);
            cbtManifoldResult output{&A,&B,&pool};
            cbtChTriangleShapeCollisionAlgorithm algorithm;
            algorithm.m_manifoldPtr=&pool;
            algorithm.processCollision(&A,&B,{},&output);
            raw+=output.raw; merged+=output.merged; pruned+=output.pruned;
            pre.insert(pre.end(),output.pre.begin(),output.pre.end());
            pool.refreshContactPoints(a.pose,b.pose); // ReportContacts
            for(int i=0;i<pool.getNumContacts();i++) post.push_back(pool.getContactPoint(i));
        }
        std::cout<<raw<<' '<<merged<<' '<<pruned<<' '<<pre.size()<<' '<<post.size()<<' ';
        std::vector<Contact> found;
        const double marginA=a.model.GetSafeMargin(),marginB=b.model.GetSafeMargin();
        const double envelopeA=a.model.GetEnvelope(),envelopeB=b.model.GetEnvelope();
        for(const auto& pt:threshold==0 ? pre : post){
            Contact cinfo;
"""
cpp += span(system, '                if (pt.getDistance() < marginA + marginB)', '                    cinfo.reaction_cache')
cpp += r"""
                if(cinfo.distance<0) found.push_back(cinfo);
            }
        }
        std::cout<<found.size();
        for(const auto& c:found){
            std::cout<<' '<<c.distance;
            for(auto p:{c.vN,c.vpA,c.vpB})
                std::cout<<' '<<p.x()<<' '<<p.y()<<' '<<p.z();
        }
        std::cout<<'\n';
    }
}
"""
(Path(sys.argv[1])/'reference.cpp').write_text(cpp)
PY
"${CXX:-c++}" -O2 -std=c++17 -DBT_USE_DOUBLE_PRECISION -I"$d" -Isrc -I"$bullet" -I"$eigen" \
    -ffunction-sections -fdata-sections "$d/reference.cpp" src/chrono/utils/ChUtilsGeometry.cpp \
    "$bullet/BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.cpp" -Wl,--gc-sections -o "$d/reference"
# --raw: one input line per scene. Each of two objects has nv nf radius,
# translation xyz, quaternion wxyz, xyz vertices, then zero-based index triples.
# Output: raw, merged, pruned, pre-refresh count, post-refresh count, reported
# count followed by (depth, normal xyz, pointA xyz, pointB xyz) per contact.
if [[ $mode == --raw ]]; then "$d/reference"; exit; fi
node --input-type=module - "$d/reference" "$mode" <<'JS'
import assert from 'node:assert/strict';
import {execFileSync} from 'node:child_process';
import {readFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';

const [exe,dir]=process.argv.slice(2);
const api=dir==='--host'?null:await import(pathToFileURL(resolve(dir==='--checkout'?'rust/web':dir,'chrono.mjs')));
const world=api?await api.createSystem(readFileSync(resolve(dir==='--checkout'?'target/wasm32-unknown-unknown/release':dir,'chrono_rs.wasm'))):null;
const add=(a,b)=>a.map((v,i)=>v+b[i]);
const sub=(a,b)=>a.map((v,i)=>v-b[i]);
const mul=(a,k)=>a.map(v=>v*k);
const norm=a=>Math.hypot(...a);
const unit=a=>mul(a,1/norm(a));
const cross=([a,b,c],[d,e,f])=>[b*f-c*e,c*d-a*f,a*e-b*d];
const rotate=([w,...v],x)=>add(x,mul(cross(v,add(cross(v,x),mul(x,w))),2));
const identity=[1,0,0,0],origin=[0,0,0];
let state=0x49a52f67;
const rand=()=>((state=(Math.imul(1664525,state)+1013904223)>>>0)/2**32);
const sym=()=>2*rand()-1;
const vector=()=>[sym(),sym(),sym()];
const rotation=()=>unit([sym(),...vector()]);
const tri=[[0,1,2]],reverse=[[0,2,1]],quad=[[0,1,2],[0,2,3]];
function mesh(vertices,triangles=tri){return {vertices,triangles};}
const floor=mesh([[-2,-2,0],[2,-2,0],[0,2,0]]);
const point=mesh([[0,0,0],[.5,0,.5],[0,.5,.5]]);
const rim=mesh([[-1,0,0],[1,0,0],[0,1,-1]]);
const other=mesh([[0,-1,0],[0,1,0],[1,0,1]]);
function fold(z) {
    return mesh([...rim.vertices,[0,-1,z]],[[0,1,2],[1,0,3]]);
}
const square=mesh([[-.3,-.3,0],[-.3,.3,0],[.3,.3,0],[.3,-.3,0]],quad);
function place(surface,sweepRadius,position=origin,q=identity){
    return {mesh:{...surface,sweepRadius},position,q};
}
const cases=[];
function pair(label,A,B,expected=null){
    cases.push({label,A,B,expected});
    cases.push({label,A:B,B:A,expected});
}
// Strict lower and upper cutoffs evaluated on exact binary fractions.
// In particular, a raw crossing cannot produce negative depth at zero sweep.
const r=1/32,s=1/64;
for(const [d,count] of [[-r,0],[0,0],[r,1],[r+s,0],[2*r,0]]){
    pair('vertex',place(floor,r),place(point,s,[0,0,d]),count);
    pair('edge',place(rim,r),place(other,s,[0,0,d]),count);
}
pair('zero sweep',place(floor,0),place(point,0,[0,0,-r]),0);
pair('backface',place(mesh(floor.vertices,reverse),r),place(point,s,[0,0,r]),0);
pair('wing convex',place(fold(-1),r),place(other,s,[0,0,r]),1);
pair('wing flat',place(fold(1),r),place(other,s,[0,0,r]),0);
pair('wing concave',place(fold(2),r),place(other,s,[0,0,r]),0);
pair('seam',place(mesh([[-2,-2,0],[2,-2,0],[2,2,0],[-2,2,0]],quad),r),place(point,s,[0,0,r]),2);
// Directed analytically known cases. Move both bodies through a shared
// rigid transform. Vary the roll of the upper triangle's crossing edge.
for(let i=0;i<2048;i++){
    const q=rotation(),x=mul(vector(),5);
    const ra=[0,1/64,1/32,1/16][i%4], rb=[1/32,0,1/16,1/32][i%4];
    const d=(ra+rb)*[.125,.6,.95,1.2][(i>>2)%4];
    const n=Number(d<ra+rb);
    const top=add(x,rotate(q,[0,0,d]));
    const rot=mul(vector(),.1); rot[2]=0;
    const slide=add(top,rotate(q,rot));
    const phi=.52*sym(),u=[Math.sin(phi),Math.cos(phi),0];
    const skew=mesh([mul(u,-1),u,[u[1],-u[0],.75+rand()*.5]]);
    pair('vertex',place(floor,ra,x,q),place(point,rb,slide,q),n);
    pair('edge',place(rim,ra,x,q),place(skew,rb,top,q),n);
    pair('wing convex',place(fold(-1),ra,x,q),place(skew,rb,top,q),n);
    pair('wing flat',place(fold(1),ra,x,q),place(skew,rb,top,q),0);
    pair('four vertices',place(floor,ra,x,q),place(square,rb,slide,q),4*n);
}
// Independent poses, face windings, wing angles, and larger sweeps. No
// analytic expected count here: the extracted C++ routine is the oracle.
for(let i=0;i<4096;i++){
    const shape=()=>i%2 ? mesh([vector(),vector(),vector(),vector()],quad) :
        mesh([vector(),vector(),vector()]);
    const body=()=>place(shape(),Math.floor(rand()*6)/32,mul(vector(),.35),rotation());
    pair(i%2?'random wings':'random triangles',body(),body());
}

// The first two witnesses are closer than 0.3 * min(r,s).
pair('merge',place(floor,r),place(mesh([[0,0,0],[1/256,0,.001],[0,.5,0]]),s,[0,0,r]),2);
// One footprint produces two spatially disjoint three-point manifolds.
pair('separate faces',place(floor,r),place(mesh([
    [-.6,-.4,0],[-.3,-.4,0],[-.6,-.1,0],[.3,-.4,0],[.6,-.4,0],[.3,-.1,0],
],[[0,1,2],[3,4,5]]),s,[0,0,r]),6);
// Two oppositely wound planes. Six edge intersections, four retained.
const star=mesh([[-2,-1,0],[2,-1,0],[0,2,0]]);
const spike=mesh([[-1.625,1,0],[2.125,1,0],[.25,-2,0]]);
pair('prune',place(star,r),place(spike,s,[0,0,r]),4);

// Supplemental directed cases. Checker deliberately compares orders
// separately: merging measures only A's local point, unlike e.g. geometric
// midpoint clustering. Keep a low angle to exercise the edge angular test.
for(let i=0;i<512;++i){
    const q=rotation(),x=mul(vector(),4),base=add(x,rotate(q,[0,0,r]));
    const skew=mesh([[0,0,0],[.001+.003*rand(),0,.007+.002*rand()],[0,.5,0]]);
    cases.push({label:'projected A',A:place(floor,r,x,q),B:place(skew,s,base,q),expected:2});
    cases.push({label:'projected B',B:place(floor,r,x,q),A:place(skew,s,base,q),expected:3});
    const tx=.0002*sym(),ty=.0003*sym(),u=-1.625+.075*sym(),v=2.125+.075*sym();
    function starTip(y){
        return mesh([[u,1],[v,1],[.25+.04*sym(),y]].map(([x,y])=>[x,y,x*tx+y*ty]));
    }
    pair('tilted prunes',place(star,r,x,q),place(starTip(-2),s,base,q),4);
    pair('both',place(star,r,x,q),place(starTip(-1.001),s,base,q),4);
}

function encode({mesh:{vertices,triangles,sweepRadius},position,q}){
    return [vertices.length,triangles.length,sweepRadius,...position,...q,...vertices.flat(),...triangles.flat()].join(' ');
}
const input=cases.map(({A,B})=>encode(A)+' '+encode(B)).join('\n')+'\n';
const rows=execFileSync(exe,{input,encoding:'utf8',maxBuffer:64*1024*1024}).trim().split('\n');
assert.equal(rows.length,cases.length);
const maxima={};
const stats={};
const refreshed={cases:0,hits:0,contacts:0},beforeRefresh={cases:0,hits:0,contacts:0};
let count=0,contacts=0,rawTotal=0,merges=0,prunes=0,refreshLoss=0,lossScenes=0,differences=0;
function check(name,error,limit){
    assert(error<=limit,name+' error '+error+' exceeds '+limit);
    maxima[name]=Math.max(maxima[name]??0,error);
}
const difference=(a,b)=>Math.max(Math.abs(a.depth-b.depth),...['pointA','pointB','normal'].map(k=>norm(sub(a[k],b[k]))));
for(const [i,{label,A,B,expected}] of cases.entries()){
    const [raw,merged,pruned,pre,post,...data]=rows[i].split(' ').map(Number);
    assert.equal(data.length,1+data[0]*10);
    assert.equal(raw,pre+merged+pruned);
    rawTotal+=raw; merges+=merged; prunes+=pruned;
    if(post!==pre){
        assert.equal(A.mesh.sweepRadius*B.mesh.sweepRadius,0);
        refreshLoss+=pre-post;
        lossScenes++;
    }
    if(label==='merge') assert.equal(merged,1);
    if(label==='both'){
        assert.equal(raw,6,'six candidates expected at '+i);
        assert.equal(merged,1,'one proximity merge expected at '+i);
        assert.equal(pruned,1,'one replacement expected at '+i);
    }
    if(label==='tilted prunes') assert.equal(pruned,2,'two replacements expected at '+i);
    if(label==='prune') assert.equal(pruned,2);
    const ref=[];
    for(let k=1;k<data.length;k+=10){
        const c={depth:data[k],normal:data.slice(k+1,k+4),pointA:data.slice(k+4,k+7),pointB:data.slice(k+7,k+10)};
        assert(c.depth<0);
        check('C++ normal length',Math.abs(norm(c.normal)-1),1e-12);
        check('C++ gap',norm(sub(sub(c.pointB,c.pointA),mul(c.normal,c.depth))),1e-12);
        ref.push(c);
    }
    if(expected!==null) assert.equal(ref.length,expected,'C++ case '+i+' '+label);
    if(i<20 && ref.length){
        assert.equal(ref[0].depth,-s);
        assert.equal(ref[0].normal[2],i%2?-1:1);
        assert.equal(ref[0].pointA[2],i%2?s:r);
        assert.equal(ref[0].pointB[2],i%2?r:s);
    }
    const policy=A.mesh.sweepRadius*B.mesh.sweepRadius===0 ? beforeRefresh : refreshed;
    policy.cases++; policy.hits+=Number(ref.length>0); policy.contacts+=ref.length;
    const group=stats[label]??={cases:0,hits:0,contacts:0};
    group.cases++; group.hits+=Number(ref.length>0); group.contacts+=ref.length;
    count+=Number(ref.length>0);
    contacts+=ref.length;
    if(!world) continue;
    const addBody=({mesh,position,q},fixed)=>{
        const id=world.addBody({mesh,position,fixed});
        world.setOrientation(id,q);
    };
    world.reset();
    // The higher body ID supplies local point A for the Rust cache.
    addBody(B,true);
    addBody(A,false);
    const hits=world.contacts();
    try {
        assert.equal(hits.length,ref.length);
        const rest=[...hits];
        for(const c of ref){
            rest.sort((u,v)=>difference(c,u)-difference(c,v));
            const a=rest.shift();
            assert(a.a===1 && a.b===0 && a.depth<0 && a.effectiveRadius===.1);
            check('depth',Math.abs(c.depth-a.depth),2e-11);
            check('normal',norm(sub(c.normal,a.normal)),2e-9);
            check('pointA',norm(sub(c.pointA,a.pointA)),2e-10);
            check('pointB',norm(sub(c.pointB,a.pointB)),2e-10);
            check('Wasm gap',norm(sub(sub(a.pointB,a.pointA),mul(a.normal,a.depth))),1e-12);
        }
    } catch(err){
        if(differences++<4) console.error(JSON.stringify({i,label,A,B,ref,hits,message:err.message}));
    }
}

// The same indexed surface supplies both triangles. Compare a common
// vertex with a separate vertex above the same corner.
const surfaces=[];
for(let i=0;i<128;i++){
    const z=r*(0.25+1.5*rand());
    const vertices=[...floor.vertices,[sym()/4,sym()/4,z],[0,.25,.5]];
    surfaces.push(place(mesh(vertices,[[0,1,2],[0,3,4]]),r));
    surfaces.push(place(mesh([...vertices,[-2,-2,.5]],[[0,1,2],[5,3,4]]),r));
}
const selfRows=execFileSync(exe,['--self'],{
    input:surfaces.map(encode).join('\n')+'\n',encoding:'utf8'
}).trim().split('\n');
assert.equal(selfRows.length,surfaces.length);
let selfContacts=0;
for(const [i,row] of selfRows.entries()){
    const [,,,,,count,...data]=row.split(' ').map(Number);
    if(i%2===0) assert.equal(count,0);
    else assert(count>0);
    selfContacts+=count;
    if(!world) continue;
    const hits=world.meshSelfContacts(surfaces[i].mesh);
    assert.equal(hits.length,count);
    for(const [j,hit] of hits.entries()){
        assert.deepEqual(hit.faces,[0,1]);
        const actual=[hit.depth,...hit.normal,...hit.pointA,...hit.pointB];
        actual.forEach((value,k)=>check('self contact',Math.abs(value-data[10*j+k]),2e-10));
    }
}
console.log('Self contact cases and contacts',surfaces.length,selfContacts);

console.log(world?'Wasm vs connected triangle C++':'C++ only',
    {cases:cases.length,overlaps:count,contacts,rawTotal,merges,prunes,refreshed,beforeRefresh,refreshLoss,lossScenes,differences,stats,maxima});
assert.equal(differences,0);
JS
