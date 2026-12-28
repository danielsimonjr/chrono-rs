// Appended to the shared CPU extraction in dem-mesh-rolling.sh --seam.
// Use ordinary nearest rounding for the host face interpolation.
using double3 = float3;
using std::isfinite;
double chrono_dem_drcp_ru_compat(double x){return 1./x;}
double chrono_dem_dmul_ru_compat(double x,double y){return x*y;}
#include "collision.inc"

double energy(float3 v,float3 omega){
    double m=mass, v2_UU=Dot(v,v), w2_UU=Dot(omega,omega), sphere_radius_UU=radius;
    #include "energy.inc"
}
void emit(float3 a){std::cout<<','<<a.x<<','<<a.y<<','<<a.z;}

void run(bool reversed){
    // Counterclockwise with a common edge at x=.25. The grain travels
    // through a two-contact region where both faces share one family.
    const float3 vertices[]={{.25,-4,0},{.25,4,0},{-3.75,0,0},{4.25,0,0}};
    const int faces[][3]={{0,1,2},{1,0,3}};
    Params params;
    Params *gran_params=&params, *mesh_params=&params;
    Data history;
    const double m_eff=mass*100/(100+mass);
    float3 p{0,0,.5}, v{1,0,0}, spin{};
    int previous=-1;
    bool doubled=false, crossed=false;
    for(int i=1;i<=30000;++i){
        float3 force{}, torque{}, sphere_AngAcc{};
        struct Hit{int face; double overlap; float3 point,normal;};
        Hit hits[2];
        int count=0, mask=0;
        for(int j=0;j<2;++j){
            const auto& f=faces[reversed?1-j:j];
            double depth;
            float3 normal, pt;
            if (!face_sphere_cd(vertices[f[0]],vertices[f[1]],vertices[f[2]],p,radius,normal,depth,pt))continue;
            hits[count++]={j,-depth,pt,normal};
            mask|=1<<j;
            const auto delta=-depth*normal, Rc=(radius+depth/2)*normal;
            auto relative=v-Cross(spin,Rc);
            auto vrel_n=Dot(relative,normal)*normal;
            #include "mesh.inc"
            auto rolling=computeRollingAngAcc(&history,&params,.0008,0,force_accum,spin,{},Rc);
            auto tangent_force=computeFrictionForces(&params,&history,0,.2,1e7,1e4,
                hertz_force_factor,m_eff,force_accum,relative-vrel_n,normal);
            #include "torque.inc"
            sphere_AngAcc=sphere_AngAcc+rolling;
            force=force+(force_accum+tangent_force);
            torque=torque-Cross(pt,force_accum+tangent_force);
        }
        if(!count)history={};
        if(count==2)doubled=true;
        if(doubled && mask==(reversed?1:2))crossed=true;
        v=v+dt*(force/mass-float3{0,0,980});
        spin=spin+dt*sphere_AngAcc;
        p=p+dt*v;
        const double ke=50*Dot(v,v)+5*Dot(spin,spin);
        bool stop=i*dt>.1 && ke<.001;
        if(i<=8 || i%250==0 || previous!=mask || (count==2 && i%10==0) || ke<.0011 || stop) {
            std::cout<<reversed<<','<<i<<','<<i*dt;
            emit(p);emit(v);emit(spin);
            std::cout<<','<<energy(v,spin)<<','<<ke;
            emit(-1.*force);emit(torque);emit(inertia*sphere_AngAcc);
            std::cout<<','<<count;
            for(int j=0;j<count;++j){
                std::cout<<','<<hits[j].face<<','<<hits[j].overlap;
                emit(hits[j].point);emit(hits[j].normal);
            }
            std::cout<<'\n';
        }
        previous=mask;
        if(stop && crossed)return;
    }
    throw std::runtime_error("did not cross and stop");
}
int main(){
    std::cout<<std::setprecision(17);
    run(false);
    run(true);
}
