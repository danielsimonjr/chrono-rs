// Compiled by fluid-piston.sh --tank after Chrono's WaveFunction and
// CfdCalcDvDt_D. Serial, directed particle traversal with a free upper
// surface. Boundary interpolation and midpoint advancement are independent
// of the Rust pair traversal. This is a scaled host test, not a CUDA run.
#include <vector>

namespace {
constexpr double h=1./32, dt=1./1024, stroke=h/8, hz=4, delay=1./16;
constexpr int nx=10, ny=3, nz=4, count=nx*ny*nz;
constexpr double volume=h*h*h, mass=1000*volume, sound=10;
constexpr double scale=1000*sound*sound/7;
constexpr Real3 gravity{0,0,-9.81};
struct State {
    Real3 x, v;
    Real rho;
};
using Grid=std::vector<State>;
struct Loads {
    Real3 piston{}, fixed{};
};
using Rates=std::array<State,count>;
const Real3 axis{1,0,0};
double norm(Real3 v) {return std::sqrt(dot(v,v));}
double weight(double d) {
    const double q=d/h;
    return (std::pow(2-q,3)-4*std::pow(std::max(1-q,0.),3))/(4*CH_PI*volume);
}
Real3 gradient(Real3 r,double d) {
    if(d<.01*h) throw std::runtime_error("particle overlap");
    double q=d/h;
    return ((q<1 ? .75*(3*q-4) : -.75*square(2-q)/q)/(CH_PI*volume*h*h))*r;
}

Loads rates(Grid p,Rates& out,int split,Real3 acc) {
    int n=int(p.size());
    std::vector<double> pressure(n);
    for(int i=0;i<count;++i)
        pressure[i]=scale*(std::pow(p[i].rho/1000,7)-1);
    for(int j=count;j<n;++j) {
        Real3 speed{}, offset{};
        double sum=0;
        for(int i=0;i<count;++i) {
            auto r=p[j].x-p[i].x;
            double d=norm(r);
            if(d>=2*h) continue;
            double w=weight(d);
            sum+=w;
            speed=speed+w*p[i].v;
            offset=offset+(p[i].rho*w)*r;
            pressure[j]+=w*pressure[i];
        }
        if(sum<=1e-8) {
            p[j].v={};
            pressure[j]=0;
        } else {
            p[j].v=2*p[j].v-speed/sum;
            pressure[j]=(pressure[j]+dot(gravity-(j<split ? acc:Real3{}),offset))/sum;
        }
        p[j].rho=1000*std::pow(1+pressure[j]/scale,1./7);
    }
    Loads loads;
    double max_speed=0;
    for(int i=0;i<count;++i) {
        out[i]={p[i].v,gravity,0};
        for(int j=0;j<n;++j) if(j!=i) {
            auto r=p[i].x-p[j].x;
            double d=norm(r);
            if(d>=2*h) continue;
            auto k=CfdCalcDvDt_D(gradient(r,d),r,d,{}, {},p[i].v,p[j].v,
                {p[i].rho,pressure[i],1,-1},{p[j].rho,pressure[j],1,j<count?-1.:(j<split?1.:0.)},&max_speed);
            Real3 a{k.x,k.y,k.z};
            out[i].v=out[i].v+a;
            out[i].rho+=k.w;
            if(j>=count) {
                auto& f=j<split?loads.piston:loads.fixed;
                f=f-mass*a;
            }
        }
    }
    return loads;
}

Grid advance(Grid p,const Rates& r,double t){
    for(int i=0;i<count;++i){
        p[i].x=p[i].x+t*r[i].x;
        p[i].v=p[i].v+t*r[i].v;
        p[i].rho+=t*r[i].rho;
        if(!std::isfinite(p[i].rho)||p[i].rho<=0) throw std::runtime_error("invalid density");
    }
    return p;
}

// Position divergence criterion from CfdCalcRHS_D. Report the highest
// flagged center in each of five X strips and the number of contributing points.
void profile(const Grid& p){
    std::array<int,5> hits{};
    std::array<double,5> height{};
    for(int i=0;i<count;++i){
        double divergence=0;
        for(int j=0;j<int(p.size());++j) if(i!=j) {
            auto r=p[i].x-p[j].x;
            double d=norm(r);
            if(d<2*h) accumulate(divergence,r,gradient(r,d));
        }
        int bin=int(std::floor((p[i].x.x-h/2)/(2*h)));
        if(is_surface(divergence) && bin>=0 && bin<5) {
            if(!hits[bin] || p[i].x.z>height[bin])height[bin]=p[i].x.z;
            ++hits[bin];
        }
    }
    for(int j=0;j<5;++j)std::cout<<','<<hits[j]<<','<<height[j];
}
}

int main() {
    paramsD.h=h;
    paramsD.volume0=volume;
    paramsD.markerMass=mass;
    paramsD.Cs=sound;
    paramsD.viscosity_method=ViscosityMethod::ARTIFICIAL_UNILATERAL;
    paramsD.artificial_viscosity=.05;
    WaveFunction wave(delay,stroke,hz);
    Grid p;
    for(int i=1;i<=nx;++i)
        for(int j=1;j<=ny;++j)
            for(int k=1;k<=nz;++k) {
                double pressure=(nz+.5-k)*h*1000*9.81;
                p.push_back({{i*h,j*h,k*h},{},1000*std::pow(1+pressure/scale,1./7)});
            }
    for(int j=1;j<=ny;++j)
        for(int k=1;k<=nz+1;++k)p.push_back({{0,j*h,k*h},{},0});
    int split=int(p.size());
    for(int i=0;i<=nx+1;++i)
        for(int j=0;j<=ny+1;++j)
            for(int k=0;k<=nz+1;++k)
                if(i==nx+1 || !j || j==ny+1 || !k) p.push_back({{i*h,j*h,k*h},{},0});
    Rates rates_out;
    Loads impulse;
    std::cout<<std::setprecision(17);
    for(int i=1;i<=576;++i) {
        const double t=(i-1)*dt, omega=CH_2PI*hz;
        const auto v=(t<delay ? 0.:.5*stroke*omega*std::sin(omega*(t-delay)))*axis;
        const auto a=(t<delay ? 0.:.5*stroke*omega*omega*std::cos(omega*(t-delay)))*axis;
        for(int j=count;j<split;++j) {
            p[j].x.x=wave.GetVal(t);
            p[j].v=v;
        }
        rates(p,rates_out,split,a);
        auto mid=advance(p,rates_out,dt/2);
        for(int j=count;j<split;++j) {
            mid[j].x=mid[j].x+(dt/2)*(v+(dt/4)*a);
            mid[j].v=v+(dt/2)*a;
        }
        auto loads=rates(mid,rates_out,split,a);
        p=advance(p,rates_out,dt);
        impulse.piston=impulse.piston+dt*loads.piston;
        impulse.fixed=impulse.fixed+dt*loads.fixed;
        if(i%8==0||i==65) {
            for(int j=count;j<split;++j) p[j].x.x=wave.GetVal(i*dt);
            std::cout<<i;
            for(auto f:{loads.piston,loads.fixed,impulse.piston,impulse.fixed})
                std::cout<<','<<f.x<<','<<f.y<<','<<f.z;
            profile(p);
            std::cout<<'\n';
        }
        if(i==64||i==320) impulse={};
    }
}
