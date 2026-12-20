// Translation-only Phase 6C probe. No robot, ROS, or device configuration.
#include <ruckig/ruckig.hpp>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

using Vec = std::array<double,3>;
struct State { Vec p{}, v{}, a{}; };
struct Limits { const char* name; double v,a,j; };
constexpr Limits sdk{"sdk",.68,1.6,416};
double norm(Vec x) { return std::hypot(x[0],x[1],x[2]); }
Vec diff(Vec x, Vec y) {
    for (int i=0;i<3;i++) x[i]-=y[i];
    return x;
}

// M=C in this ideal feedback model. For reversal/stop, continue the same
// target beyond 125 ms only to measure the response if left uninterrupted.
State step(Limits profile, const char* test, State s, Vec action, bool stop=false, bool include_hold=false) {
    const auto lim=stop ? sdk : profile;
    ruckig::Ruckig<3> otg(.001);
    ruckig::InputParameter<3> in;
    in.synchronization=stop ? ruckig::Synchronization::TimeIfNecessary : ruckig::Synchronization::Time;
    in.max_velocity.fill(lim.v);
    in.max_acceleration.fill(lim.a);
    in.max_jerk.fill(lim.j);
    in.current_position=s.p;
    in.current_velocity=s.v;
    in.current_acceleration=s.a;
    in.target_velocity.fill(0);
    in.target_acceleration.fill(0);
    for(int k=0;k<3;k++) in.target_position[k]=s.p[k]+.020*action[k];
    ruckig::Trajectory<3> path;
    if(otg.calculate(in,path)<0) throw std::runtime_error(test);
    State x, tick;
    path.at_time(0,x.p,x.v,x.a);
    assert(norm(diff(x.p,s.p))+norm(diff(x.v,s.v))+norm(diff(x.a,s.a))<1e-8);
    double v=0,a=0,j=0,forward=0,travel=0,peak_gap=norm(diff(in.target_position,s.p));
    int reverse_ms=-1;
    const bool follow=include_hold || action[0]<=0;
    if(!std::isfinite(path.get_duration()) || path.get_duration()>600)
        throw std::runtime_error("trajectory exceeds offline sampling budget");
    const int n=follow ? std::max(125,int(std::ceil(1000*path.get_duration()))) : 125;
    for(int i=1;i<=n;i++) {
        const auto prev=x;
        path.at_time(.001*i,x.p,x.v,x.a);
        Vec jerk=diff(x.a,prev.a);
        for(int k=0;k<3;k++){
            jerk[k]*=1000;
            assert(std::isfinite(x.p[k]) && std::abs(x.v[k])<=lim.v+1e-7);
            assert(std::abs(x.a[k])<=lim.a+1e-7 && std::abs(jerk[k])<=lim.j+1e-6);
        }
        if(include_hold || i<=125){
            v=std::max(v,norm(x.v));
            a=std::max(a,norm(x.a));
            j=std::max(j,norm(jerk));
            if(i==125) tick=x;
        }
        forward=std::max(forward,x.p[0]-s.p[0]);
        travel+=norm(diff(x.p,prev.p));
        peak_gap=std::max(peak_gap,norm(diff(in.target_position,x.p)));
        if(x.v[0]<-1e-8 && reverse_ms<0) reverse_ms=i;
    }
    if(follow){
        assert(norm(diff(x.p,in.target_position))+norm(x.v)+norm(x.a)<1e-7);
        if(action[0]<=0 && s.v[0]>0) assert(reverse_ms>0);
    }
    std::cout<<profile.name<<','<<test;
    for(double value : {lim.v,lim.a,lim.j,s.v[0],s.a[0],20*norm(action),
        1000*norm(diff(tick.p,s.p)),1000*(tick.p[0]-s.p[0]),1000*norm(diff(in.target_position,tick.p)),
        v,a,j,tick.v[0],tick.a[0],1000*path.get_duration(),1000*peak_gap})
        std::cout<<','<<value;
    if(follow) std::cout<<','<<1000*forward<<','<<1000*travel<<','<<reverse_ms;
    else std::cout<<",,,";
    std::cout<<'\n';
    return tick;
}

int main(int argc, char** argv){
    std::cout<<std::setprecision(10)
        <<"profile,case,axis_v,axis_a,axis_j,v0_x,a0_x,request_mm,planned_mm,dx_mm,gap_mm,"
          "peak_v,peak_a,peak_j,v125_x,a125_x,hold_ms,peak_gap_mm,forward_mm,path_mm,negative_v_ms\n";
    // Optional SI axis limits supplied by the offline site check.
    const bool study=argc==5 && std::string(argv[4])=="--p1";
    if(argc==4 || study){
        Limits l{"custom",std::stod(argv[1]),std::stod(argv[2]),std::stod(argv[3])};
        if(!(l.v>0 && l.v<=sdk.v && l.a>0 && l.a<=sdk.a && l.j>0 && l.j<=sdk.j)) return 2;
        if(study){
            State x;
            for(int i=1;i<=8;i++) x=step(l,("x"+std::to_string(i)).c_str(),x,{1,0,0});
        }
        State s;
        for(int i=1;i<=8;i++){
            s=step(l,("diag"+std::to_string(i)).c_str(),s,{1,1,1},false,study);
            step(l,("reverse"+std::to_string(i)).c_str(),s,{-1,-1,-1},false,study);
            if(study){
                step(l,("zero"+std::to_string(i)).c_str(),s,{});
                step(l,("stop"+std::to_string(i)).c_str(),s,{},true);
            }
        }
        return 0;
    }
    if(argc!=1) return 2;
    const double d=std::sqrt(3.);
    const Limits site{"site",.010/d,.025/d,.25/d};
    for(Limits l : {site, Limits{"ma05",.05*sdk.v,.05*sdk.a,.05*sdk.j},sdk,
         Limits{"raise_v_only",sdk.v,site.a,site.j},Limits{"only_v_low",site.v,sdk.a,sdk.j},Limits{"only_a_low",sdk.v,site.a,sdk.j},
         Limits{"only_j_low",sdk.v,sdk.a,site.j}}){
        auto diag=step(l,"diag",{}, {1,1,1});
        step(l,"diag_reverse",diag,{-1,-1,-1});
        step(l,"rest_zero",{}, {});
        State s;
        for(int i=1;i<=8;i++){
            s=step(l,("x"+std::to_string(i)).c_str(),s,{1,0,0});
            if(i==1 || i==8){
                step(l,i==1?"reverse1":"reverse8",s,{-1,0,0});
                step(l,i==1?"zero1":"zero8",s,{});
                step(l,i==1?"stop1":"stop8",s,{},true);
            }
        }
        State seed;
        seed.v[0]=.5*l.v;
        step(l,"velocity",seed,{1,0,0});
        seed.v[0]=0;
        seed.a[0]=.5*l.a;
        step(l,"acceleration",seed,{1,0,0});
    }
}
