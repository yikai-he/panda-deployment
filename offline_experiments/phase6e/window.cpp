// Phase 6E: ideal diagonal motion in three axes, no SDK or hardware I/O.
#include <ruckig/ruckig.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using Vec = std::array<double,3>;
struct State { Vec p{}, v{}, a{}; };
struct Limits { const char* name; double v,a,j; };
constexpr Limits sdk{"sdk",.68,1.6,416};

ruckig::Trajectory<3> plan(State s, Limits l, int sign, bool stop=false) {
    ruckig::Ruckig<3> otg(.001);
    ruckig::InputParameter<3> in;
    in.current_position=s.p;
    in.current_velocity=s.v;
    in.current_acceleration=s.a;
    in.target_position=s.p;
    for (double& x:in.target_position) x+=sign*.020;
    in.target_velocity.fill(0);
    in.target_acceleration.fill(0);
    in.max_velocity.fill(l.v);
    in.max_acceleration.fill(l.a);
    in.max_jerk.fill(l.j);
    in.synchronization=stop ? ruckig::Synchronization::TimeIfNecessary : ruckig::Synchronization::Time;
    ruckig::Trajectory<3> path;
    if (otg.calculate(in,path)<0) throw std::runtime_error("planning failed");
    return path;
}

State at(const ruckig::Trajectory<3>& path, double t) {
    State s;
    path.at_time(t,s.p,s.v,s.a);
    return s;
}

double distance(Vec a, Vec b) {
    return std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
}

int main() {
    const double d=std::sqrt(3.);
    std::cout<<std::fixed<<std::setprecision(6)
        <<"profile,sign,window_ms,at125_mm,at_switch_mm,net_mm,stop_peak_mm,stop_ms,hold_ms\n";
    for (Limits l : {Limits{"site",.010/d,.025/d,.25/d},Limits{"ma05",.05*sdk.v,.05*sdk.a,.05*sdk.j},sdk}) {
        State start;
        for(int i=0;i<7;i++) start=at(plan(start,l,1),.125);
        for(int sign : {1,-1,0}) {
            auto last=plan(start,l,sign);
            auto along=[&](State s){return std::copysign(1000*distance(s.p,start.p),s.p[0]-start.p[0]);};
            for(int ms : {125,130,145}) {
                State cut=at(last,.001*ms);
                auto stop=plan(cut,sdk,0,true);
                State end=at(stop,stop.get_duration());
                if (distance(end.p,cut.p)+distance(end.v,{})+distance(end.a,{})>1e-8)
                    throw std::runtime_error("stop endpoint mismatch");
                double peak=0;
                for(int i=0; i<=std::ceil(stop.get_duration()*1000); i++)
                    peak=std::max(peak,distance(cut.p,at(stop,.001*i).p));
                std::cout<<l.name<<','<<sign<<','<<ms<<','<<along(at(last,.125))<<','
                    <<along(cut)<<','<<along(end)<<','<<1000*peak<<','
                    <<1000*stop.get_duration()<<','<<1000*last.get_duration()<<'\n';
            }
        }
    }
}
