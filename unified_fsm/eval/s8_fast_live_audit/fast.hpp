#pragma once
#include <algorithm>
#include <array>
#include <cmath>

// Simulation controller. CANON = FL FR RL RR x (hip, thigh, calf), then 4 wheels.
// One call per 20 ms. The inner torque limiter must run at every physics substep.
namespace as2w {
using V = std::array<double,16>;
constexpr double dt=.02;
constexpr double low[12]={-.785,-2.,-2.7677,-.785,-2.,-2.7677,-.785,-1.3,-2.7677,-.785,-1.3,-2.7677};
constexpr double high[12]={.785,3.492,-.8133,.785,3.492,-.8133,.785,4.19,-.8133,.785,4.19,-.8133};
inline double effort(int j){return j>=12?15:(j%3==2?90:60);}
inline double speed(int j){return j>=12?98.47:(j%3==2?16.67:25);}
inline double sat(double x,double lim){return std::clamp(x,-lim,lim);}
inline double smooth(double x){x=std::clamp(x,0.,1.);return x*x*(3-2*x);}
inline double diff(const V& a,const V& b){
    double r=0; for(int j=0;j<12;++j) r=std::max(r,std::abs(a[j]-b[j]));return r;
}
enum Phase { CAPTURE,FOLD,BRACE,CENTER,RISE,CONFIRM,SOFTEN,HOLD,STOP,ABSORB,UNTANGLE };
struct Sensor {
    V q{},dq{};
    std::array<double,3> gravity{},gyro{};
};
struct Output {
    V target{};
    double kp=200,kd=5;
    Phase phase=CAPTURE;
    int retries=0;
    double raw(int j,double q,double dq) const {
        if(!std::isfinite(q)||!std::isfinite(dq))return 0.;
        return j>=12 ? -2*dq : kp*(target[j]-q)-kd*dq;
    }
    double torque(int j,double q,double dq) const {
        double u=raw(j,q,dq);
        if(j<12 && phase!=STOP){
            // Virtual end stops also guard against static loading close to a limit.
            const double margin=phase==CAPTURE?.20:.115;
            if(q<low[j]+margin)u=std::max(u,std::min(.53*effort(j),350*(low[j]+margin-q)-5*dq));
            if(q>high[j]-margin)u=std::min(u,std::max(-.53*effort(j),350*(high[j]-margin-q)-5*dq));
            if(std::abs(dq)>3.5) {
                double direction=std::copysign(1.,dq);
                double stop=std::min(.55*effort(j),12*(std::abs(dq)-3.5));
                u=direction*std::min(direction*u,-stop);
            }
            // Reserve braking distance near a stop. Do not add to the effort budget.
            double side=dq>0?1:-1;
            double room=side>0?high[j]-q:q-low[j];
            double allowed=std::sqrt(50.*std::max(0.,room-.045));
            if(std::abs(dq)>allowed && room<.30){
                double brake=std::min(.54*effort(j),10*(std::abs(dq)-allowed));
                if(side*u>-brake)u=-side*brake;
            }
        }
        if(std::abs(dq)>=speed(j) && dq*u>0) return 0.;
        return sat(u,.58*effort(j));
    }
};
struct Controller {
    Phase phase=CAPTURE;
    V stand{},fold{},origin{},goal{},ref{};
    double t=0,quiet=0,total=0,travel=.1,bad=0;
    int retry=0;
    bool init=false,near_contact=false,overlap=false;
    explicit Controller(double hip=.15) {
        for(int i=0;i<4;i++){
            stand[3*i]=(i%2?hip:-hip);stand[3*i+1]=.60;stand[3*i+2]=-1.20;
            fold[3*i]=(i%2?.18:-.18);fold[3*i+1]=1.35;fold[3*i+2]=-2.50;
        }
    }
    // Coarse inter-leg clearance estimated from encoders, not MuJoCo contacts.
    struct Point {double x,y,z,r;};
    using Chain=std::array<Point,12>;
    static Chain points(const V& q,int i){
        Chain p{};
        const double side=i%2?-1:1, h=q[3*i],ch=std::cos(h),sh=std::sin(h);
        for(int k=0;k<12;k++){
            double a=std::min(1.,(k+1)/5.),b=std::clamp((k-4)/5.,0.,1.);
            double t=q[3*i+1],c=q[3*i+2]+t;
            double reach=.212*(a*std::cos(t)+b*std::cos(c));
            double offset=side*(.1054+(k>9?.045:0.));
            p[k]={(i<2?.2119:-.2119)-.212*(a*std::sin(t)+b*std::sin(c)),
                  side*.06+offset*ch+reach*sh,offset*sh-reach*ch,
                  k>9?.085:(k<5?.046:.034)};
        }
        return p;
    }
    static double clearance(const Chain& a,const Chain& b) {
        double best=1.;
        for(auto &v:a)for(auto &w:b){
            double x=v.x-w.x,y=v.y-w.y,z=v.z-w.z;
            best=std::min(best,std::sqrt(x*x+y*y+z*z)-v.r-w.r);
        }
        return best;
    }
    bool spread(const V& q,V& delta){
        std::array<Chain,4> legs{};
        for(int i=0;i<4;i++)legs[i]=points(q,i);
        bool touch=false;
        for(int i=0;i<4;i++)for(int j=i+1;j<4;j++){
            double gap=clearance(legs[i],legs[j]);
            if(gap>.032)continue;
            touch=true;
            V grad{};
            double norm=.001;
            for(int leg:{i,j}) for(int k=3*leg;k<3*leg+3;k++){
                V next=q;next[k]+=.002;
                double dg=(clearance(points(next,leg),legs[i+j-leg])-gap)/.002;
                grad[k]=dg;norm+=dg*dg;
            }
            for(int k=0;k<12;k++)delta[k]+=grad[k]*(.07-gap)/norm;
        }
        return touch;
    }
    void go(Phase p,const V& dest,double seconds) {
        phase=p;t=quiet=bad=0;origin=ref;goal=dest;
        travel=std::max(seconds,1.5*diff(origin,goal)/1.75);
    }
    int segment=0;
    bool mirror=false;
    void brace(int k){
        static constexpr double poses[3][6]={
            {-.40,1.99,-1.27, .20,.11,-.93},
            {.67,3.35,-1.04, .16,.54,-1.82},
            {.71,3.35,-1., -.02,3.39,-1.92}
        };
        V a{};
        for(int i=0;i<12;i++){
            int j=(i+(mirror?3:0))%6;
            a[i]=poses[k][j]*(mirror && i%3==0?-1:1);
        }
        segment=k;
        go(BRACE,a,.8);
    }
    void beginFold(){
        if(!retry){go(FOLD,fold,.88);return;}
        V mid=ref;
        bool crossed=false;
        for(int i=0;i<2;i++){
            auto a=points(ref,i),b=points(ref,i+2);
            if(a[10].x>b[10].x+.07 || ref[i*3+1]<1.55 || ref[i*3+7]>.45)continue;
            double dir=(a[10].y>b[10].y)?1:-1;
            mid[i*3]=dir*.44;mid[i*3+6]=-dir*.44;
            mid[i*3+2]=std::min(-2.06,ref[i*3+2]);
            mid[i*3+8]=std::min(-2.06,ref[i*3+8]);
            crossed=true;
        }
        if(crossed)go(UNTANGLE,mid,1.1);
        else go(FOLD,fold,.88);
    }
    void resetAttempt() {
        if(retry>=2){phase=STOP;return;}
        ++retry;
        beginFold();
    }
    Output tick(const Sensor& s){
        double g2=0,omega=0,v=0,wv=0;
        for(int i=0;i<3;i++){g2+=s.gravity[i]*s.gravity[i];omega+=s.gyro[i]*s.gyro[i];}
        omega=std::sqrt(omega);
        if(!std::isfinite(omega)||!(g2>.98 && g2<1.02)) phase=STOP;
        for(int j=0;j<16;j++){
            if(!std::isfinite(s.q[j])||!std::isfinite(s.dq[j])) phase=STOP;
            if(std::abs(s.dq[j])>=speed(j))phase=STOP;
            if(j>=12)wv=std::max(wv,std::abs(s.dq[j]));
            if(j<12){
                if(s.q[j]<low[j]||s.q[j]>high[j]) phase=STOP;
                v=std::max(v,std::abs(s.dq[j]));
            }
        }
        double up=-s.gravity[2];
        if(!init && phase!=STOP) {
            init=true;
            if(up<-.70) phase=STOP;
            for(int j=0;j<12;j++)ref[j]=std::clamp(s.q[j],low[j],high[j]);
            origin=goal=ref;
            V delta{};
            near_contact=spread(ref,delta);
            for(int i=0;i<2;i++)overlap|=points(ref,i)[10].x<points(ref,i+2)[10].x;
            if(near_contact){
                for(int j=0;j<12;j++)goal[j]=std::clamp(ref[j]+sat(delta[j],.27),low[j]+.09,high[j]-.09);
                travel=.16;
            }
        }
        if(phase!=HOLD) total+=dt;
        if(total>41.) phase=STOP;
        t+=dt;
        // Freeze the reference at reduced gains during a second fall.
        if((phase==RISE || phase==CONFIRM || phase==SOFTEN || phase==HOLD) && (omega>3.1 || up<.70)){
            if(retry>=2)phase=STOP;
            else {++retry;go(ABSORB,ref,.02);}
        }
        const bool stable=(up>.972 && omega<.32 && v<.55 && wv<1. && diff(s.q,stand)<.14);
        switch(phase){
          case CAPTURE:
            if(t>=.42 && omega<1.3 && v<2.5){
                if(up>.97 && diff(s.q,stand)<.24) go(CONFIRM,stand,.55);
                else beginFold();
            }else if(t>4.) phase=STOP;
            break;
          case UNTANGLE:
            if(t>travel+.16)go(FOLD,fold,2.2);
            break;
          case FOLD: case CENTER:
            quiet=(up>.82 && omega<.70 && v<1.2 && diff(s.q,fold)<.24)?quiet+dt:0;
            if(t>=travel && quiet>=.18)go(RISE,stand,1.16);
            else if(t>travel+.5){
                if(phase==CENTER)resetAttempt();
                else if(up<.82){mirror=(s.gravity[1]>0)^(retry%2==1);brace(0);}
                else resetAttempt();
            }
            break;
          case BRACE:
            if(t>travel+.32){
                if(segment<2)brace(segment+1);
                else go(CENTER,fold,1.4);
            }
            break;
          case RISE:
            if(t>=travel)go(CONFIRM,stand,.02);
            break;
          case CONFIRM:
            quiet=stable?quiet+dt:0.;
            if(quiet>=.44 && t>travel && diff(ref,stand)<1e-6) go(SOFTEN,stand,.56);
            else if(t>2 || up<.68)resetAttempt();
            break;
          case SOFTEN:case HOLD:
            if(omega>.42 || wv>1.3 || v>.85 || up<.975){go(CONFIRM,stand,.18); break;}
            bad=(up<.88 || diff(s.q,stand)>.36)?bad+dt:0;
            if(bad>.16)resetAttempt();
            else if(phase==SOFTEN && t>=travel && bad==0) go(HOLD,stand,.02);
            break;
          case ABSORB:
            quiet=omega<.75 && v<1.1 ? quiet+dt:0.;
            if(quiet>=.18){
                go(FOLD,fold,.88);
            }else if(t>4.5)phase=STOP;
            break;
          case STOP:break;
        }
        Output c;
        c.phase=phase;c.retries=retry;
        if(phase==STOP){c.kp=0;c.kd=2;return c;}
        if(phase==ABSORB){c.kp=50;c.kd=2.;c.target=ref;return c;}
        const double a=smooth(t/travel);
        for(int j=0;j<12;j++){
            const double desired=origin[j]+(goal[j]-origin[j])*a;
            const bool yielding=retry==0 && (phase==CAPTURE || (phase==FOLD && t<.72));
            const double current_kp=phase==HOLD?50.:(phase==SOFTEN?200.-150.*a:200.);
            const double bound=(yielding?.38:.49)*effort(j)/current_kp;
            const double next=std::clamp(desired,s.q[j]-bound,s.q[j]+bound);
            // Retreat faster only to unload an externally displaced joint.
            double rate=1.75;
            if(yielding && (s.q[j]-ref[j])*(next-ref[j])>0 && std::abs(s.q[j]-ref[j])>bound)
                rate=3.0;
            ref[j]=std::clamp(ref[j]+sat(next-ref[j],rate*dt),low[j],high[j]);
        }
        if(phase==CAPTURE){
            double b=smooth((t-.12)/.29);
            double initial=overlap?145.:(near_contact?100.:50.);
            c.kp=initial+(200-initial)*b;c.kd=overlap?4.+b:(near_contact?3.5+1.5*b:2+3*b);
        }
        if(phase==HOLD||phase==SOFTEN){
            double b=phase==HOLD?1:a;
            c.kp-=150*b;c.kd-=3*b;
        }
        c.target=ref;
        return c;
    }
};
} // namespace as2w
