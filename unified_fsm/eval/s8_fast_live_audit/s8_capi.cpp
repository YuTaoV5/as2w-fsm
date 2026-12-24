#include "getup.hpp"
using namespace as2w;

struct S8Wrap { Controller c; Output out; explicit S8Wrap(double hip) : c(hip) {} };

extern "C" {
void* s8_new(double hip) { return new S8Wrap(hip); }
void s8_free(void* p) { delete static_cast<S8Wrap*>(p); }
void s8_tick(void* p, const double* q, const double* dq, const double* g, const double* w,
             double* target, double* kp, double* kd, int* phase, int* retry) {
    S8Wrap* s = static_cast<S8Wrap*>(p);
    Sensor sn;
    for (int j = 0; j < 16; ++j) { sn.q[j] = q[j]; sn.dq[j] = dq[j]; }
    for (int j = 0; j < 3; ++j) { sn.gravity[j] = g[j]; sn.gyro[j] = w[j]; }
    s->out = s->c.tick(sn);
    for (int j = 0; j < 16; ++j) target[j] = s->out.target[j];
    *kp = s->out.kp; *kd = s->out.kd; *phase = static_cast<int>(s->out.phase); *retry = s->out.retries;
}
double s8_torque(void* p, int j, double q, double dq) {
    return static_cast<S8Wrap*>(p)->out.torque(j, q, dq);
}
}
extern "C" void f160_ref(void* p,const double* ref,double kp,double kd){
    Output &o=static_cast<S8Wrap*>(p)->out;
    o=Output{};o.phase=BRACE;o.kp=kp;o.kd=kd;
    std::copy_n(ref,12,o.target.begin());
}
