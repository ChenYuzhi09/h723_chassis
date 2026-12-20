#include "vqf.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static float distance(const float *a,const float *b)
{
    float d1=0,d2=0;
    for(unsigned i=0;i<4;i++){d1+=(a[i]-b[i])*(a[i]-b[i]); d2+=(a[i]+b[i])*(a[i]+b[i]);}
    return std::sqrt(std::fmin(d1,d2));
}
int main()
{
    VqfInfo f;
    float g[3]={0,0,0.5f},a[3]={0,0,9.718f};
    assert(!vqf_init(&f,0)); assert(f.fault);
    assert(vqf_init(&f,0.001f));
    f.motionBiasEstEnabled=false; f.restBiasEstEnabled=false;
    // Alternating short/long intervals: 10 s total at constant rate.
    for(unsigned i=0;i<10000;i++) assert(vqf_update(&f,g,a,(i%2)?0.0015f:0.0005f));
    float expected[4]={std::cos(2.5f),0,0,std::sin(2.5f)};
    assert(distance(f.q,expected)<0.001f);
    float before[4];std::memcpy(before,f.q,sizeof before);
    f.bias[0]=0.01f;vqf_reset_bias(&f);
    assert(f.bias[0]==0 && distance(f.q,before)==0 && f.pending_s==0);
    assert(!f.rest_gyr_status.ready && f.rest_gyr_status.samples==0);
    assert(!f.rest_acc_status.ready && f.rest_acc_status.samples==0);
    assert(!f.motion_r_status.ready && !f.motion_bias_status.ready);
    assert(f.acc_status.ready);
    f.restBiasEstEnabled=true;f.motionBiasEstEnabled=true;
    assert(vqf_update(&f,g,a,0.001f));
    assert(f.rest_gyr_status.samples==1 && f.motion_r_status.samples==1);
    const float invalid_dt[]={0,-1,NAN,INFINITY,0.1f};
    for(float dt:invalid_dt){assert(vqf_init(&f,0.001f));assert(!vqf_update(&f,g,a,dt));assert(f.fault);assert(!vqf_update(&f,g,a,0.001f));}
    assert(vqf_init(&f,0.001f));g[0]=NAN;assert(!vqf_update(&f,g,a,0.001f));
    assert(vqf_init(&f,0.001f));g[0]=0;a[2]=INFINITY;assert(!vqf_update(&f,g,a,0.001f));
    assert(vqf_init(&f,0.001f));a[2]=9.718f;
    assert(vqf_update(&f,g,a,0.0005f) && !f.ready);
    assert(vqf_update(&f,g,a,0.0005f) && f.ready);
    // Corrupted internal covariance and sampling state must fail before use.
    for(unsigned axis=0;axis<3;axis++){
        assert(vqf_init(&f,0.001f));f.biasP[axis*4]=-1;assert(!vqf_update(&f,g,a,0.001f));
    }
    assert(vqf_init(&f,0.001f));f.biasP[1]=NAN;assert(!vqf_update(&f,g,a,0.001f));
    assert(vqf_init(&f,0.001f));f.gyrTs=0;assert(!vqf_update(&f,g,a,0.001f));
    assert(vqf_init(&f,0.001f));f.pending_s=NAN;assert(!vqf_update(&f,g,a,0.001f));
    assert(vqf_init(&f,0.001f));f.pending_s=f.gyrTs;assert(!vqf_update(&f,g,a,0.001f));
    assert(vqf_init(&f,0.001f));f.ready=true;f.fault=true;
    assert(!vqf_update(&f,g,a,0.001f) && !f.ready);
    std::puts("VQF timing, bias reset and fault cases passed");
}
