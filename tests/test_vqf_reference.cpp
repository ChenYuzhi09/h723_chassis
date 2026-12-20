#include "vqf.h"
#include "vqf.hpp"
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
    float max_error=0, max_bias_error=0;
    for(unsigned scenario=0;scenario<6;scenario++) {
        VqfInfo port;
        assert(vqf_init(&port,0.001f));
        VQF reference(0.001f);
        for(unsigned i=0;i<120000;i++) {
            float t=i*0.001f;
            float g[3]={0,0,0},a[3]={0,0,9.718f};
            if(scenario==1){ a[0]=3; a[1]=4; a[2]=8; }
            if(scenario==2){g[2]=0.6f;}
            if(scenario==3){
                g[0]=0.2f*std::sin(t);g[1]=0.15f*std::cos(0.7f*t);g[2]=0.1f;
                a[0]=0.5f*std::sin(2*t);a[1]=0.3f*std::cos(3*t);
            }
            if(scenario==4){
                g[2]=8.0f;
                if(i>=20000 && i%5000<200) a[2]=0;
            }
            if(scenario==5){
                g[0]=3.0f*std::sin(1.7f*t);g[1]=2.0f*std::cos(2.3f*t);
                g[2]=15.0f*std::cos(1.3f*t);
                if(i>=4000 && i%1000<20) a[0]=30;
            }
            g[0]+=0.002f;g[1]-=0.003f;g[2]+=0.001f;
            reference.update(g,a);
            assert(vqf_update(&port,g,a,0.001f) && port.ready && !port.fault);
            float q[4],b[3]; reference.getQuat6D(q); reference.getBiasEstimate(b);
            float error=distance(q,port.q);
            max_error=std::fmax(max_error,error);
            assert(error<0.002f);
            for(unsigned axis=0;axis<3;axis++) {
                float e=std::fabs(b[axis]-port.bias[axis]);
                max_bias_error=std::fmax(max_bias_error,e); assert(e<0.0002f);
            }
        }
    }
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
    std::printf("official reference: max quaternion distance %.9g, bias error %.9g rad/s; timing and fault cases passed\n",max_error,max_bias_error);
}
