#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <float.h>
#include "test_alloc.h"
/* 使用真实 EKF，直接验证私有观测拒绝/恢复分支。 */
#include "../../User/Algorithm/quaternion.c"

static QuaternionInfo solver;
static float transition[36], covariance[36];

static void init_solver(void)
{
    for (unsigned r = 0; r < 6; r++) {
        transition[r * 6 + r] = 1.0f;
        for (unsigned c = 0; c < 6; c++)
            covariance[r * 6 + c] = r == c ? (r < 4 ? 100000.0f : 100.0f) : 0.1f;
    }
    quaternion_ekf_init(&solver, 10.0f, 0.001f, 1000000.0f, transition, covariance);
}

static void gravity(float roll, float pitch, float a[3])
{
    a[0] = -sinf(pitch) * GRAVITY_ACCEL;
    a[1] = sinf(roll) * cosf(pitch) * GRAVITY_ACCEL;
    a[2] = cosf(roll) * cosf(pitch) * GRAVITY_ACCEL;
}

static void check_angles(float roll, float pitch, float tolerance)
{
    assert(!solver.fault);
    assert(isfinite(solver.euler_angle[0]));
    assert(fabsf(solver.euler_angle[1] - pitch) < tolerance);
    assert(fabsf(solver.euler_angle[2] - roll) < tolerance);
    float norm2 = 0;
    for (unsigned i = 0; i < 4; i++) norm2 += solver.quat[i] * solver.quat[i];
    assert(fabsf(norm2 - 1.0f) < 1e-5f);
}

static void stationary(float roll, float pitch)
{
    float a[3], g[3] = {0};
    gravity(roll, pitch, a);
    quaternion_ekf_update(&solver, g, a, 0.001f);
    check_angles(roll, pitch, 1e-4f);
    float max_error = 0.0f;
    for (unsigned i = 0; i < 60000; i++) {
        gravity(roll, pitch, a);
        a[0] += (i % 2 ? 0.004f : -0.004f);
        a[1] += (i % 3 ? 0.002f : -0.004f);
        g[0] = i % 2 ? 0.0002f : -0.0002f;
        g[1] = i % 2 ? -0.0002f : 0.0002f;
        quaternion_ekf_update(&solver, g, a, i % 2 ? 0.0012f : 0.0008f);
        check_angles(roll, pitch, 0.001f);
        max_error = fmaxf(max_error, fmaxf(fabsf(solver.euler_angle[1] - pitch),
                                         fabsf(solver.euler_angle[2] - roll)));
    }
    printf("60 s static replay: max pitch/roll error %.6f deg\n", max_error * 57.2957795f);
}

static void rotation(void)
{
    float a[3], g[3] = {0};
    gravity(0, 0, a);
    quaternion_ekf_update(&solver, g, a, 0.001f);
    for (unsigned i = 1; i <= 4000; i++) {
        float roll = i <= 2000 ? 0.3f * i * 0.001f : 0.6f;
        g[0] = i <= 2000 ? 0.3f : 0;
        gravity(roll, 0, a);
        quaternion_ekf_update(&solver, g, a, 0.001f);
        check_angles(roll, 0, 0.005f);
    }
    puts("True rotation and stop tracked without angle locking");
}

static void recovery(void)
{
    KalmanFilterInfo *kf = &solver.quaternion_ekf;
    kf->mat.cache_matrix[1].num_rows = kf->mat.cache_matrix[1].num_cols = 3;
    kf->mat.cache_vector[1].num_rows = 3;
    kf->mat.cache_vector[1].num_cols = 1;
    for (unsigned i = 0; i < 9; i++) kf->data.cache_matrix[1][i] = i % 4 == 0 ? 1.0f : 0;
    kf->data.cache_vector[1][0] = 0.1f;
    kf->chi_square_test.result = true;
    kf->chi_square_test.test_flag = true;
    float gain = NAN;
    for (unsigned i = 0; i < 50; i++) assert(quaternion_ekf_chi_sqrt_test(kf, &gain));
    assert(!quaternion_ekf_chi_sqrt_test(kf, &gain));
    assert(gain == 1.0f && !kf->skip_step5 && !kf->chi_square_test.result);
    puts("Observation recovery has a defined gain after 50 rejected updates");
}

static void true_quaternion(float roll, float pitch, float yaw, float q[4])
{
    float cr=cosf(roll/2), sr=sinf(roll/2), cp=cosf(pitch/2), sp=sinf(pitch/2);
    float cy=cosf(yaw/2), sy=sinf(yaw/2);
    q[0]=cr*cp*cy+sr*sp*sy; q[1]=sr*cp*cy-cr*sp*sy;
    q[2]=cr*sp*cy+sr*cp*sy; q[3]=cr*cp*sy-sr*sp*cy;
}

static void check_covariance_psd(const float *p)
{
    /* 用 double LDL' 检查半正定性，独立于固件中的协方差更新公式。 */
    double l[36]={0}, d[6]={0};
    double scale=1;
    for(unsigned i=0;i<6;i++) scale=fmax(scale,p[i*6+i]);
    for(unsigned i=0;i<6;i++) {
        double diag=p[i*6+i];
        for(unsigned k=0;k<i;k++) diag-=l[i*6+k]*l[i*6+k]*d[k];
        assert(diag >= -1e-7*scale);
        d[i]=fmax(diag,1e-12); l[i*6+i]=1;
        for(unsigned j=i+1;j<6;j++) {
            double cross=p[j*6+i];
            for(unsigned k=0;k<i;k++) cross-=l[j*6+k]*l[i*6+k]*d[k];
            l[j*6+i]=cross/d[i];
        }
    }
}

static void multi_axis(unsigned steps, float speed, bool covariance_check)
{
    float a[3], g[3]={0}, max_error=0, max_asymmetry=0;
    double t=0;
    gravity(0,0,a); quaternion_ekf_update(&solver,g,a,0.001f);
    for (unsigned i=0;i<steps;i++) {
        float dt=i%2 ? 0.0012f : 0.0008f;
        float mid=(float)((t+dt/2)*speed);
        float r=0.4f*sinf(0.4f*mid), p=0.35f*sinf(0.3f*mid);
        float rd=0.16f*cosf(0.4f*mid)*speed, pd=0.105f*cosf(0.3f*mid)*speed;
        float yd=(0.25f+0.04f*cosf(0.2f*mid))*speed;
        g[0]=rd-yd*sinf(p);
        g[1]=pd*cosf(r)+yd*sinf(r)*cosf(p);
        g[2]=-pd*sinf(r)+yd*cosf(r)*cosf(p);
        t+=dt;
        r=0.4f*sinf(0.4f*t*speed); p=0.35f*sinf(0.3f*t*speed);
        float yaw=0.25f*t*speed+0.2f*sinf(0.2f*t*speed), truth[4];
        gravity(r,p,a);
        quaternion_ekf_update(&solver,g,a,dt);
        assert(!solver.fault);
        true_quaternion(r,p,yaw,truth);
        float dot=0; for (unsigned k=0;k<4;k++) dot+=truth[k]*solver.quat[k];
        float error=2*acosf(fminf(1.0f,fabsf(dot)));
        max_error=fmaxf(max_error,error);
        assert(error<0.02f);
        float *P=solver.quaternion_ekf.data.P;
        if(i%1000==0) {
            check_covariance_psd(P);
            imu_test_check_allocations();
        }
        for (unsigned row=0;row<6;row++) {
            assert(isfinite(P[row*6+row]) && P[row*6+row]>=0);
            for (unsigned col=0;col<6;col++) {
                assert(isfinite(P[row*6+col]));
                float relative=fabsf(P[row*6+col]-P[col*6+row])
                               /fmaxf(1.0f,fmaxf(fabsf(P[row*6+col]),fabsf(P[col*6+row])));
                max_asymmetry=fmaxf(max_asymmetry,relative);
                if (covariance_check && relative>=0.001f) {
                    printf("Covariance asymmetry at sample %u: P[%u,%u]=%g reverse=%g relative=%g\n",i,row,col,P[row*6+col],P[col*6+row],relative);
                    fflush(stdout); assert(relative<0.001f);
                }
            }
        }
    }
    printf("Multi-axis %.1f s: max orientation error %.5f deg; covariance asymmetry %.6g\n",
           t,max_error*57.2957795f,max_asymmetry);
}

static void pitch_crossing(void)
{
    float a[3], g[3]={0};
    gravity(0,1.4f,a); quaternion_ekf_update(&solver,g,a,0.001f);
    for(unsigned i=1;i<=3000;i++) {
        float pitch=1.4f+0.1f*i*0.001f, truth[4],dot=0;
        g[1]=0.1f; gravity(0,pitch,a);
        quaternion_ekf_update(&solver,g,a,0.001f);
        assert(!solver.fault);
        true_quaternion(0,pitch,0,truth);
        for(unsigned k=0;k<4;k++) dot+=solver.quat[k]*truth[k];
        assert(2*acosf(fminf(1.0f,fabsf(dot)))<0.005f);
    }
    puts("Quaternion remains continuous while pitch crosses 90 degrees");
}

static void acceleration_burst(void)
{
    float a[3]={0,0,GRAVITY_ACCEL},g[3]={0};
    for(unsigned i=0;i<3000;i++) {
        a[0]=i>=1000 && i<1020 ? 3.0f : 0;
        quaternion_ekf_update(&solver,g,a,0.001f);
        check_angles(0,0,0.01f);
    }
    puts("Short acceleration burst rejected without losing attitude");
}

static void residual_bias(void)
{
    float a[3], g[3]={0};
    gravity(0.3f,-0.2f,a); quaternion_ekf_update(&solver,g,a,0.001f);
    for (unsigned i=0;i<180000;i++) {
        float ramp=fminf(1.0f,(float)i/120000.0f);
        g[0]=0.001f*ramp; g[1]=-0.0008f*ramp;
        quaternion_ekf_update(&solver,g,a,0.001f);
        check_angles(0.3f,-0.2f,0.01f);
    }
    printf("Residual bias replay: pitch/roll errors %.5f %.5f deg\n",
           (solver.euler_angle[1]+0.2f)*57.2957795f,(solver.euler_angle[2]-0.3f)*57.2957795f);
}

static void fault_injection(const char *scenario)
{
    float a[3]={0,0,GRAVITY_ACCEL},g[3]={0};
    quaternion_ekf_update(&solver,g,a,0.001f);
    if (!strcmp(scenario,"singular")) {
        memset(solver.quaternion_ekf.data.P,0,36*sizeof(float));
        solver.Q1=solver.Q2=solver.R=0;
    } else if (!strcmp(scenario,"covariance_nan")) {
        solver.quaternion_ekf.data.P[35]=NAN;
    } else if (!strcmp(scenario,"covariance_negative")) {
        solver.quaternion_ekf.data.P[28]=-1;
    } else if (!strcmp(scenario,"state_zero")) {
        memset(solver.quaternion_ekf.data.xhat,0,4*sizeof(float));
    } else if (!strcmp(scenario,"gyro_overflow")) {
        g[0]=FLT_MAX;
    } else if (!strcmp(scenario,"noise_nan")) {
        solver.R=NAN;
    } else if (!strcmp(scenario,"noise_negative")) {
        solver.R=-1;
    }
    quaternion_ekf_update(&solver,g,a,0.001f);
    assert(solver.fault);
    float saved[3]; memcpy(saved,solver.euler_angle,sizeof(saved));
    g[0]=0;
    quaternion_ekf_update(&solver,g,a,0.001f);
    assert(solver.fault && !memcmp(saved,solver.euler_angle,sizeof(saved)));
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    init_solver();
    if (!strcmp(argv[1], "level")) stationary(0, 0);
    else if (!strcmp(argv[1], "tilted")) stationary(0.7f, 0.9f);
    else if (!strcmp(argv[1], "negative")) stationary(-0.5f, -0.4f);
    else if (!strcmp(argv[1], "steep")) stationary(0.2f, 1.4f);
    else if (!strcmp(argv[1], "rotation")) rotation();
    else if (!strcmp(argv[1], "recovery")) recovery();
    else if (!strcmp(argv[1], "multi_axis")) multi_axis(60000,1.0f,false);
    else if (!strcmp(argv[1], "slow_motion")) multi_axis(60000,0.02f,false);
    else if (!strcmp(argv[1], "long_motion")) multi_axis(600000,1.0f,false);
    else if (!strcmp(argv[1], "covariance")) multi_axis(60000,1.0f,true);
    else if (!strcmp(argv[1], "residual_bias")) residual_bias();
    else if (!strcmp(argv[1], "pitch_crossing")) pitch_crossing();
    else if (!strcmp(argv[1], "acceleration_burst")) acceleration_burst();
    else if (!strcmp(argv[1], "singular") || !strcmp(argv[1], "covariance_nan")
             || !strcmp(argv[1], "covariance_negative") || !strcmp(argv[1], "state_zero")
             || !strcmp(argv[1], "gyro_overflow") || !strcmp(argv[1], "noise_nan")
             || !strcmp(argv[1], "noise_negative")) fault_injection(argv[1]);
    else if (!strcmp(argv[1], "invalid")) {
        float a[3] = {0}, g[3] = {0};
        quaternion_ekf_update(&solver, g, a, 0.001f);
        assert(solver.fault);
        solver.fault = false;
        gravity(0, 0, a);
        quaternion_ekf_update(&solver, g, a, 0);
        assert(solver.fault);
        solver.fault = false;
        g[0] = NAN;
        quaternion_ekf_update(&solver, g, a, 0.001f);
        assert(solver.fault);
    } else assert(!"unknown case");
    imu_test_check_allocations();
    return 0;
}
