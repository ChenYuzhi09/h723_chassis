#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "kalman_filter.h"
#include "test_alloc.h"

static void inverse_cases(void)
{
    float data[4]={4,7,2,6}, out[4];
    Matrix a,b;
    matrix_init(&a,2,2,data); matrix_init(&b,2,2,out);
    assert(matrix_inverse(&a,&b)==MATRIX_OK);
    assert(fabsf(out[0]-0.6f)<1e-6f && fabsf(out[1]+0.7f)<1e-6f);
    assert(fabsf(out[2]+0.2f)<1e-6f && fabsf(out[3]-0.4f)<1e-6f);
    data[0]=1;data[1]=2;data[2]=2;data[3]=4;
    assert(matrix_inverse(&a,&b)==MATRIX_SINGULAR);
    data[0]=NAN; assert(matrix_inverse(&a,&b)==MATRIX_INVALID_DATA);
    data[0]=INFINITY; assert(matrix_inverse(&a,&b)==MATRIX_INVALID_DATA);
    matrix_init(&a,1,1,data); matrix_init(&b,1,1,out);
    data[0]=FLT_MIN*2;
    assert(matrix_inverse(&a,&b)==MATRIX_OK && isfinite(out[0]));
    data[0]=nextafterf(0,1);
    assert(matrix_inverse(&a,&b)==MATRIX_INVALID_DATA);
    matrix_init(&a,1,2,data);
    assert(matrix_inverse(&a,&b)==MATRIX_SIZE_ERROR);
}

static void attenuate(KalmanFilterInfo *kf) { kf->data.K[0]*=0.5f; }
static void poison_prediction(KalmanFilterInfo *kf) { kf->mat_status=MATRIX_INVALID_DATA; }

int main(int argc,char **argv)
{
    assert(argc==2);
    if(!strcmp(argv[1],"inverse")) inverse_cases();
    else {
        KalmanFilterInfo kf={0};
        kalman_filter_init(&kf,1,0,1);
        kf.data.A[0]=1; kf.data.H[0]=1; kf.data.P[0]=1; kf.data.R[0]=1;
        kf.measured_vector[0]=1;
        if(!strcmp(argv[1],"joseph")) {
            kf.user_function3=attenuate;
            assert(kalman_filter_update(&kf)!=NULL);
            assert(fabsf(kf.output[0]-0.25f)<1e-6f);
            assert(fabsf(kf.data.P[0]-0.625f)<1e-6f);
        } else if(!strcmp(argv[1],"singular")) {
            kf.data.P[0]=kf.data.R[0]=0;
            assert(kalman_filter_update(&kf)==NULL && kf.mat_status==MATRIX_SINGULAR);
            kf.data.P[0]=1;
            assert(kalman_filter_update(&kf)==NULL); /* 故障不能在下一帧被覆盖。 */
        } else if(!strcmp(argv[1],"callback")) {
            kf.user_function1=poison_prediction;
            assert(kalman_filter_update(&kf)==NULL && kf.mat_status==MATRIX_INVALID_DATA);
        } else assert(!"unknown case");
    }
    imu_test_check_allocations();
    puts("Matrix/Kalman numerical regression passed");
    return 0;
}
