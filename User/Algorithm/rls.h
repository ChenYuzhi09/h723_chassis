#ifndef RLS_H
#define RLS_H

#include "stdint.h"
#include "matrix.h"

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct
{
    uint8_t sizeof_float;

    uint8_t x_size;
    uint8_t y_size;
    uint8_t p_size;
    float   lamda; //forgetting factor

    struct
    {
        Matrix X;
        Matrix XT;
        Matrix lamda;
        Matrix E;
        Matrix Z;
        Matrix K;
        Matrix W;
        Matrix P;
        Matrix Y;
        Matrix U;
        Matrix k_numerator;
        Matrix k_denominator;
        Matrix cache_matrix[2];
        Matrix cache_vector[2];
        Matrix output;
    } mat;

    MatrixStatus mat_status;

    struct
    {
        float *X;
        float *XT;
        float *lamda;
        float *E;
        float *Z;
        float *K;
        float *W;
        float *Y;
        float *U;
        float *P;
        float *k_numerator;
        float *k_denominator;
        float *cache_matrix[2];
        float *cache_vector[2];
        float *output;

    } data;

} RecursiveLeastSquaresInfo;

extern RecursiveLeastSquaresInfo power_control_rls_info;

/* 单输出模型：p_size == x_size > 0，y_size == 1。
 * 初始化后 lamda 默认 1，可设置为 (0,1]；P 默认 1000*I，可自行调整。
 * 每步填 data.X 和 data.Y[0]，更新后 data.W/output 为参数，data.U 为更新前预测。
 * mat_status != MATRIX_OK 表示初始化/更新失败，更新失败不提交 W/P。
 * 重复初始化前先 rls_deinit；deinit 只用于已初始化或全零的对象。 */
extern void rls_deinit(RecursiveLeastSquaresInfo *rls);
extern void rls_update(RecursiveLeastSquaresInfo *rls);
extern void rls_init(RecursiveLeastSquaresInfo *rls, uint8_t x_size, uint8_t p_size,
                     uint8_t y_size);

#ifdef __cplusplus
}
#endif

#endif
