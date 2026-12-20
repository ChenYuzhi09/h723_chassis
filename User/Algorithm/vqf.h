/* Six-axis C adaptation of VQF, based on the local VQF_filter reference.
 * Original algorithm: Copyright (c) 2021 Daniel Laidig.
 * SPDX-License-Identifier: MIT.
 * Core equations retain reference field names; public integration is project-specific. */
#ifndef VQF_H
#define VQF_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif
typedef float  vqf_real_t;
typedef double vqf_double_t;

typedef struct
{
    bool     ready;
    uint32_t samples;
} VqfFilterStatus;

/**
 * @brief VQF滤波器结构体
 */
typedef struct
{
    /* ================= 参数 (Params) ================= */
    vqf_real_t tauAcc;
    bool       motionBiasEstEnabled;
    bool       restBiasEstEnabled;
    vqf_real_t biasSigmaInit;
    vqf_real_t biasForgettingTime;
    vqf_real_t biasClip;
    vqf_real_t biasSigmaMotion;
    vqf_real_t biasVerticalForgettingFactor;
    vqf_real_t biasSigmaRest;
    vqf_real_t restMinT;
    vqf_real_t restFilterTau;
    vqf_real_t restThGyr;
    vqf_real_t restThAcc;

    /* ================= 系数 (Coeffs) ================= */
    vqf_real_t   gyrTs;
    vqf_real_t   accTs;
    vqf_double_t accLpB[3];
    vqf_double_t accLpA[2];
    vqf_real_t   biasP0;
    vqf_real_t   biasV;
    vqf_real_t   biasMotionW;
    vqf_real_t   biasVerticalW;
    vqf_real_t   biasRestW;
    vqf_double_t restGyrLpB[3];
    vqf_double_t restGyrLpA[2];
    vqf_double_t restAccLpB[3];
    vqf_double_t restAccLpA[2];

    /* ================= 状态 (State) ================= */
    vqf_real_t      gyrQuat[4];
    vqf_real_t      accQuat[4];
    bool            restDetected;
    vqf_real_t      lastAccLp[3];
    vqf_double_t    accLpState[6];
    vqf_real_t      lastAccCorrAngularRate;
    vqf_real_t      bias[3];
    vqf_real_t      biasP[9];
    vqf_double_t    motionBiasEstRLpState[18];
    vqf_double_t    motionBiasEstBiasLpState[4];
    vqf_real_t      restLastSquaredDeviations[2];
    vqf_real_t      restT;
    vqf_real_t      restLastGyrLp[3];
    vqf_double_t    restGyrLpState[6];
    vqf_real_t      restLastAccLp[3];
    vqf_double_t    restAccLpState[6];
    VqfFilterStatus acc_status, rest_gyr_status, rest_acc_status;
    VqfFilterStatus motion_r_status, motion_bias_status;

    /* ================= 输出 (Outputs) ================= */
    float  q[4];
    bool   initialized, ready, fault;
    double pending_s, gyro_sum[3], accel_sum[3];
} VqfInfo;

/* 初始化独立实例，周期单位 s；失败锁存 fault。 */
bool vqf_init(VqfInfo *f, float sample_period_s);
/* 输入为已扣基础零偏的 rad/s、m/s²；dt 为本次实测间隔。
 * 全零加速度仅跳过加速度校正，继续陀螺积分；传感器通信有效性由调用方检查。
 * 按时间加权重采样到初始化周期；输出最多滞后一个周期。
 * dt 必须在 (0, 0.02] s，异常锁存 fault，返回 false；不分配动态内存。 */
bool vqf_update(VqfInfo *f, const float gyro[3], const float accel[3], float dt);
/* 基础零偏改变后丢弃残余估计与未完成采样，保留姿态；仅由实例所属任务调用。 */
void vqf_reset_bias(VqfInfo *f);
#ifdef __cplusplus
}
#endif
#endif
