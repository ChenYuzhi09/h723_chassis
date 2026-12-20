/* Six-axis C adaptation of VQF, based on the local VQF_filter reference.
 * Original algorithm: Copyright (c) 2021 Daniel Laidig.
 * SPDX-License-Identifier: MIT.
 * Core equations retain reference field names; public integration is project-specific. */
#include "vqf.h"
#include <float.h>
#include <math.h>
#include <string.h>

/* 即使不以 NaN 表示初始化，有限数假设仍会破坏 isfinite 异常检查。 */
#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
#error "VQF requires NaN/Inf support: use armclang -ffp-mode=full; disable finite-math-only."
#endif

#define EPS     FLT_EPSILON
#define M_SQRT2 1.41421356237309504880
#define RAD2DEG 57.295779513f
#define M_PIf   3.14159265358979323846f

static float vqf_square(float x)
{
    return x * x;
}
static float vqf_max(float a, float b)
{
    return a > b ? a : b;
}

static vqf_real_t vqf_norm(const vqf_real_t vec[], size_t N)
{
    vqf_real_t s = 0;
    for (size_t i = 0; i < N; i++)
    {
        s += vec[i] * vec[i];
    }
    return sqrtf(s);
}

static void vqf_normalize(vqf_real_t vec[], size_t N)
{
    vqf_real_t n = vqf_norm(vec, N);
    if (n < EPS)
    {
        return;
    }
    for (size_t i = 0; i < N; i++)
    {
        vec[i] /= n;
    }
}

static void vqf_clip(vqf_real_t vec[], size_t N, vqf_real_t min, vqf_real_t max)
{
    for (size_t i = 0; i < N; i++)
    {
        if (vec[i] < min)
        {
            vec[i] = min;
        }
        else if (vec[i] > max)
        {
            vec[i] = max;
        }
    }
}

static void vqf_quatMultiply(const vqf_real_t q1[4], const vqf_real_t q2[4], vqf_real_t out[4])
{
    vqf_real_t w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    vqf_real_t x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    vqf_real_t y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    vqf_real_t z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
    out[0]       = w;
    out[1]       = x;
    out[2]       = y;
    out[3]       = z;
}

static void vqf_quatRotate(const vqf_real_t q[4], const vqf_real_t v[3], vqf_real_t out[3])
{
    vqf_real_t x = (1 - 2 * q[2] * q[2] - 2 * q[3] * q[3]) * v[0] + 2 * v[1] * (q[2] * q[1] - q[0] * q[3]) + 2 * v[2] * (q[0] * q[2] + q[3] * q[1]);
    vqf_real_t y = 2 * v[0] * (q[0] * q[3] + q[2] * q[1]) + v[1] * (1 - 2 * q[1] * q[1] - 2 * q[3] * q[3]) + 2 * v[2] * (q[2] * q[3] - q[1] * q[0]);
    vqf_real_t z = 2 * v[0] * (q[3] * q[1] - q[0] * q[2]) + 2 * v[1] * (q[0] * q[1] + q[3] * q[2]) + v[2] * (1 - 2 * q[1] * q[1] - 2 * q[2] * q[2]);
    out[0]       = x;
    out[1]       = y;
    out[2]       = z;
}

static void filterCoeffs(vqf_real_t tau, vqf_real_t Ts, vqf_double_t outB[], vqf_double_t outA[])
{
    vqf_double_t fc = (M_SQRT2 / (2.0 * 3.14159265358979323846)) / (vqf_double_t) (tau);
    vqf_double_t C  = tan(3.14159265358979323846 * fc * (vqf_double_t) (Ts));
    vqf_double_t D  = C * C + M_SQRT2 * C + 1;
    vqf_double_t b0 = C * C / D;
    outB[0]         = b0;
    outB[1]         = 2 * b0;
    outB[2]         = b0;
    outA[0]         = 2 * (C * C - 1) / D;
    outA[1]         = (1 - M_SQRT2 * C + C * C) / D;
}

static void filterInitialState(vqf_real_t x0, const vqf_double_t b[3], const vqf_double_t a[2], vqf_double_t out[])
{
    out[0] = x0 * (1 - b[0]);
    out[1] = x0 * (b[2] - a[1]);
}

static vqf_real_t filterStep(vqf_real_t x, const vqf_double_t b[3], const vqf_double_t a[2], vqf_double_t state[2])
{
    vqf_double_t y = b[0] * x + state[0];
    state[0]       = b[1] * x - a[0] * y + state[1];
    state[1]       = b[2] * x - a[1] * y;
    return y;
}

static void filterVec(const vqf_real_t x[], size_t N, vqf_real_t tau, vqf_real_t Ts, const vqf_double_t b[3],
                      const vqf_double_t a[2], vqf_double_t state[], vqf_real_t out[], VqfFilterStatus *status)
{
    if (!status->ready)
    {
        if (status->samples == 0U)
        {
            memset(state, 0, 2U * N * sizeof(*state));
        }
        status->samples++;
        for (size_t i = 0; i < N; i++)
        {
            state[2 + i] += x[i];
            out[i] = state[2 + i] / (double) status->samples;
        }
        if ((double) status->samples * Ts >= tau)
        {
            for (size_t i = 0; i < N; i++)
            {
                filterInitialState(out[i], b, a, state + 2 * i);
            }
            status->ready = true;
        }
        return;
    }
    for (size_t i = 0; i < N; i++)
    {
        out[i] = filterStep(x[i], b, a, state + 2 * i);
    }
}

static void matrix3SetToScaledIdentity(vqf_real_t scale, vqf_real_t out[9])
{
    memset(out, 0, 9 * sizeof(vqf_real_t));
    out[0] = out[4] = out[8] = scale;
}

static void matrix3Multiply(const vqf_real_t in1[9], const vqf_real_t in2[9], vqf_real_t out[9])
{
    vqf_real_t tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[1] * in2[3] + in1[2] * in2[6];
    tmp[1] = in1[0] * in2[1] + in1[1] * in2[4] + in1[2] * in2[7];
    tmp[2] = in1[0] * in2[2] + in1[1] * in2[5] + in1[2] * in2[8];
    tmp[3] = in1[3] * in2[0] + in1[4] * in2[3] + in1[5] * in2[6];
    tmp[4] = in1[3] * in2[1] + in1[4] * in2[4] + in1[5] * in2[7];
    tmp[5] = in1[3] * in2[2] + in1[4] * in2[5] + in1[5] * in2[8];
    tmp[6] = in1[6] * in2[0] + in1[7] * in2[3] + in1[8] * in2[6];
    tmp[7] = in1[6] * in2[1] + in1[7] * in2[4] + in1[8] * in2[7];
    tmp[8] = in1[6] * in2[2] + in1[7] * in2[5] + in1[8] * in2[8];
    memcpy(out, tmp, sizeof(tmp));
}

static void matrix3MultiplyTpsFirst(const vqf_real_t in1[9], const vqf_real_t in2[9], vqf_real_t out[9])
{
    vqf_real_t tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[3] * in2[3] + in1[6] * in2[6];
    tmp[1] = in1[0] * in2[1] + in1[3] * in2[4] + in1[6] * in2[7];
    tmp[2] = in1[0] * in2[2] + in1[3] * in2[5] + in1[6] * in2[8];
    tmp[3] = in1[1] * in2[0] + in1[4] * in2[3] + in1[7] * in2[6];
    tmp[4] = in1[1] * in2[1] + in1[4] * in2[4] + in1[7] * in2[7];
    tmp[5] = in1[1] * in2[2] + in1[4] * in2[5] + in1[7] * in2[8];
    tmp[6] = in1[2] * in2[0] + in1[5] * in2[3] + in1[8] * in2[6];
    tmp[7] = in1[2] * in2[1] + in1[5] * in2[4] + in1[8] * in2[7];
    tmp[8] = in1[2] * in2[2] + in1[5] * in2[5] + in1[8] * in2[8];
    memcpy(out, tmp, sizeof(tmp));
}

static void matrix3MultiplyTpsSecond(const vqf_real_t in1[9], const vqf_real_t in2[9], vqf_real_t out[9])
{
    vqf_real_t tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[1] * in2[1] + in1[2] * in2[2];
    tmp[1] = in1[0] * in2[3] + in1[1] * in2[4] + in1[2] * in2[5];
    tmp[2] = in1[0] * in2[6] + in1[1] * in2[7] + in1[2] * in2[8];
    tmp[3] = in1[3] * in2[0] + in1[4] * in2[1] + in1[5] * in2[2];
    tmp[4] = in1[3] * in2[3] + in1[4] * in2[4] + in1[5] * in2[5];
    tmp[5] = in1[3] * in2[6] + in1[4] * in2[7] + in1[5] * in2[8];
    tmp[6] = in1[6] * in2[0] + in1[7] * in2[1] + in1[8] * in2[2];
    tmp[7] = in1[6] * in2[3] + in1[7] * in2[4] + in1[8] * in2[5];
    tmp[8] = in1[6] * in2[6] + in1[7] * in2[7] + in1[8] * in2[8];
    memcpy(out, tmp, sizeof(tmp));
}

static bool matrix3Inv(const vqf_real_t in[9], vqf_real_t out[9])
{
    vqf_double_t A   = in[4] * in[8] - in[5] * in[7];
    vqf_double_t D   = in[2] * in[7] - in[1] * in[8];
    vqf_double_t G   = in[1] * in[5] - in[2] * in[4];
    vqf_double_t B   = in[5] * in[6] - in[3] * in[8];
    vqf_double_t E   = in[0] * in[8] - in[2] * in[6];
    vqf_double_t H   = in[2] * in[3] - in[0] * in[5];
    vqf_double_t C   = in[3] * in[7] - in[4] * in[6];
    vqf_double_t F   = in[1] * in[6] - in[0] * in[7];
    vqf_double_t I   = in[0] * in[4] - in[1] * in[3];
    vqf_double_t det = in[0] * A + in[1] * B + in[2] * C;
    if (det >= -EPS && det <= EPS)
    {
        memset(out, 0, 9 * sizeof(vqf_real_t));
        return false;
    }
    out[0] = A / det;
    out[1] = D / det;
    out[2] = G / det;
    out[3] = B / det;
    out[4] = E / det;
    out[5] = H / det;
    out[6] = C / det;
    out[7] = F / det;
    out[8] = I / det;
    return true;
}

static void vqf_core_init(VqfInfo *f, float dt)
{
    // 初始化参数
    f->tauAcc                       = 3.0f;
    f->motionBiasEstEnabled         = true;
    f->restBiasEstEnabled           = true;
    f->biasSigmaInit                = 0.5f;
    f->biasForgettingTime           = 100.0f;
    f->biasClip                     = 2.0f;
    f->biasSigmaMotion              = 0.1f;
    f->biasVerticalForgettingFactor = 0.0001f;
    f->biasSigmaRest                = 0.03f;
    f->restMinT                     = 1.5f;
    f->restFilterTau                = 0.5f;
    f->restThGyr                    = 2.0f;
    f->restThAcc                    = 0.5f;

    // 时间常数
    f->gyrTs = dt;
    f->accTs = dt;

    // 计算滤波器系数
    filterCoeffs(f->tauAcc, f->accTs, f->accLpB, f->accLpA);
    f->biasP0 = vqf_square(f->biasSigmaInit * 100.0f);
    f->biasV  = vqf_square(0.1f * 100.0f) * f->accTs / f->biasForgettingTime;

    vqf_real_t pMotion = vqf_square(f->biasSigmaMotion * 100.0f);
    f->biasMotionW     = vqf_square(pMotion) / f->biasV + pMotion;
    f->biasVerticalW   = f->biasMotionW / vqf_max(f->biasVerticalForgettingFactor, 1e-10f);

    vqf_real_t pRest = vqf_square(f->biasSigmaRest * 100.0f);
    f->biasRestW     = vqf_square(pRest) / f->biasV + pRest;

    filterCoeffs(f->restFilterTau, f->gyrTs, f->restGyrLpB, f->restGyrLpA);
    filterCoeffs(f->restFilterTau, f->accTs, f->restAccLpB, f->restAccLpA);

    // 重置状态
    f->gyrQuat[0]   = 1;
    f->gyrQuat[1]   = 0;
    f->gyrQuat[2]   = 0;
    f->gyrQuat[3]   = 0;
    f->accQuat[0]   = 1;
    f->accQuat[1]   = 0;
    f->accQuat[2]   = 0;
    f->accQuat[3]   = 0;
    f->restDetected = false;
    memset(f->lastAccLp, 0, sizeof(f->lastAccLp));
    memset(f->bias, 0, sizeof(f->bias));
    matrix3SetToScaledIdentity(f->biasP0, f->biasP);

    f->restLastSquaredDeviations[0] = f->restLastSquaredDeviations[1] = 0.0f;
    f->restT                                                          = 0.0f;
}

static void vqf_step(VqfInfo *f, float gx, float gy, float gz, float ax, float ay, float az)
{
    vqf_real_t gyr[3] = { gx, gy, gz };
    vqf_real_t acc[3] = { ax, ay, az };

    /* ----------------- 更新陀螺仪 ----------------- */
    if (f->restBiasEstEnabled)
    {
        filterVec(gyr, 3, f->restFilterTau, f->gyrTs, f->restGyrLpB, f->restGyrLpA,
                  f->restGyrLpState, f->restLastGyrLp, &f->rest_gyr_status);
        f->restLastSquaredDeviations[0] = vqf_square(gyr[0] - f->restLastGyrLp[0])
                                          + vqf_square(gyr[1] - f->restLastGyrLp[1]) + vqf_square(gyr[2] - f->restLastGyrLp[2]);

        vqf_real_t biasClip = f->biasClip * (M_PIf / 180.0f);
        if (f->restLastSquaredDeviations[0] >= vqf_square(f->restThGyr * (M_PIf / 180.0f))
            || fabsf(f->restLastGyrLp[0]) > biasClip || fabsf(f->restLastGyrLp[1]) > biasClip
            || fabsf(f->restLastGyrLp[2]) > biasClip)
        {
            f->restT        = 0.0;
            f->restDetected = false;
        }
    }

    vqf_real_t gyrNoBias[3] = { gyr[0] - f->bias[0], gyr[1] - f->bias[1], gyr[2] - f->bias[2] };
    vqf_real_t gyrNorm      = vqf_norm(gyrNoBias, 3);
    vqf_real_t angle        = gyrNorm * f->gyrTs;
    if (gyrNorm > EPS)
    {
        vqf_real_t c              = cosf(angle / 2);
        vqf_real_t s              = sinf(angle / 2) / gyrNorm;
        vqf_real_t gyrStepQuat[4] = { c, s * gyrNoBias[0], s * gyrNoBias[1], s * gyrNoBias[2] };
        vqf_quatMultiply(f->gyrQuat, gyrStepQuat, f->gyrQuat);
        vqf_normalize(f->gyrQuat, 4);
    }

    /* ----------------- 更新加速度计 ----------------- */
    if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f)
    {
        return;
    }

    if (f->restBiasEstEnabled)
    {
        filterVec(acc, 3, f->restFilterTau, f->accTs, f->restAccLpB, f->restAccLpA,
                  f->restAccLpState, f->restLastAccLp, &f->rest_acc_status);
        f->restLastSquaredDeviations[1] = vqf_square(acc[0] - f->restLastAccLp[0])
                                          + vqf_square(acc[1] - f->restLastAccLp[1]) + vqf_square(acc[2] - f->restLastAccLp[2]);

        if (f->restLastSquaredDeviations[1] >= vqf_square(f->restThAcc))
        {
            f->restT        = 0.0;
            f->restDetected = false;
        }
        else
        {
            f->restT += f->accTs;
            if (f->restT >= f->restMinT)
            {
                f->restDetected = true;
            }
        }
    }

    vqf_real_t accEarth[3];
    vqf_quatRotate(f->gyrQuat, acc, accEarth);
    filterVec(accEarth, 3, f->tauAcc, f->accTs, f->accLpB, f->accLpA, f->accLpState, f->lastAccLp, &f->acc_status);

    vqf_quatRotate(f->accQuat, f->lastAccLp, accEarth);
    vqf_normalize(accEarth, 3);

    vqf_real_t accCorrQuat[4];
    vqf_real_t q_w = sqrtf(fmaxf(0.0f, (accEarth[2] + 1) / 2));
    if (q_w > 1e-6f)
    {
        accCorrQuat[0] = q_w;
        accCorrQuat[1] = 0.5f * accEarth[1] / q_w;
        accCorrQuat[2] = -0.5f * accEarth[0] / q_w;
        accCorrQuat[3] = 0;
    }
    else
    {
        accCorrQuat[0] = 0;
        accCorrQuat[1] = 1;
        accCorrQuat[2] = 0;
        accCorrQuat[3] = 0;
    }
    vqf_quatMultiply(accCorrQuat, f->accQuat, f->accQuat);
    vqf_normalize(f->accQuat, 4);

    f->lastAccCorrAngularRate = acosf(fminf(1.0f, fmaxf(-1.0f, accEarth[2]))) / f->accTs;

    // 卡尔曼零偏估计 (Kalman Filter Bias Estimation)
    if (f->motionBiasEstEnabled || f->restBiasEstEnabled)
    {
        vqf_real_t biasClip = f->biasClip * (M_PIf / 180.0f);
        vqf_real_t accGyrQuat[4], R[9], biasLp[2];

        vqf_quatMultiply(f->accQuat, f->gyrQuat, accGyrQuat);
        R[0] = 1 - 2 * vqf_square(accGyrQuat[2]) - 2 * vqf_square(accGyrQuat[3]);
        R[1] = 2 * (accGyrQuat[2] * accGyrQuat[1] - accGyrQuat[0] * accGyrQuat[3]);
        R[2] = 2 * (accGyrQuat[0] * accGyrQuat[2] + accGyrQuat[3] * accGyrQuat[1]);
        R[3] = 2 * (accGyrQuat[0] * accGyrQuat[3] + accGyrQuat[2] * accGyrQuat[1]);
        R[4] = 1 - 2 * vqf_square(accGyrQuat[1]) - 2 * vqf_square(accGyrQuat[3]);
        R[5] = 2 * (accGyrQuat[2] * accGyrQuat[3] - accGyrQuat[1] * accGyrQuat[0]);
        R[6] = 2 * (accGyrQuat[3] * accGyrQuat[1] - accGyrQuat[0] * accGyrQuat[2]);
        R[7] = 2 * (accGyrQuat[0] * accGyrQuat[1] + accGyrQuat[3] * accGyrQuat[2]);
        R[8] = 1 - 2 * vqf_square(accGyrQuat[1]) - 2 * vqf_square(accGyrQuat[2]);

        biasLp[0] = R[0] * f->bias[0] + R[1] * f->bias[1] + R[2] * f->bias[2];
        biasLp[1] = R[3] * f->bias[0] + R[4] * f->bias[1] + R[5] * f->bias[2];

        filterVec(R, 9, f->tauAcc, f->accTs, f->accLpB, f->accLpA, f->motionBiasEstRLpState, R, &f->motion_r_status);
        filterVec(biasLp, 2, f->tauAcc, f->accTs, f->accLpB, f->accLpA, f->motionBiasEstBiasLpState, biasLp, &f->motion_bias_status);

        vqf_real_t w[3], e[3];
        if (f->restDetected && f->restBiasEstEnabled)
        {
            e[0] = f->restLastGyrLp[0] - f->bias[0];
            e[1] = f->restLastGyrLp[1] - f->bias[1];
            e[2] = f->restLastGyrLp[2] - f->bias[2];
            matrix3SetToScaledIdentity(1.0, R);
            w[0] = w[1] = w[2] = f->biasRestW;
        }
        else if (f->motionBiasEstEnabled)
        {
            e[0] = -accEarth[1] / f->accTs + biasLp[0] - R[0] * f->bias[0] - R[1] * f->bias[1] - R[2] * f->bias[2];
            e[1] = accEarth[0] / f->accTs + biasLp[1] - R[3] * f->bias[0] - R[4] * f->bias[1] - R[5] * f->bias[2];
            e[2] = -R[6] * f->bias[0] - R[7] * f->bias[1] - R[8] * f->bias[2];
            w[0] = f->biasMotionW;
            w[1] = f->biasMotionW;
            w[2] = f->biasVerticalW;
        }
        else
        {
            w[0] = w[1] = w[2] = -1.0f;
        }

        if (f->biasP[0] < f->biasP0)
        {
            f->biasP[0] += f->biasV;
        }
        if (f->biasP[4] < f->biasP0)
        {
            f->biasP[4] += f->biasV;
        }
        if (f->biasP[8] < f->biasP0)
        {
            f->biasP[8] += f->biasV;
        }

        if (w[0] >= 0)
        {
            vqf_clip(e, 3, -biasClip, biasClip);
            vqf_real_t K[9];
            matrix3MultiplyTpsSecond(f->biasP, R, K);
            matrix3Multiply(R, K, K);
            K[0] += w[0];
            K[4] += w[1];
            K[8] += w[2];
            if (!matrix3Inv(K, K))
            {
                f->fault = true;
                return;
            }
            matrix3MultiplyTpsFirst(R, K, K);
            matrix3Multiply(f->biasP, K, K);

            f->bias[0] += K[0] * e[0] + K[1] * e[1] + K[2] * e[2];
            f->bias[1] += K[3] * e[0] + K[4] * e[1] + K[5] * e[2];
            f->bias[2] += K[6] * e[0] + K[7] * e[1] + K[8] * e[2];

            matrix3Multiply(K, R, K);
            matrix3Multiply(K, f->biasP, K);
            for (size_t i = 0; i < 9; i++)
            {
                f->biasP[i] -= K[i];
            }

            vqf_clip(f->bias, 3, -biasClip, biasClip);
        }
    }
}

bool vqf_init(VqfInfo *f, float sample_period_s)
{
    if (f == NULL)
    {
        return false;
    }
    memset(f, 0, sizeof(*f));
    if (!isfinite(sample_period_s) || sample_period_s < 0.0001f || sample_period_s > 0.02f)
    {
        f->fault = true;
        return false;
    }
    vqf_core_init(f, sample_period_s);
    f->q[0]        = 1.0f;
    f->initialized = true;
    return true;
}

void vqf_reset_bias(VqfInfo *f)
{
    if (f == NULL || !f->initialized || f->fault)
    {
        return;
    }
    memset(f->bias, 0, sizeof(f->bias));
    matrix3SetToScaledIdentity(f->biasP0, f->biasP);
    f->rest_gyr_status    = (VqfFilterStatus) { 0 };
    f->rest_acc_status    = (VqfFilterStatus) { 0 };
    f->motion_r_status    = (VqfFilterStatus) { 0 };
    f->motion_bias_status = (VqfFilterStatus) { 0 };
    f->restDetected       = false;
    f->restT              = 0.0f;
    f->pending_s          = 0.0;
    memset(f->gyro_sum, 0, sizeof(f->gyro_sum));
    memset(f->accel_sum, 0, sizeof(f->accel_sum));
}

static bool vqf_covariance_valid(const VqfInfo *f)
{
    for (size_t i = 0; i < 9; i++)
    {
        if (!isfinite(f->biasP[i]))
        {
            return false;
        }
    }
    return f->biasP[0] >= 0.0f && f->biasP[4] >= 0.0f && f->biasP[8] >= 0.0f;
}

bool vqf_update(VqfInfo *f, const float gyro[3], const float accel[3], float dt)
{
    if (f == NULL)
    {
        return false;
    }
    if (f->fault)
    {
        f->ready = false;
        return false;
    }
    if (!f->initialized || gyro == NULL || accel == NULL || !isfinite(dt) || dt <= 0.0f || dt > 0.02f)
    {
        goto bad;
    }
    /* 周期与累计量损坏时不能进入重采样循环，否则可能停滞或无界补算。 */
    if (!isfinite(f->gyrTs) || f->gyrTs < 0.0001f || f->gyrTs > 0.02f || f->accTs != f->gyrTs
        || !isfinite(f->pending_s) || f->pending_s < 0.0 || f->pending_s >= f->gyrTs
        || !vqf_covariance_valid(f))
    {
        goto bad;
    }
    for (size_t i = 0; i < 3; i++)
    {
        if (!isfinite(gyro[i]) || !isfinite(accel[i]) || fabsf(gyro[i]) > 100.0f || fabsf(accel[i]) > 1000.0f)
        {
            goto bad;
        }
    }
    /* 全零加速度没有倾斜参考，交给核心跳过校正；陀螺积分仍有效。
     * 不能仅凭此样本锁存故障，短暂无重力参考不等于 SPI/传感器失效。 */
    double       remaining = dt;
    const double period    = f->gyrTs;
    while (remaining > 0.0)
    {
        const double needed   = period - f->pending_s;
        const bool   complete = remaining >= needed;
        const double part     = complete ? needed : remaining;
        for (size_t i = 0; i < 3; i++)
        {
            f->gyro_sum[i] += gyro[i] * part;
            f->accel_sum[i] += accel[i] * part;
        }
        f->pending_s += part;
        remaining -= part;
        if (!complete)
        {
            break;
        }
        float g[3], a[3];
        for (size_t i = 0; i < 3; i++)
        {
            g[i] = (float) (f->gyro_sum[i] / period);
            a[i] = (float) (f->accel_sum[i] / period);
        }
        vqf_step(f, g[0], g[1], g[2], a[0], a[1], a[2]);
        if (f->fault || !vqf_covariance_valid(f))
        {
            goto bad;
        }
        vqf_quatMultiply(f->accQuat, f->gyrQuat, f->q);
        double qnorm = 0.0;
        for (size_t i = 0; i < 4; i++)
        {
            if (!isfinite(f->q[i]))
            {
                goto bad;
            }
            qnorm += (double) f->q[i] * f->q[i];
        }
        if (qnorm < 0.5 || qnorm > 1.5)
        {
            goto bad;
        }
        for (size_t i = 0; i < 3; i++)
        {
            if (!isfinite(f->bias[i]))
            {
                goto bad;
            }
        }
        vqf_normalize(f->q, 4);
        f->ready     = true;
        f->pending_s = 0.0;
        memset(f->gyro_sum, 0, sizeof(f->gyro_sum));
        memset(f->accel_sum, 0, sizeof(f->accel_sum));
    }
    return true;
bad:
    f->fault = true;
    f->ready = false;
    return false;
}
