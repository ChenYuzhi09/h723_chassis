/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : lpf.c
  * @brief          : lowpass filter 
  * @author         : GrassFan Wang
  * @date           : 2025/12/28
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "lpf.h"
#include <string.h>

float sign(float input)
{
    return (input > 0.0f) - (input < 0.0f);
}

/**
  * @brief 初始化一阶低通滤波器.
  * @param lpf: 一阶低通滤波器结构体.
  * @param alpha: 滤波器系数.
  * @param Frame_Period: 采样周期.
  * @retval 无.
  */
void low_pass_filter1p_init(LowPassFilter1pInfo *lpf, float alpha)
{
    lpf->initialized = false;
    lpf->alpha       = alpha;
    lpf->input       = 0;
    lpf->output      = 0;
}

/**
  * @brief 更新一阶低通滤波器数据.
  * @param input: 当前输入.
  * @retval 滤波后的值.
  */
float low_pass_filter1p_update(LowPassFilter1pInfo *lpf, float input)
{
    lpf->input = input;

    if (lpf->initialized == false)
    {
        lpf->output      = lpf->input; //第一次进入更新函数 输出等于这次输入
        lpf->initialized = true;
    }

    /*滤波器系数 = Alhpa 0< Alhpa <1 当滤波系数越小，滤波曲线越平稳，但是滞后性更大。
                                   当滤波系数越大，滤波曲线越接近实际值，滞后性小，但是滤波曲线更抖 */

    //滤波值 = Alhpa * 上一次输出 + （1 - Alhpa)*这次输入
    lpf->output = lpf->alpha * lpf->output + (1.f - lpf->alpha) * lpf->input;

    return lpf->output;
}

/**
  * @brief 初始化二阶低通滤波器.
  * @param alpha[3]: 滤波器系数[3].
  * @retval 无.
  */
void low_pass_filter2p_init(LowPassFilter2pInfo *lpf, float alpha[3])
{
    lpf->initialized = false;
    memcpy(lpf->alpha, alpha, sizeof(lpf->alpha));
    lpf->input = 0;
    memset(lpf->output, 0, sizeof(lpf->output));
}

/**
  * @brief 更新二阶低通滤波器数据.
  * @param input: 当前输入.
  * @retval 滤波后的值.
  */
float low_pass_filter2p_update(LowPassFilter2pInfo *lpf, float input)
{
    lpf->input = input;

    if (lpf->initialized == false)
    {
        lpf->output[0]   = lpf->input;
        lpf->output[1]   = lpf->input;
        lpf->output[2]   = lpf->input;
        lpf->initialized = true;
    }

    lpf->output[0] = lpf->output[1];
    lpf->output[1] = lpf->output[2];
    lpf->output[2] = lpf->alpha[0] * lpf->output[1] + lpf->alpha[1] * lpf->output[0]
                     + lpf->alpha[2] * lpf->input;

    return lpf->output[2];
}
//------------------------------------------------------------------------------
