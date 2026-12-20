/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : lowpass_filter.c
  * @brief          : lowpass filter 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef LOWPASS_FILTER_H
#define LOWPASS_FILTER_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  一阶低通滤波器信息的结构体
 */
typedef struct
{
    bool  initialized; //初始化标志 0:未初始化 1：初始化
    float input;       //当前输入
    float output;      //输出
    float alpha;       //滤波系数
} LowPassFilter1pInfo;

/**
 * @brief 二阶低通滤波器信息的结构体.
 */

typedef struct
{
    bool  initialized; //初始化标志 0:未初始化 1：初始化
    float input;       //当前输入
    float output[3];   //输出 现在和过去两次的输出
    float alpha[3];    //二阶滤波器系数

} LowPassFilter2pInfo;

/* Extern Functions Prototypes ---------------------------------------------*/

/**
  * @brief 根据函数中指定的参数初始化一阶低通滤波器.
  */
extern void low_pass_filter1p_init(LowPassFilter1pInfo *lpf, float alpha);
/**
  * @brief 根据函数中指定的参数更新（计算）一阶低通滤波器
  */
extern float low_pass_filter1p_update(LowPassFilter1pInfo *lpf, float input);
/**
  * @brief 根据函数中指定的参数初始化二阶低通滤波器
  */
extern void low_pass_filter2p_init(LowPassFilter2pInfo *lpf, float alpha[3]);
/**
  * @brief 根据函数中指定的参数更新（计算）二阶低通滤波器
  */
extern float low_pass_filter2p_update(LowPassFilter2pInfo *lpf, float input);

extern float sign(float input);
#ifdef __cplusplus
}
#endif

#endif //LOWPASS_FILTER_H
