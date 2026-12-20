/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : ramp.c
  * @brief          : ramp functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "ramp.h"
#include <stdlib.h>
#include <string.h>

/* Private define ------------------------------------------------------------*/
/**
  * @brief Calculate the floating-point ramp filter.
  * @param input: the filter input variables
  * @param target: the input variables target value
  * @param ramp: the ramp slope
  * @retval the filter output
  */
float f_ramp_calc(float input, float target, float ramp)
{
    float error  = target - input;
    float output = input;

    if (error > 0)
    {
        if (error > ramp)
        {
            output += ramp;
        }
        else
        {
            output += error;
        }
    }
    else
    {
        if (error < -ramp)
        {
            output += -ramp;
        }
        else
        {
            output += error;
        }
    }

    return output;
}
//------------------------------------------------------------------------------

/**
  * @brief Initializes the moving average filter according to the specified parameters in the
  *         MovingAverageInfo.
  * @param ma: pointer to an MovingAverageInfo structure that
  *         contains the information  for the moving average filter.
  * @param length: the length of filter buff
  * @retval none
  */
void moving_average_init(MovingAverageInfo *ma, uint16_t length)
{
    ma->length = length;

    ma->filter_buff = malloc(sizeof(float) * ma->length);
    if (ma->filter_buff == NULL || ma->length == 0)
    {
        return;
    }
    memset(ma->filter_buff, 0, sizeof(float) * ma->length);

    ma->input  = 0;
    ma->output = 0;

    ma->init = true;
}
//------------------------------------------------------------------------------

/**
  * @brief Calculate the floating-point moving average filter.
  * @param ma: pointer to an MovingAverageInfo structure that
  *         contains the information  for the moving average filter.
  * @param input: the input variable
  * @retval the filter output
  */
float moving_average_update(MovingAverageInfo *ma, float input)
{
    if (ma->init != true)
    {
        return 0;
    }

    /* 整体后移一格，最新值放 [0]。要从后往前挪，以前从前往后挪会把 [0] 复制到整个数组 */
    for (uint16_t i = ma->length - 1U; i > 0U; i--)
    {
        ma->filter_buff[i] = ma->filter_buff[i - 1U];
    }
    ma->filter_buff[0] = input;

    /* 求全部 length 个数的平均（以前漏了最后一个） */
    ma->sum = 0;
    for (uint16_t i = 0; i < ma->length; i++)
    {
        ma->sum += ma->filter_buff[i];
    }

    ma->output = ma->sum / ma->length;

    return ma->output;
}
//------------------------------------------------------------------------------
