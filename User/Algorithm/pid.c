/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : pid.c
  * @brief          : pid functions 
  * @author         : GrassFan Wang
  * @date           : 2024/12/29
  * @version        : v1.1
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "pid.h"
#include "clamp.h"
#include <math.h>
#include <string.h>
/* Includes ------------------------------------------------------------------*/

/**
 * @brief 初始化PID参数.
 * @param pid: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @param param: 只读参数结构体；检查通过后复制到控制器.
 * @retval PID错误状态.
 */
static PidStatus pid_param_init_with_param(PidInfo *pid, const PidParameter *param)
{
    //判断PID类型和参数是否为空 若为空 返回PID_FAILED_INIT（初始化失败）
    if ((pid->type != PID_POSITION && pid->type != PID_VELOCITY) || param == NULL)
    {
        return PID_FAILED_INIT;
    }

    if (!isfinite(param->kp) || !isfinite(param->ki) || !isfinite(param->kd)
        || !isfinite(param->alpha) || !isfinite(param->deadband)
        || !isfinite(param->limit_integral) || !isfinite(param->limit_output))
    {
        return PID_FAILED_INIT;
    }
    if (param->alpha < 0.0f || param->alpha > 1.0f || param->deadband < 0.0f
        || param->limit_integral < 0.0f || param->limit_output < 0.0f)
    {
        return PID_FAILED_INIT;
    }
    //初始化PID参数
    pid->param = *param;
    if (pid->param.alpha > 0.f && pid->param.alpha < 1.f)
    {
        low_pass_filter1p_init(&pid->dout_lpf, pid->param.alpha);
    }

    //清除PID错误计数
    pid->error_handler.error_count = 0;

    //返回PID_ERROR_NONE（无错误状态）
    return PID_ERROR_NONE;
}
//------------------------------------------------------------------------------

/* 保留数组参数回调，适配到统一的具名参数装载逻辑。 */
static PidStatus pid_param_init(PidInfo *pid, float param[PID_PARAMETER_NUM])
{
    if (param == NULL)
    {
        return PID_FAILED_INIT;
    }
    for (uint8_t i = 0; i < PID_PARAMETER_NUM; i++)
    {
        if (!isfinite(param[i]))
        {
            return PID_FAILED_INIT;
        }
    }
    const PidParameter named_param = {
        .kp             = param[0],
        .ki             = param[1],
        .kd             = param[2],
        .alpha          = param[3],
        .deadband       = param[4],
        .limit_integral = param[5],
        .limit_output   = param[6],
    };
    return pid_param_init_with_param(pid, &named_param);
}

/**
 * @brief 清除PID计算值，将所有输出赋0.
 * @param pid: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @retval 无.
 */
static void pid_calc_clear(PidInfo *pid)
{
    //将所有输出赋0
    memset(pid->err, 0, sizeof(pid->err));
    pid->integral = 0;

    pid->pout   = 0;
    pid->iout   = 0;
    pid->dout   = 0;
    pid->output = 0;
    memset(&pid->dout_lpf, 0, sizeof(pid->dout_lpf));
}
//------------------------------------------------------------------------------

/**
 * @brief 初始化PID控制器.
 * @param pid: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @param type: PID控制器类型.
 * @param param:指向PID参数的浮点数指针，包含PID参数信息.
 * @retval PID错误状态.
 */
void pid_init(PidInfo *pid, PidType type, float param[PID_PARAMETER_NUM])
{
    if (pid == NULL)
    {
        return;
    }
    pid->type = type;

    pid->pid_calc_clear = pid_calc_clear;
    pid->pid_param_init = pid_param_init;

    pid->pid_calc_clear(pid);
    pid->error_handler.status = pid->pid_param_init(pid, param);
}
//------------------------------------------------------------------------------

void pid_init_with_param(PidInfo *pid, PidType type, const PidParameter *param)
{
    if (pid == NULL)
    {
        return;
    }
    pid->type = type;

    pid->pid_calc_clear = pid_calc_clear;
    pid->pid_param_init = pid_param_init;

    pid->pid_calc_clear(pid);
    pid->error_handler.status = pid_param_init_with_param(pid, param);
}

/**
  * @brief  清掉积分、历史误差和输出，由应用按需调用
  */
void pid_clear(PidInfo *pid)
{
    if (pid != NULL)
    {
        pid_calc_clear(pid);
    }
}
//------------------------------------------------------------------------------

/**
  * @brief  PID控制器计算函数
  * @param  *pid pointer to a PID_TypeDef_t structure that contains
  *              the configuration information for the specified pid. 
  * @param  target  Target for the pid controller
  * @param  measure Measure for the pid controller
  * @retval the pid Output
  */
static float pid_bad_input(PidInfo *pid)
{
    if (pid->error_handler.error_count != UINT16_MAX)
    {
        pid->error_handler.error_count++;
    }
    pid_calc_clear(pid);
    pid->error_handler.status = PID_CALC_NANINF;
    return 0.0f;
}

float pid_calculate(PidInfo *pid, float target, float measure)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    if (pid->error_handler.status == PID_FAILED_INIT)
    {
        pid_calc_clear(pid);
        return 0.0f;
    }
    /* 检查目标、实测值和两者相减后的误差是否为有限数。 */
    if (!isfinite(target) || !isfinite(measure) || !isfinite(target - measure))
    {
        return pid_bad_input(pid);
    }
    pid->error_handler.status = PID_ERROR_NONE;
    pid->target               = target;
    pid->measure              = measure;
    pid->err[2]               = pid->err[1];
    pid->err[1]               = pid->err[0];
    pid->err[0]               = target - measure;
    if (fabsf(pid->err[0]) < pid->param.deadband)
    {
        /* 位置式死区内明确输出零；增量式在死区内保持已经建立的驱动力。 */
        if (pid->type == PID_POSITION)
        {
            pid_calc_clear(pid);
        }
        return pid->output;
    }
    const float previous_integral = pid->integral;
    if (pid->type == PID_POSITION)
    {
        pid->integral = pid->param.ki != 0.0f ? pid->integral + pid->err[0] : 0.0f;
        if (!isfinite(pid->integral))
        {
            return pid_bad_input(pid);
        }
        pid->integral = clamp_float(pid->integral, -pid->param.limit_integral, pid->param.limit_integral);
        pid->pout = pid->param.kp * pid->err[0];
        pid->iout = pid->param.ki * pid->integral;
        pid->dout = pid->param.kd * (pid->err[0] - pid->err[1]);
    }
    else if (pid->type == PID_VELOCITY)
    {
        pid->pout = pid->param.kp * (pid->err[0] - pid->err[1]);
        pid->iout = pid->param.ki * pid->err[0];
        pid->dout = pid->param.kd * (pid->err[0] - 2.0f * pid->err[1] + pid->err[2]);
    }
    else
    {
        pid_calc_clear(pid);
        return 0.0f;
    }
    if (!isfinite(pid->pout) || !isfinite(pid->iout) || !isfinite(pid->dout))
    {
        return pid_bad_input(pid);
    }
    if (pid->param.alpha > 0.0f && pid->param.alpha < 1.0f)
    {
        pid->dout_lpf.alpha = pid->param.alpha;
        pid->dout           = low_pass_filter1p_update(&pid->dout_lpf, pid->dout);
    }
    float increment = pid->pout + pid->iout + pid->dout;
    pid->output     = pid->type == PID_POSITION ? increment : pid->output + increment;
    /* 先判断有限值再限幅，避免 Inf 被限幅掩盖。 */
    if (!isfinite(pid->output))
    {
        return pid_bad_input(pid);
    }
    /* 2026-11-27 可选条件积分：允许退出饱和方向的积分继续变化。 */
    const float integral_change = pid->param.ki * (pid->integral - previous_integral);
    if (pid->type == PID_POSITION && pid->param.anti_windup &&
        ((pid->output > pid->param.limit_output && integral_change > 0.0f) ||
         (pid->output < -pid->param.limit_output && integral_change < 0.0f)))
    {
        pid->integral = previous_integral;
        pid->iout = pid->param.ki * pid->integral;
        pid->output = pid->pout + pid->iout + pid->dout;
        if (!isfinite(pid->output))
            return pid_bad_input(pid);
    }
    pid->output = clamp_float(pid->output, -pid->param.limit_output, pid->param.limit_output);
    return pid->output;
}
