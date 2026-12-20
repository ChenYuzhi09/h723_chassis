/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : pid.c
  * @brief          : pid functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROLLER_PID_H
#define CONTROLLER_PID_H

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "lpf.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief macro definition of the number of pid parameters
*/
#ifndef PID_PARAMETER_NUM
#define PID_PARAMETER_NUM 7
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef enum that contains the Error status for the pid controller.
 */
typedef enum
{
    PID_ERROR_NONE  = 0x00U, /*!< No error */
    PID_FAILED_INIT = 0x01U, /*!< Initialization failed */
    PID_CALC_NANINF = 0x02U, /*!< Not-a-number (NaN) or infinity is generated */
    PID_STATUS_NUM,
} PidStatus;

/**
 * @brief typedef enum that contains the type for the pid controller.
 */
typedef enum
{
    PID_TYPE_NONE = 0x00U, /*!< No Type */
    PID_POSITION  = 0x01U, /*!< position pid */
    PID_VELOCITY  = 0x02U, /*!< velocity pid */
    PID_TYPE_NUM,
} PidType;

/**
 * @brief typedef structure that contains the information for the pid Error handler.
 */
typedef struct
{
    uint16_t  error_count; /*!< Error status judgment count */
    PidStatus status;      /*!< Error Status */
} PidErrorHandler;

/**
 * @brief typedef structure that contains the parameters for the pid controller.
 */
typedef struct
{
    float kp; /* 比例系数；输出单位/误差单位，由所用控制环决定。 */
    float ki; /* 每次调用的积分系数；内部累加误差，不额外乘 dt。 */
    float kd; /* 每次调用的差分系数；内部取相邻误差差，不额外除 dt。 */
    float alpha; /* 微分项一阶低通系数；仅在 0 < alpha < 1 时启用。 */
    float deadband; /* 误差死区：位置式清零输出/历史，增量式保持输出。 */
    float limit_integral; /* 位置式误差累加值的绝对上限；积分力矩/速度上限还须乘 Ki。 */
    float limit_output; /* 本 PID 输出的绝对上限；前馈求和后的总限幅由应用层处理。 */
    bool anti_windup; /* 默认关闭；只识别本 PID 的输出饱和，不识别外部前馈或编码器限位。 */
} PidParameter;

/**
 * @brief typedef structure that contains the information for the pid controller.
 */
typedef struct Pid
{
    PidType type; //PID类型 位置式or增量式 通常使用位置式

    float target;  //目标值
    float measure; //实际值

    float err[3]; /* 误差 = 目标 - 反馈；[0] 本拍，[1] 上拍，[2] 上上拍。 */
    float integral; /* 位置式累计误差，未乘 Ki；Ki 为 0 时清零。 */
    float pout; /* 比例项；位置式为 Kp × 当前误差。 */
    float iout; /* 积分项；位置式为 Ki × 累计误差。 */
    float dout; /* 微分项；位置式为 Kd × 相邻误差差，可经过低通。 */
    float output; /* 本 PID 限幅后的输出；位置式为 P/I/D 求和，增量式为累加结果。 */

    LowPassFilter1pInfo dout_lpf; //微分输出的一阶滤波器

    PidParameter    param;         //PID参数结构体
    PidErrorHandler error_handler; //PID错误处理结构体

    /**
     * @brief 初始化PID参数的函数指针，将PID参数装载至PID参数结构体中。
     * @param pid: 指向_pid_TypeDef结构的指针，包含PID控制器的信息。
     * @param param: 指向PID参数的浮点型指针，包含PID参数。
     * @retval PID错误状态 返回PID是否初始化成功。
     */
    PidStatus (*pid_param_init)(struct Pid *pid, float *param);

    /**
     * @brief 清除pid计算函数的简短指针。
     * @param pid:指向_pid_TypeDef结构的指针，包含PID控制器的信息。
     * @retval 无.
     */
    void (*pid_calc_clear)(struct Pid *pid);

} PidInfo;

/* 固定周期离散 PID：积分累加误差，微分使用相邻误差差值；增益与调用周期有关。
 * anti_windup 仅作用于位置式，旧七参数数组初始化时默认关闭。
 * 数值异常当周期返回零并记录状态，不代表电机失能。
 */
/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief Initializes the pid Controller.
 */
extern void pid_init(PidInfo *pid, PidType type, float para[PID_PARAMETER_NUM]);
/**
 * @brief 使用具名参数初始化 PID，清除积分、历史误差、输出及滤波状态。
 * @param pid 控制器；为 NULL 时不执行操作。
 * @param type PID_POSITION 或 PID_VELOCITY。
 * @param param 只读启动参数；成功时复制到 pid->param，不保留指针。
 * @note param 为 NULL、类型无效或参数非法时，error_handler.status 为 PID_FAILED_INIT；
 *       成功时为 PID_ERROR_NONE。失败时保留原参数及错误计数，计算状态仍被清除。
 *       初始化应在开始计算前进行，不与同一控制器的计算或调参并发执行。
 *       运行时仍可修改 pid->param 调参，重新初始化会重新装载启动配置。
 */
extern void pid_init_with_param(PidInfo *pid, PidType type, const PidParameter *param);
/**
  * @brief  Caculate the pid Controller
  */
extern float pid_calculate(PidInfo *pid, float target, float measure);
/**
  * @brief  Clear the integral, history errors and output
  */
extern void pid_clear(PidInfo *pid);

#ifdef __cplusplus
}
#endif

#endif //CONTROLLER_PID_H
