/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Motor.h
  * @brief          : The header file of Motor.h 
  * @author         : GrassFan Wang
  * @date           : 2025/01/2
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DEVICE_MOTOR_H
#define DEVICE_MOTOR_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"

/* 电机轴转数 / 原装减速器输出轴转数；额外的轮端传动比由应用单独处理。 */
#define M3508_GEAR_RATIO  19.2032086f /* 3591 / 187 */
#define M2006_GEAR_RATIO  36.0f
#define GM6020_GEAR_RATIO 1.0f
/* M2006 位置控制使用相邻 CAN 反馈解绕，转子上限 6000 RPM 时半圈为 5 ms。 */
#define M2006_POSITION_FEEDBACK_TIMEOUT_MS 5U

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief typedef enum that contains the type of DJI Motor Device.
 */
typedef enum
{
    DJI_GM6020,
    DJI_M3508,
    DJI_M2006,
    DJI_MOTOR_TYPE_NUM,
} DjiMotorType;

/**
 * @brief  typedef enum that control mode the type of dm_motor.
 */
typedef enum
{
    MIT,
    POSITION_VELOCITY,
    VELOCITY,
} DmMotorControlModeType;

/**
 * @brief  typedef enum that CMD of dm_motor .
 */
typedef enum
{
    MOTOR_ENABLE,
    MOTOR_DISABLE,
    MOTOR_SAVE_ZERO_POSITION,
    DM_MOTOR_CMD_TYPE_NUM,
} DmMotorCmdType;

/**
 * @brief typedef structure that contains the information for the motor FDCAN transmit and recieved .
 */
typedef struct
{
    uint32_t tx_identifier; /*!< Specifies FDCAN transmit identifier */
    uint32_t rx_identifier; /*!< Specifies FDCAN recieved identifier */

} MotorCanFrameInfo;

/**
 * @brief typedef structure that contains the data for the Motor Device.
 */
typedef struct
{
    bool     initlized; /* 反馈初始化标志；判断在线还需检查 last_update_ms。 */
    int16_t  current;        /*!< 电调反馈的原始电流计数。 */
    int16_t  velocity;       /*!< 减速器前的电机转子转速，RPM。 */
    int16_t  encoder;        /*!< 电机单圈编码器原始计数，每圈 8192 计数。 */
    int16_t  last_encoder;   /*!< 上一帧编码器计数，用于计算跨圈的最短增量。 */
    float    angle;          /*!< 按减速比换算的输出轴角度，°。 */
    uint8_t  temperature;   /*!< 电机温度，°C。 */
    uint32_t last_update_ms; /*!< 最近一次收到反馈的时刻（HAL_GetTick），判断离线用 */
    uint32_t feedback_gap_count; /*!< M2006 相邻有效反馈间隔达到 5 ms 的累计次数，自然回绕 */
} DjiMotorData;

/**
 * @brief typedef structure that contains the param range for the dm_motor .
 */
typedef struct
{
    float p_max; /* 协议位置量程正端，rad；不是机械限位，须与驱动器配置一致。 */
    float v_max; /* 协议速度量程正端，rad/s，须与驱动器配置一致。 */
    float t_max; /* 协议力矩量程正端，N·m；应用层另行限制输出。 */
} DmMotorParamRange;

/**
 * @brief 达妙电机原始反馈及换算值。
 */
typedef struct
{
    bool     initlized; /* 反馈初始化标志；判断在线还需检查 last_update_ms。 */
    uint8_t  state; /* 达妙驱动器状态/故障码，收到反馈不代表电机已使能。 */
    uint16_t p_int;             /*!< 位置字段的 16 位原始计数。 */
    uint16_t v_int;             /*!< 速度字段的 12 位原始计数。 */
    uint16_t t_int;             /*!< 力矩字段的 12 位原始计数。 */
    float    position;          /*!< 解码后的电机位置，rad。 */
    float    velocity;          /*!< 解码后的电机角速度，rad/s。 */
    float    torque;            /*!< 解码后的电机力矩，N·m。 */
    float    temperature_mos;   /*!< 功率管温度，°C。 */
    float    temperature_rotor; /*!< 电机转子温度，°C。 */
    float    angle;
    uint32_t last_update_ms; /*!< 最近一次收到反馈的时刻（HAL_GetTick），判断离线用 */
} DmMotorData;

/**
 * @brief typedef structure that contains the information for the Damiao Motor Device.
 */
typedef struct
{
    DjiMotorType      type;        /*!< Type of Motor */
    MotorCanFrameInfo fdcan_frame; /*!< information for the CAN Transfer */
    DjiMotorData      data;        /*!< information for the Motor Device */
} DjiMotorInfo;

/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
    DmMotorControlModeType control_mode;
    MotorCanFrameInfo      fdcan_frame;
    DmMotorParamRange      param_range;
    DmMotorData            data;

} DmMotorInfo;

/**
 * @brief typedef structure that contains the control information for the DM Motor Device .
 */
typedef struct
{
    float position; /* MIT 目标位置，rad，与反馈位置使用同一零点。 */
    float velocity; /* MIT 目标角速度，rad/s。 */
    float kp;       /* MIT 位置增益，N·m/rad。 */
    float kd;       /* MIT 速度阻尼，N·m/(rad/s)。 */
    float torque;   /* MIT 前馈力矩，N·m。 */
    float angle;    /* 模板保留字段，实际 MIT 发送使用 position。 */
} DmMotorControlInfo;

/* Externs ------------------------------------------------------------------*/
extern DjiMotorInfo chassis_motor[4];
/* extern DjiMotorInfo dji_yaw_motor;  原模板 GM6020 Yaw，未使用。 */

extern DmMotorInfo dm_yaw_motor;

extern DmMotorControlInfo dm_motor_contorl_info[4];

extern void dji_motor_info_update(uint32_t *identifier, uint8_t *rx_buf, DjiMotorInfo *dji_motor);

extern void dm_motor_info_update(uint32_t *identifier, uint8_t *rx_buf, DmMotorInfo *dm_motor);

/**
 * @brief 超过这么久没收到反馈就算离线
 */
#define MOTOR_TIMEOUT_MS 100U
extern bool              dji_motor_is_online(const DjiMotorInfo *dji_motor);
extern bool              dm_motor_is_online(const DmMotorInfo *dm_motor);
extern HAL_StatusTypeDef dm_motor_command(FdcanTxFrame *fdcan_tx_frame, DmMotorInfo *dm_motor, uint8_t cmd);

extern void dm_motor_can_tx_message(FdcanTxFrame *fdcan_tx_frame, DmMotorInfo *dm_motor,
                                    float postion, float velocity, float kp, float kd, float torque);

#ifdef __cplusplus
}
#endif

#endif //DEVICE_MOTOR_H
