#ifndef YAW_CONTROL_H
#define YAW_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "pid.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define YAW_INPUT_TIMEOUT_MS 50U

/* 云台 IMU 坐标：角度为 deg，角速度为 rad/s。 */
typedef struct
{
    float target_deg;       /* 上板给出的期望航向角，deg。 */
    float target_rate_rad_s; /* 上板轨迹给出的目标角速度，rad/s。 */
    float target_accel_rad_s2; /* 上板轨迹给出的目标角加速度，rad/s²。 */
    float angle_deg;        /* 上板 IMU 的实测航向角，deg。 */
    float gyro_rad_s;       /* 上板 IMU 的航向角速度，rad/s。 */
    float joint_rate_rad_s; /* 下板电机反馈的关节相对角速度，rad/s。 */
    bool enabled;           /* 上板在板间帧中请求使能 Yaw。 */
    bool vision;            /* 上板选择视觉目标来源。 */
    bool received;          /* 曾接受有效的板间 Yaw 报文。 */
    bool imu_stale; /* 上板 IMU 停更提示，与 CAN 报文在线状态分开。 */
    bool relock_hold;       /* 上板正在保持重锁时抓取的航向角。 */
    uint8_t relock_ack;     /* 上板回传的重锁序号，0 为无请求。 */
    uint32_t last_update_ms; /* 下板接受该帧的本地时间戳，ms。 */
} YawInput;

/* 2026-12-14 检查板间 Yaw 输入是否在接收时限内。 */
static inline bool yaw_input_is_online(const YawInput *input, uint32_t now_ms)
{
    return input->received && (uint32_t) (now_ms - input->last_update_ms) < YAW_INPUT_TIMEOUT_MS;
}

typedef struct
{
    bool online;                /* 本次快照未超时。 */
    bool enabled;               /* 上板请求使能且输入在线。 */
    bool feedforward_available; /* 上板允许轨迹参考参与控制。 */
} YawInputState;

/* 2026-12-14 统一 Yaw（偏航）轨迹参考许可，收帧配对和控制计算共用。 */
static inline bool yaw_input_allows_reference(const YawInput *input)
{
    return input->enabled && !input->relock_hold && !input->imu_stale;
}

/* 2026-12-14 为同一 Yaw（偏航）输入快照计算在线、使能和前馈状态。 */
static inline YawInputState yaw_input_state_select(const YawInput *input, uint32_t now_ms)
{
    const bool online = yaw_input_is_online(input, now_ms);
    return (YawInputState) {
        .online                = online,
        .enabled               = online && input->enabled,
        .feedforward_available = yaw_input_allows_reference(input),
    };
}

typedef struct
{
    PidInfo angle; /* 角度误差 deg 生成目标速度 rad/s。 */
    PidInfo rate;  /* 速度误差 rad/s 生成反馈力矩 N·m。 */
} YawPidLoops;

/* 二阶陷波器（双线性变换，10.5 Hz 机械模态抑制）；enabled 可在运行时关闭做对比测试。 */
typedef struct
{
    bool enabled;             /* 0 时直通并清空滤波历史。 */
    float b0;                 /* 分子系数 0。 */
    float b1;                 /* 分子系数 1。 */
    float b2;                 /* 分子系数 2。 */
    float a1;                 /* 分母系数 1（已归一化）。 */
    float a2;                 /* 分母系数 2（已归一化）。 */
    float x1;                 /* 上拍输入。 */
    float x2;                 /* 上上拍输入。 */
    float y1;                 /* 上拍输出。 */
    float y2;                 /* 上上拍输出。 */
} YawRateNotch;

typedef struct
{
    struct
    {
        float angle_deg;  /* 本周期闭环目标角，deg。 */
        float rate_rad_s; /* 速度环目标，rad/s。关闭时为 0。 */
        float reference_rate_rad_s; /* 上板轨迹速度前馈，rad/s。 */
        float correction_rate_rad_s; /* 角度环追差速度，rad/s。 */
        float error_deg; /* 目标减反馈后的最短航向角差，deg。 */
    } target;
    struct
    {
        float angle_deg;  /* 上板 IMU 实测航向，deg。 */
        float rate_rad_s; /* 上板 IMU 实测角速度，rad/s。 */
    } measure;
    YawPidLoops manual; /* 手动双环。 */
    YawPidLoops vision; /* 视觉双环。 */
    YawRateNotch rate_notch; /* 速度环 PID 输出后的 10.5 Hz 陷波。 */
    struct
    {
        float vision_rate_gain; /* 视觉角速度前馈增益，0 关闭，1 按原值叠加。 */
        float inertia_kg_m2; /* 手动与视觉共用的等效惯量，kg·m²。 */
        float breakaway_pos_nm; /* 正向库仑/起步摩擦补偿幅值，N·m，默认 +0.173。 */
        float breakaway_neg_nm; /* 反向库仑/起步摩擦补偿幅值，N·m（带符号），默认 -0.134。 */
        float breakaway_full_rate_rad_s; /* 摩擦补偿满额请求的目标角速度阈值 rad/s，默认 0.075（零速淡出带宽）。 */
        float gyro_damp_gain; /* 视觉陀螺速度阻尼增益（速度目标 rad/s 每 rad/s 陀螺），默认 0.15；不对误差求导。 */
    } feedforward;
    struct
    {
        float torque_nm; /* 安装方向换算前的总力矩，N·m。 */
        float pid_nm; /* 双环反馈力矩，N·m。 */
        float accel_ff_nm; /* 惯量前馈力矩，N·m。 */
        float breakaway_nm; /* 起步补偿力矩，N·m。 */
    } output;
    struct
    {
        bool input_online; /* 板间 Yaw 帧已收到且未超时。 */
        bool vision; /* 当前使用视觉双环。 */
        bool active; /* 当前闭环已使能。 */
    } status;
} YawControl;

typedef struct
{
    bool motor_seen; /* 曾观察到电机就绪，用于识别断线后重连。 */
    bool pending; /* 需要重新锁定航向，握手完成前不恢复常规输出。 */
    bool requested; /* 本轮重锁请求序号已生成，等待上板应答。 */
    uint8_t sequence; /* 当前重锁请求序号，0 保留为无请求。 */
    uint32_t last_request_ms; /* 上次发送重锁请求的本地时刻，ms，用于重发。 */
} YawRelock;

extern YawControl yaw_control;
void  yaw_control_init(void);
/* 控制任务每 1 ms 调用。返回安装方向换算前的力矩，N·m。 */
float yaw_control_update(const YawInput *input, bool enabled, YawInputState state);
/* 返回本拍待发送的重锁序号，0 表示无需发送。 */
uint8_t yaw_relock_state_update(YawRelock *relock, const YawInput *input, bool motor_ready,
                                bool remote_active, bool input_online, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
