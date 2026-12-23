#include "config.h"
#include "chassis.h"
#include "ins_task.h"
#include "yaw_control.h"

/* Yaw：角度环输出 rad/s，速度环输出 N·m。
 * yaw_control.manual.angle.param
 * yaw_control.manual.rate.param
 * yaw_control.vision.angle.param
 * yaw_control.vision.rate.param
 */
const YawPidDefaults yaw_pid_defaults = {
    .manual = {
        /* 2026-12-19 第 1 轮辨识（10.5 Hz notch + 角度环 kp 0.16）通过超调与高频衰减验收；
         * 第 2 轮：保持 notch 与角度环 kp=0.16，速度环 kp 0.90 -> 1.05 提升阻尼与带宽。 */
        .angle = { .kp = 0.16f, .ki = 0.001f, .limit_integral = 500.0f, .limit_output = 100.0f },
        .rate  = { .kp = 1.05f, .ki = 0.0f, .limit_integral = 1000.0f, .limit_output = 2.0f },
    },
    .vision = {
        .angle = { .kp = 0.40f, .kd = 0.0f, .limit_output = 100.0f },
        /* 2026-12-18 视觉换向速度跟随试调：先提高内环比例增益，外环和力矩限幅保持。 */
        /* 2026-12-23 按同步规格保持速度环 Ki=0，动态滞后由主机速度前馈补偿。 */
        .rate = { .kp = 1.40f, .ki = 0.0f, .limit_integral = 4.0f, .limit_output = 3.0f },

    },
};

/* CAN1 云台车头跟随，输出单位为 rad/s。
 * chassis_heading_param.kp
 * chassis_heading_param.ki
 * chassis_heading_param.kd
 * chassis_heading_param.limit_integral
 * chassis_heading_param.limit_output
 */
const PidParameter chassis_heading_defaults = {
    .kp             = 5.0f,
    .ki             = 0.1f,
    .limit_integral = 0.6f, /* 角差积分上限，单位 rad·s。 */
    .limit_output   = 3.0f,
    .kd             = 0.15f,
};

/* 四个底盘轮共用速度环默认参数，运行时各轮独立。顺序为左后、左前、右前、右后。
 * chassis.wheel_pid[0].param
 * chassis.wheel_pid[1].param
 * chassis.wheel_pid[2].param
 * chassis.wheel_pid[3].param
 */
const PidParameter chassis_wheel_pid_defaults = {
    .kp             = 13.0f,
    .ki             = 0.1f,
    .limit_integral = 4000.0f,
    .limit_output   = 8000.0f,
};

/* IMU 温控。积分增益按 5 ms 更新周期设置。
 * imu_temp_pid.param
 */
const PidParameter imu_temp_pid_defaults = {
    .kp             = 300.0f,
    .ki             = 0.02f,
    .kd             = 0.5f,
    .limit_integral = 10000.0f, /* 最大积分项 200 PWM 计数。 */
    .limit_output   = 2000.0f,
};
