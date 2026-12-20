/**
  ******************************************************************************
  * @file           : chassis.c
  * @brief          : Four-wheel omni chassis control
  * @author         : JiangShan
  * @date           : 2026/11/5
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "chassis.h"
#include "config.h"
#include "remote_control.h"
#include "pid.h"
#include "motor.h"
#include "ins_task.h"
#include "bsp_tick.h"
#include "clamp.h"
#include "stm32h7xx.h"
#include <string.h>
#include <math.h>

/* 四轮全向：轮心位于正方形四角，驱动方向沿外接圆切线。
 * 以下尺寸为初始示例，运行前按实车修改。CAN3 ID 0x201～0x204 依次为左后、左前、右前、右后。 */
#define CHASSIS_WHEEL_RADIUS_M 0.0675f /* 实车轮径 135 mm。 */
#define CHASSIS_MOTOR_RPM_PER_WHEEL_M_S (60.0f * M3508_GEAR_RATIO / (2.0f * PI * CHASSIS_WHEEL_RADIUS_M))
#define CHASSIS_MAX_SPEED_M_S  2.5f /* 左杆单轴满行程的平移目标，m/s。 */
#define CHASSIS_MAX_MOTOR_RPM  6000.0f
/* 用户提供中心到轮心 30 cm；角速度为初始调试值。 */
#define CHASSIS_CENTER_TO_WHEEL_M  0.30f
#define CHASSIS_SPIN_RATE_RAD_S    3.0f
#define CHASSIS_GIMBAL_YAW_FEEDBACK_TIMEOUT_MS 50U
#define CHASSIS_HEADING_DT_S      0.001f /* control_task 每 1 ms 更新一次。 */
/* 停稳阈值和回位限速均为电机轴转速，回位增益以减速器输出轴角度为输入。 */
#define CHASSIS_PARK_STOP_RPM     20.0f
#define CHASSIS_PARK_LIMIT_RPM    150.0f
#define CHASSIS_PARK_KP_RPM_DEG   10.0f
/* IMU Z 轴正方向应对应车体俯视逆时针；倒装须经实测改为 -1。 */
#define CHASSIS_IMU_YAW_DIRECTION 1.0f

/* +1 表示电机正转驱动车轮沿逆时针切线运动，反装改为 -1。
 * 方向只作用于目标，反馈保持电机原始 RPM，避免重复取反。 */
static const float motor_direction[WHEEL_COUNT] = {
    [WHEEL_LEFT_REAR] = 1.0f,
    [WHEEL_LEFT_FRONT] = 1.0f,
    [WHEEL_RIGHT_FRONT] = 1.0f,
    [WHEEL_RIGHT_REAR] = 1.0f,
};

static void chassis_state_init(ChassisInfo *chassis);
static void chassis_wheel_measure_update(ChassisInfo *chassis);
static ChassisMode chassis_mode_select(VehicleMode vehicle_mode);
static void chassis_measure_update(ChassisInfo *state);
static void chassis_mode_update(ChassisInfo *state, bool remote_online);
static void chassis_target_update(ChassisInfo *state, const RemoteInfo *remote);
static void chassis_imu_measure_update(ChassisInfo *chassis);
static void chassis_gimbal_yaw_measure_update(ChassisInfo *state);
static void chassis_motion_target_update(ChassisInfo *state, const RemoteInfo *remote);
static void chassis_follow_update(ChassisInfo *state);
static float chassis_heading_correction(ChassisInfo *state, float error_rad, float yaw_rate_rad_s);
static void chassis_parking_mode_update(ChassisInfo *state, bool active);
static void chassis_wheel_target_update(ChassisInfo *state);
static void chassis_wheel_output_update(ChassisInfo *chassis);

ChassisInfo                   chassis;
volatile PidParameter    chassis_heading_param;
volatile ChassisCalibration chassis_calibration = {
    .gimbal_yaw_zero_rad = 0.14813f,
    .gimbal_yaw_direction = 1.0f,
    .translation_offset_deg = 270,
};

void chassis_init(void)
{
    chassis_heading_param = chassis_heading_defaults;
    chassis_state_init(&chassis);
}

/* 2026-12-06 依次选择底盘行为、更新反馈、生成目标并计算轮速环输出。 */
VehicleMode chassis_update(const RemoteInfo *remote)
{
    const bool remote_online = remote_is_online(remote);
    const VehicleMode vehicle_mode = vehicle_mode_select(remote_get_switch(remote, 0U),
                                                        remote_get_switch(remote, 1U)).vehicle_mode;
    chassis.status.mode = chassis_mode_select(vehicle_mode);
    chassis_measure_update(&chassis);
    chassis_mode_update(&chassis, remote_online);

    chassis_target_update(&chassis, remote);
    chassis_wheel_output_update(&chassis);
    return remote_online ? vehicle_mode : VEHICLE_OFF;
}

static void chassis_state_init(ChassisInfo *chassis)
{
    memset(chassis, 0, sizeof(*chassis));
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        pid_init_with_param(&chassis->wheel_pid[i], PID_POSITION, &chassis_wheel_pid_defaults);
    }
    chassis->measure.speed_m_s = NAN;
}

/* 2026-12-04 用对角轮的转速差抵消旋转分量，估算车体平移速度大小。 */
static float chassis_estimate_speed_m_s(const ChassisInfo *state)
{
    float rpm[WHEEL_COUNT];
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        if (!state->measure.motor_online[i])
        {
            return NAN;
        }
        rpm[i] = state->measure.motor_rpm[i] * motor_direction[i];
    }

    const float diagonal_a_rpm = rpm[WHEEL_RIGHT_REAR] - rpm[WHEEL_LEFT_FRONT];
    const float diagonal_b_rpm = rpm[WHEEL_RIGHT_FRONT] - rpm[WHEEL_LEFT_REAR];
    /* 两组对角轮转速差分别对应两条正交轴上两倍的平移速度。 */
    return sqrtf(diagonal_a_rpm * diagonal_a_rpm + diagonal_b_rpm * diagonal_b_rpm) *
           (0.5f / CHASSIS_MOTOR_RPM_PER_WHEEL_M_S);
}

static void chassis_wheel_measure_update(ChassisInfo *chassis)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        chassis->measure.motor_rpm[i] = chassis_motor[i].data.velocity;
        chassis->measure.wheel_angle_deg[i] = chassis_motor[i].data.angle;
        chassis->measure.motor_online[i] = dji_motor_is_online(&chassis_motor[i]);
    }
    __set_PRIMASK(key);
    chassis->measure.speed_m_s = chassis_estimate_speed_m_s(chassis);
}

/* 2026-12-04 从整车档选出四轮执行的运动模式。 */
static ChassisMode chassis_mode_select(VehicleMode vehicle_mode)
{
    switch (vehicle_mode)
    {
    case VEHICLE_FOLLOW_EXTENDED:
    case VEHICLE_FOLLOW_FOLDED:
        return CHASSIS_MODE_FOLLOW;
    case VEHICLE_SPIN_EXTENDED:
    case VEHICLE_SPIN_FOLDED:
        return CHASSIS_MODE_SPIN;
    default:
        return CHASSIS_MODE_OFF;
    }
}

/* 2026-12-06 集中刷新轮速、惯导和云台相对角反馈。 */
static void chassis_measure_update(ChassisInfo *state)
{
    chassis_wheel_measure_update(state);
    if (state->status.mode != CHASSIS_MODE_OFF)
    {
        chassis_imu_measure_update(state);
    }
    chassis_gimbal_yaw_measure_update(state);
}

/* 2026-12-10 遥控离线时关闭底盘，反馈有效状态用于诊断。 */
static void chassis_mode_update(ChassisInfo *state, bool remote_online)
{
    if (!remote_online)
    {
        state->status.mode = CHASSIS_MODE_OFF;
    }
}

/* 2026-12-06 生成车体和四轮目标，并更新跟随、驻车状态。 */
static void chassis_target_update(ChassisInfo *state, const RemoteInfo *remote)
{
    const bool enabled = state->status.mode != CHASSIS_MODE_OFF;
    if (enabled)
    {
        chassis_motion_target_update(state, remote);
    }
    chassis_follow_update(state);
    if (enabled)
    {
        chassis_wheel_target_update(state);
    }
}

/* 2026-11-23 读取底盘惯性测量单元（IMU）反馈，供车头跟随阻尼和状态检查使用。 */
static void chassis_imu_measure_update(ChassisInfo *chassis)
{
    /* 单核任务间短快照：禁止调度切换，避免跨两次 INS 发布读取。 */
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const bool     valid      = ins_info.valid;
    const uint32_t updated_ms = ins_info.last_update_ms;
    const float    yaw        = ins_info.control.angle_rad.yaw * CHASSIS_IMU_YAW_DIRECTION;
    const float    rate       = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW] * CHASSIS_IMU_YAW_DIRECTION;
    __set_PRIMASK(key);
    chassis->measure.yaw_rad        = yaw;
    chassis->measure.yaw_rate_rad_s = rate;
    chassis->measure.imu_valid      = valid && isfinite(yaw) && isfinite(rate) && (uint32_t) (bsp_time_ms() - updated_ms) < INS_FEEDBACK_TIMEOUT_MS;
}

/* 2026-12-04 从云台偏航电机读取相对角，底盘正前方为零，俯视逆时针为正。 */
static void chassis_gimbal_yaw_measure_update(ChassisInfo *state)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const float position = dm_yaw_motor.data.position;
    const uint32_t updated_ms = dm_yaw_motor.data.last_update_ms;
    __set_PRIMASK(key);
    const float direction = chassis_calibration.gimbal_yaw_direction;
    const bool  feedback_valid      = updated_ms != 0U && (uint32_t) (bsp_time_ms() - updated_ms) < CHASSIS_GIMBAL_YAW_FEEDBACK_TIMEOUT_MS && isfinite(position) && (direction == 1.0f || direction == -1.0f);
    const float zero_rad = chassis_calibration.gimbal_yaw_zero_rad;
    state->measure.gimbal_yaw_valid = feedback_valid && isfinite(zero_rad);
    if (state->measure.gimbal_yaw_valid)
    {
        state->measure.gimbal_yaw_rad = remainderf(direction * (position - zero_rad), 2.0f * PI);
    }
}

/* 2026-12-04 生成底盘坐标系的运动目标。 */
static void chassis_motion_target_update(ChassisInfo *state, const RemoteInfo *remote)
{
    state->target.wz_rad_s = state->status.mode == CHASSIS_MODE_SPIN ? CHASSIS_SPIN_RATE_RAD_S : 0.0f;

    /* 左杆前推为负、左推为正；云台坐标中向前和向左为正。 */
    const float forward_m_s = -remote_get_stick_normalized(remote, REMOTE_STICK_LEFT_Y) * CHASSIS_MAX_SPEED_M_S;
    const float left_m_s = remote_get_stick_normalized(remote, REMOTE_STICK_LEFT_X) * CHASSIS_MAX_SPEED_M_S;
    const float cos_yaw = cosf(state->measure.gimbal_yaw_rad);
    const float sin_yaw = sinf(state->measure.gimbal_yaw_rad);
    state->target.vx_m_s = cos_yaw * forward_m_s - sin_yaw * left_m_s;
    state->target.vy_m_s = sin_yaw * forward_m_s + cos_yaw * left_m_s;
}

/* 2026-12-18 删除车头跟随的 ±2° 驻车死区：跟随档连续闭环对准云台，
 * 不再在角差进入 2° 时切换驻车/锁轮，避免边界反复切换造成绕轴抖动。 */
static void chassis_follow_update(ChassisInfo *state)
{
    if (state->status.mode != CHASSIS_MODE_FOLLOW)
    {
        chassis_parking_mode_update(state, false);
        state->heading.error_integral = 0.0f;
        return;
    }

    const float heading_error_rad = state->measure.gimbal_yaw_rad;
    state->target.wz_rad_s = chassis_heading_correction(state, heading_error_rad, state->measure.yaw_rate_rad_s);
    chassis_parking_mode_update(state, false);
}

/* 2026-11-22 按朝向角差给出转速指令，用底盘陀螺仪的实测角速度提供阻尼。
 * 即使车头已对准云台，只要底盘还在转，阻尼项就会给出反向修正。
 * 通用 pid_calculate() 的微分项取相邻两次角差的差分。跟随时云台转动也会改变角差，
 * 这里直接使用底盘角速度，让阻尼只作用于底盘自身的转动。
 * 2026-11-23 按秒累计角差，输出饱和时暂停会加重饱和的积分。
 */
static float chassis_heading_correction(ChassisInfo *state, float error_rad, float yaw_rate_rad_s)
{
    float correction = chassis_heading_param.kp * error_rad - chassis_heading_param.kd * yaw_rate_rad_s;
    const float limit = chassis_heading_param.limit_output;
    const float ki = chassis_heading_param.ki;
    const float integral_limit = chassis_heading_param.limit_integral;
    if (ki != 0.0f && integral_limit > 0.0f)
    {
        const float previous = clamp_float(state->heading.error_integral, -integral_limit, integral_limit);
        const float candidate = clamp_float(previous + error_rad * CHASSIS_HEADING_DT_S, -integral_limit, integral_limit);
        const float requested = correction + ki * candidate;
        const float integral_change = ki * (candidate - previous);
        const bool pushes_saturation = (requested > limit && integral_change > 0.0f) ||
                                       (requested < -limit && integral_change < 0.0f);
        state->heading.error_integral = pushes_saturation ? previous : candidate;
        correction += ki * state->heading.error_integral;
    }
    else
    {
        state->heading.error_integral = 0.0f;
    }
    return fminf(limit, fmaxf(-limit, correction));
}

/* 2026-12-14 一起清除四组车轮速度环的历史。 */
static void chassis_wheel_pid_reset(ChassisInfo *state)
{
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        pid_clear(&state->wheel_pid[i]);
    }
}

/* 2026-12-04 切换驻车时丢弃旧轮位和轮速环状态，下一次停车重新记录。 */
static void chassis_parking_mode_update(ChassisInfo *state, bool active)
{
    if ((state->parking.state != CHASSIS_PARK_OFF) == active)
    {
        return;
    }

    state->parking.state = active ? CHASSIS_PARK_BRAKING : CHASSIS_PARK_OFF;
    if (state->status.mode != CHASSIS_MODE_OFF)
    {
        chassis_wheel_pid_reset(state);
    }
}

/* 2026-12-03 四轮先制动，停稳后记录轮位，将角度偏差换算为低速回位目标。 */
static void chassis_parking_target_update(ChassisInfo *state)
{
    bool all_online = true;
    bool all_stopped = true;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        all_online = all_online && state->measure.motor_online[i];
        all_stopped = all_stopped && fabsf(state->measure.motor_rpm[i]) <= CHASSIS_PARK_STOP_RPM;
    }
    if (!all_online)
    {
        state->parking.state = CHASSIS_PARK_BRAKING;
    }
    else if (state->parking.state == CHASSIS_PARK_BRAKING && all_stopped)
    {
        memcpy(state->parking.wheel_angle_deg, state->measure.wheel_angle_deg, sizeof(state->parking.wheel_angle_deg));
        state->parking.state = CHASSIS_PARK_HOLDING;
        /* 停稳后丢弃制动时累积的电流，避免记录位置后继续拖动。 */
        chassis_wheel_pid_reset(state);
    }

    if (state->parking.state != CHASSIS_PARK_HOLDING)
    {
        memset(state->target.motor_rpm, 0, sizeof(state->target.motor_rpm));
        return;
    }
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        const float error_deg = remainderf(state->parking.wheel_angle_deg[i] - state->measure.wheel_angle_deg[i], 360.0f);
        state->target.motor_rpm[i] = clamp_float(CHASSIS_PARK_KP_RPM_DEG * error_deg, -CHASSIS_PARK_LIMIT_RPM, CHASSIS_PARK_LIMIT_RPM);
    }
}

/* 2026-12-03 将行驶指令换算成四个电机的目标转速。 */
static void chassis_drive_target_update(ChassisInfo *chassis)
{
    float projected_forward_m_s = chassis->target.vx_m_s * INV_SQRT_2;
    float projected_left_m_s = chassis->target.vy_m_s * INV_SQRT_2;
    const int32_t offset_deg = chassis_calibration.translation_offset_deg % 360;
    if (offset_deg != 0)
    {
        const float offset_rad = offset_deg * (PI / 180.0f);
        const float cos_offset = cosf(offset_rad);
        const float sin_offset = sinf(offset_rad);
        const float rotated_forward_m_s = cos_offset * projected_forward_m_s - sin_offset * projected_left_m_s;
        projected_left_m_s = sin_offset * projected_forward_m_s + cos_offset * projected_left_m_s;
        projected_forward_m_s = rotated_forward_m_s;
    }
    const float turn_tangent_m_s = chassis->target.wz_rad_s * CHASSIS_CENTER_TO_WHEEL_M;
    /* 车体前向和左向的平移投影，与各轮的旋转切向速度叠加。 */
    const float wheel_speed_m_s[WHEEL_COUNT] = {
        [WHEEL_LEFT_REAR]   = -projected_forward_m_s - projected_left_m_s + turn_tangent_m_s,
        [WHEEL_LEFT_FRONT]  = -projected_forward_m_s + projected_left_m_s + turn_tangent_m_s,
        [WHEEL_RIGHT_FRONT] =  projected_forward_m_s + projected_left_m_s + turn_tangent_m_s,
        [WHEEL_RIGHT_REAR]  =  projected_forward_m_s - projected_left_m_s + turn_tangent_m_s,
    };

    float motor_rpm[WHEEL_COUNT];
    float max_rpm = CHASSIS_MAX_MOTOR_RPM;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        motor_rpm[i] = wheel_speed_m_s[i] * (CHASSIS_MOTOR_RPM_PER_WHEEL_M_S * motor_direction[i]);
        max_rpm = fmaxf(max_rpm, fabsf(motor_rpm[i]));
    }
    /* 整体等比例限速，保留平移方向。 */
    const float scale = CHASSIS_MAX_MOTOR_RPM / max_rpm;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        chassis->target.motor_rpm[i] = motor_rpm[i] * scale;
    }
}

/* 2026-12-06 按驻车或行驶状态生成四轮转速目标。 */
static void chassis_wheel_target_update(ChassisInfo *state)
{
    if (state->parking.state != CHASSIS_PARK_OFF)
    {
        chassis_parking_target_update(state);
    }
    else
    {
        chassis_drive_target_update(state);
    }
}

/* 2026-12-04 根据行驶或驻车目标运行四轮速度闭环，失能时清零输出和闭环状态。 */
static void chassis_wheel_output_update(ChassisInfo *chassis)
{
    if (chassis->status.mode == CHASSIS_MODE_OFF)
    {
        memset(&chassis->target, 0, sizeof(chassis->target));
        memset(&chassis->output, 0, sizeof(chassis->output));
        chassis_wheel_pid_reset(chassis);
        return;
    }

    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        if (chassis->parking.state != CHASSIS_PARK_OFF && !chassis->measure.motor_online[i])
        {
            chassis->output.wheel_current_raw[i] = 0;
            pid_clear(&chassis->wheel_pid[i]);
            continue;
        }
        chassis->output.wheel_current_raw[i] = (int16_t) pid_calculate(&chassis->wheel_pid[i], chassis->target.motor_rpm[i], chassis->measure.motor_rpm[i]);
    }
}
