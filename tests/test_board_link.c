#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "can_task.h"
#include "../../f407_gimbal/tests/board_can_vectors.h"
#include "yaw_control.h"
#include "test_hal.h"
#include "bsp_can.h"
#include "task.h"
#include "../User/App/Module/chassis.c"
#include "../User/App/Task/control_task.c"

DmMotorInfo dm_yaw_motor;
FDCAN_HandleTypeDef hfdcan2, hfdcan3;
FdcanTxFrame fdcan1_tx_frame, fdcan2_tx_frame, fdcan3_tx_frame;
static uint8_t yaw_relock_sequence;
static unsigned yaw_relock_requests;
static jmp_buf can_cycle_done;
static float sent_yaw_torque;
static unsigned yaw_enable_count;
static bool expect_follow_output;
static uint32_t now = 100U;
static bool test_yaw_enable_retry;
static size_t enable_step;
static const struct
{
    uint32_t time_ms;
    uint8_t switches;
    uint8_t driver_state;
    unsigned enable_count;
    bool torque_expected;
} enable_steps[] = {
    {1000, 0xBF, 0, 1, false}, /* First enable is missed during motor startup. */
    {1099, 0xBF, 0, 1, false},
    {1100, 0xBF, 0, 2, false}, /* Retry while the motor reports disabled. */
    {1199, 0xBF, 0, 2, false},
    {1200, 0xBA, 0, 2, false}, /* 双下关闭 Yaw，暂停重试。 */
    {1201, 0xBF, 0, 3, false},
    {1202, 0xBF, 1, 3, true},
    {1400, 0xBF, 1, 3, true},  /* No more enables after the motor confirms. */
    {1500, 0xBF, 1, 3, false}, /* Feedback stopped while the drive was enabled. */
    {1501, 0xBF, 1, 3, false}, /* Reconnected, but 0x311 still carries the old target. */
    {1521, 0xBF, 1, 3, false}, /* Lost acknowledgement, retry the same sequence. */
    {1522, 0xBF, 1, 3, false}, /* Lock the measured angle, so the error is zero. */
    {1523, 0xBF, 1, 3, true},  /* Subsequent operator input is accepted. */
};

/* 2026-11-22 为冷启动回归提供遥控、航向和达妙状态。 */
static void prepare_yaw_enable_step(void)
{
    now = enable_steps[enable_step].time_ms;
    const uint8_t remote[8] = {0, 0, 0, 0, 0, 0, enable_steps[enable_step].switches, 100U + enable_step};
    uint8_t yaw[8] = {0, 125, 0, 0, 0, 0, 1, 0};
    if (now == 1522U)
    {
        assert(yaw_relock_requests == 2U && yaw_relock_sequence != 0U);
        yaw[3] = yaw[1];
        yaw[6] |= 32U;
        yaw[7] = yaw_relock_sequence;
    }
    assert(can_remote_frame_receive(remote));
    can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw);
    dm_yaw_motor.data.state = enable_steps[enable_step].driver_state;
    dm_yaw_motor.data.last_update_ms = now == 1500U ? now - MOTOR_TIMEOUT_MS : now;
}

/* 2026-11-18 为单轮 CAN 发送测试提供初始节拍。 */
TickType_t xTaskGetTickCount(void) { return 0; }
/* 2026-11-18 在 CAN 任务发完一轮后返回测试。 */
void vTaskDelayUntil(TickType_t *last, TickType_t period)
{
    assert(period == 1);
    if (test_yaw_enable_retry)
    {
        assert(yaw_enable_count == enable_steps[enable_step].enable_count);
        assert(enable_steps[enable_step].torque_expected ? sent_yaw_torque > 0.0f : sent_yaw_torque == 0.0f);
        if (++enable_step < sizeof(enable_steps) / sizeof(enable_steps[0]))
        {
            prepare_yaw_enable_step();
            return;
        }
    }
    longjmp(can_cycle_done, 1);
}
/* 2026-11-19 核对启动使能发给 CAN2 上的 Yaw 电机。 */
HAL_StatusTypeDef dm_motor_command(FdcanTxFrame *frame, DmMotorInfo *motor, uint8_t cmd)
{
    assert(frame == &fdcan2_tx_frame && motor == &dm_yaw_motor);
    assert(cmd == MOTOR_ENABLE);
    ++yaw_enable_count;
    return HAL_OK;
}
/* 2026-11-18 记录 CAN2 给 Yaw 电机的纯力矩命令。 */
void dm_motor_can_tx_message(FdcanTxFrame *frame, DmMotorInfo *motor,
                             float position, float velocity, float kp, float kd, float torque)
{
    assert(frame == &fdcan2_tx_frame && motor == &dm_yaw_motor);
    assert(position == 0 && velocity == 0 && kp == 0 && kd == 0);
    sent_yaw_torque = torque;
}
static float test_f32_be_decode(const uint8_t data[4])
{
    const uint32_t raw = ((uint32_t) data[0] << 24) | ((uint32_t) data[1] << 16) |
                         ((uint32_t) data[2] << 8) | (uint32_t) data[3];
    float value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}
/* 2026-11-18 为单轮测试接收正常的轮组发送。 */
HAL_StatusTypeDef user_fdcan_add_message_to_tx_fifo_q(FdcanTxFrame *frame)
{
    if (frame == &fdcan1_tx_frame)
    {
        if (frame->header.Identifier == YAW_MOTOR_CAN_ID)
        {
            assert(frame->header.DataLength == 8U);
            assert(test_f32_be_decode(&frame->data[BOARD_CAN_YAW_MOTOR_POSITION_OFFSET]) == dm_yaw_motor.data.position);
            assert(frame->data[4] == 0U && frame->data[5] == 0U && frame->data[6] == 0U && frame->data[7] == 0U);
            return HAL_OK;
        }
        assert(frame->header.Identifier == YAW_RELOCK_CAN_ID);
        assert((frame->data[BOARD_CAN_YAW_READY_OFFSET] & BOARD_CAN_YAW_READY_VALID) != 0U);
        if (frame->data[BOARD_CAN_YAW_RELOCK_SEQ_OFFSET] == BOARD_CAN_YAW_RELOCK_NO_REQUEST)
        {
            return HAL_OK;
        }
        assert(yaw_relock_requests == 0U || yaw_relock_sequence == frame->data[0]);
        yaw_relock_sequence = frame->data[0];
        ++yaw_relock_requests;
        return HAL_OK;
    }
    if (frame == &fdcan2_tx_frame && frame->header.Identifier == SUPERCAP_COMMAND_CAN_ID)
    {
        return HAL_OK;
    }
    assert(frame == &fdcan3_tx_frame);
    if (expect_follow_output)
    {
        assert(frame->data[0] == 0U && frame->data[1] == 123U);
    }
    return HAL_OK;
}
DjiMotorInfo chassis_motor[4];
InsInfo ins_info;
void usart_vofa_justfloat_transmit(float target, float measure, float current) {}
uint32_t test_primask;
uint32_t bsp_time_ms(void) { return now; }
uint32_t HAL_GetTick(void) { return now; }
bool dji_motor_is_online(const DjiMotorInfo *motor)
{
    return motor->data.last_update_ms != 0U && now - motor->data.last_update_ms < MOTOR_TIMEOUT_MS;
}

static void set_yaw_feedback(float angle)
{
    dm_yaw_motor.data.position = angle;
    dm_yaw_motor.data.state = 1U;
    dm_yaw_motor.data.last_update_ms = now;
}

static void run(uint8_t packet[8])
{
    ++packet[7];
    assert(can_remote_frame_receive(packet));
    RemoteInfo snapshot;
    remote_chassis_snapshot(&snapshot);
    ins_info.valid = true;
    ins_info.last_update_ms = now;
    chassis_update(&snapshot);
}

/* 2026-11-18 执行 CAN 任务一轮并核对 Yaw 力矩。 */
static void expect_yaw_torque(float expected)
{
    RemoteInfo remote;
    remote_chassis_snapshot(&remote);
    const bool selected = remote_is_online(&remote) &&
        vehicle_mode_select(remote_get_switch(&remote, 0U), remote_get_switch(&remote, 1U)).vehicle_mode != VEHICLE_OFF;
    YawRelock relock = { 0 };
    yaw_control_init();
    yaw_control.rate_notch.enabled = false; /* 板间链路用例核对默认 PID 增益力矩，陷波由 yaw_tests 覆盖。 */
    yaw_control.feedforward.breakaway_pos_nm = 0.0f;
    yaw_control.feedforward.breakaway_neg_nm = 0.0f; /* 库仑摩擦补偿由 yaw_tests 专项覆盖。 */
    yaw_control.feedforward.gyro_damp_gain = 0.0f;
    dm_yaw_motor.data.velocity = 0.1f;
    const YawMotorOutput yaw = yaw_motor_output_update(&remote, selected, &relock);
    assert(fabsf(yaw.torque_nm - expected) < 0.001f);
    can_send_chassis_output(chassis.status.mode != CHASSIS_MODE_OFF);
}

int main(void)
{
    uint8_t packet[8];
    memcpy(packet, board_can_remote_sample, sizeof(packet));
    packet[7] = 0xFF; /* 从上限开始验证序号回绕。 */
    RemoteInfo snapshot;
    can1_dispatch_rx(0x311U, board_can_yaw_sample);
    expect_yaw_torque(0.0f);
    assert(yaw_control.target.angle_deg == -12.5f && yaw_control.measure.angle_deg == 12.25f);
    assert(yaw_control.measure.rate_rad_s == -0.5f && yaw_control.status.input_online);
    remote_chassis_snapshot(&snapshot);
    assert(!remote_is_online(&snapshot));
    assert(can_remote_frame_receive(packet));
    remote_chassis_snapshot(&snapshot);
    assert(remote_is_online(&snapshot));
    assert(remote_get_stick(&snapshot,REMOTE_STICK_RIGHT_X)==-330);
    assert(remote_get_stick(&snapshot,REMOTE_STICK_LEFT_Y)==660);
    now=149;assert(!can_remote_frame_receive(packet));
    remote_chassis_snapshot(&snapshot);assert(remote_is_online(&snapshot));
    now=150;remote_chassis_snapshot(&snapshot);assert(!remote_is_online(&snapshot));
    assert(chassis_remote_ctrl.last_update_ms==100);
    packet[7]=0;assert(can_remote_frame_receive(packet)); /* Sequence wrap. */
    uint8_t bad[8];memcpy(bad,packet,8);bad[6]=0x3F;
    assert(!can_remote_frame_receive(bad));
    memcpy(bad,packet,8);bad[0]=0x7F;bad[1]=0xFF;
    assert(!can_remote_frame_receive(bad));
    memcpy(bad,packet,8);bad[6]=0xB0;assert(!can_remote_frame_receive(bad));
    packet[6]=0xAF;assert(can_remote_frame_receive(packet));
    remote_chassis_snapshot(&snapshot);assert(!remote_is_online(&snapshot));
    packet[6]=0xBF;packet[0]=packet[1]=0;

    chassis_init();
    chassis_calibration.gimbal_yaw_zero_rad = 0.0f;
    chassis_calibration.gimbal_yaw_direction = 1.0f;
    chassis_calibration.translation_offset_deg = 0;
    const ChassisMode modes[3][3] = {
        {CHASSIS_MODE_SPIN, CHASSIS_MODE_OFF, CHASSIS_MODE_FOLLOW},
        {CHASSIS_MODE_OFF, CHASSIS_MODE_OFF, CHASSIS_MODE_OFF},
        {CHASSIS_MODE_FOLLOW, CHASSIS_MODE_OFF, CHASSIS_MODE_FOLLOW},
    };
    for (uint8_t left = 1U; left <= 3U; ++left)
    {
        for (uint8_t right = 1U; right <= 3U; ++right)
        {
            packet[6] = (uint8_t) (0xB0U | (left << 2) | right);
            set_yaw_feedback(0.0f);
            run(packet);
            assert(chassis.status.mode == modes[left - 1U][right - 1U]);
            if (right == VEHICLE_SWITCH_DOWN)
            {
                for (unsigned wheel = 0U; wheel < WHEEL_COUNT; ++wheel)
                {
                    assert(chassis.output.wheel_current_raw[wheel] == 0);
                }
            }
        }
    }
    packet[6] = 0xBF;
    set_yaw_feedback(0);run(packet);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW);
    assert(chassis.target.wz_rad_s == 0.0f);
    assert(chassis.target.vx_m_s < -1.49f);
    /* Physical forward on the installed remote is left Y = -660. */
    packet[4] = 0xFD;
    packet[5] = 0x6C;

    /* Left-pad horizontal input follows the installed transmitter direction. */
    packet[4] = packet[5] = 0;
    packet[2] = 0x02; packet[3] = 0x94;
    run(packet);
    assert(chassis.target.vx_m_s == 0.0f && chassis.target.vy_m_s > 1.49f);
    packet[2] = 0xFD; packet[3] = 0x6C;
    run(packet);
    assert(chassis.target.vx_m_s == 0.0f && chassis.target.vy_m_s < -1.49f);
    packet[2] = packet[3] = 0;
    packet[4] = 0xFD; packet[5] = 0x6C;

    /* The right stick belongs to the gimbal, including while the chassis is following. */
    packet[0]=0xFE;packet[1]=0xB6;
    run(packet);assert(chassis.target.wz_rad_s == 0.0f);
    set_yaw_feedback(0.1f);run(packet);
    const float follow_rate_rad_s = chassis_heading_param.kp * 0.1f;
    assert(fabsf(chassis.target.wz_rad_s - follow_rate_rad_s) < 0.002f && chassis.target.vy_m_s > 0.0f);
    set_yaw_feedback(-0.1f);run(packet);
    assert(fabsf(chassis.target.wz_rad_s + follow_rate_rad_s) < 0.002f && chassis.target.vy_m_s < 0.0f);
    chassis_calibration.gimbal_yaw_zero_rad = -0.1f;run(packet);
    assert(chassis.target.wz_rad_s == 0.0f);

    /* 左杆回中时，右杆横向输入解除手动驻车；跟随档始终由实测云台角差决定车头转向。 */
    chassis_init();
    chassis_calibration.gimbal_yaw_zero_rad = 0.0f;
    packet[4] = packet[5] = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; i++)
    {
        chassis_motor[i].data.last_update_ms = now;
    }
    packet[0] = packet[1] = 0;
    set_yaw_feedback(0.0f);run(packet);
    assert(chassis.parking.state == CHASSIS_PARK_OFF && chassis.target.wz_rad_s == 0.0f);
    packet[0] = 0xFE; packet[1] = 0xB6;
    run(packet);
    assert(chassis.parking.state == CHASSIS_PARK_OFF && chassis.target.wz_rad_s == 0.0f);
    set_yaw_feedback(0.1f);run(packet);
    assert(chassis.target.wz_rad_s > 0.0f && chassis.output.wheel_current_raw[0] > 0);
    assert(chassis.target.vx_m_s == 0.0f && chassis.target.vy_m_s == 0.0f);
    packet[0] = 0x01; packet[1] = 0x4A;
    set_yaw_feedback(-0.3f);run(packet);
    assert(chassis.target.wz_rad_s < 0.0f && chassis.output.wheel_current_raw[0] < 0);

    /* 松杆后不进入 ±2° 驻车死区，小角差仍连续对准云台。 */
    packet[0] = packet[1] = 0;
    set_yaw_feedback(-0.04f);
    run(packet);
    assert(chassis.parking.state == CHASSIS_PARK_OFF && chassis.target.wz_rad_s < 0.0f);
    set_yaw_feedback(-0.03f);run(packet);
    assert(chassis.parking.state == CHASSIS_PARK_OFF && chassis.target.wz_rad_s < 0.0f);
    assert(chassis.target.vx_m_s == 0.0f && chassis.target.vy_m_s == 0.0f);
    for (unsigned i = 0; i < 4; i++)
    {
        assert(chassis.target.motor_rpm[i] < 0.0f);
    }
    packet[4] = 0xFD;
    packet[5] = 0x6C;

    set_yaw_feedback(0);
    chassis_calibration.gimbal_yaw_zero_rad=0.0f;
    /* 上面主动制造过 0.1 rad 角差；ki 非零时清掉积分，后面的对齐断言才代表纯平移。 */
    chassis.heading.error_integral = 0.0f;
    packet[6]=0xBF;
    run(packet);assert(chassis.target.vx_m_s>1.49f && fabsf(chassis.target.vy_m_s)<0.002f);
    const float directions[8][2] = {
        {1, 0}, {0.7071f, 0.7071f}, {0, 1}, {-0.7071f, 0.7071f},
        {-1, 0}, {-0.7071f, -0.7071f}, {0, -1}, {0.7071f, -0.7071f},
    };
    /* 用小杆量验证投影方向，避免斜向时触发轮速限幅。 */
    packet[4] = 0xFF;
    packet[5] = 0x9C;
    run(packet);
    const float forward_rpm = -chassis.target.motor_rpm[0];
    const float forward_target_m_s = chassis.target.vx_m_s;
    for (int32_t step = 0; step < 8; ++step)
    {
        chassis_calibration.translation_offset_deg = step * 45;
        run(packet);
        const float x = directions[step][0], y = directions[step][1];
        assert(fabsf(chassis.target.motor_rpm[0] / forward_rpm - (-x - y)) < 0.002f);
        assert(fabsf(chassis.target.motor_rpm[1] / forward_rpm - (-x + y)) < 0.002f);
        assert(fabsf(chassis.target.motor_rpm[2] / forward_rpm - (x + y)) < 0.002f);
        assert(fabsf(chassis.target.motor_rpm[3] / forward_rpm - (x - y)) < 0.002f);
        assert(chassis.target.vx_m_s == forward_target_m_s && chassis.target.vy_m_s == 0.0f);
        assert(chassis.measure.gimbal_yaw_rad == 0.0f && chassis.target.wz_rad_s == 0.0f);
    }
    packet[4] = 0xFD;
    packet[5] = 0x6C;
    chassis_calibration.translation_offset_deg = 0;
    set_yaw_feedback(PI/2);run(packet);
    assert(fabsf(chassis.target.vx_m_s)<0.002f && chassis.target.vy_m_s>1.49f);
    assert(chassis.target.wz_rad_s == chassis_heading_param.limit_output);
    set_yaw_feedback(-PI/2);run(packet);
    assert(fabsf(chassis.target.vx_m_s)<0.002f && chassis.target.vy_m_s < -1.49f);
    assert(chassis.target.wz_rad_s == -chassis_heading_param.limit_output);
    set_yaw_feedback(PI);run(packet);assert(chassis.target.vx_m_s < -1.49f);
    chassis_calibration.gimbal_yaw_direction=-1;set_yaw_feedback(PI/2);run(packet);
    assert(chassis.target.vy_m_s < -1.49f);
    assert(chassis.target.wz_rad_s == -chassis_heading_param.limit_output);
    chassis_calibration.gimbal_yaw_direction=1;
    chassis_calibration.gimbal_yaw_zero_rad=PI-0.1f;set_yaw_feedback(-PI+0.1f);run(packet);
    assert(fabsf(chassis.measure.gimbal_yaw_rad-0.2f)<0.002f);
    assert(fabsf(chassis.target.wz_rad_s - 2.0f * follow_rate_rad_s) < 0.002f);
    chassis_calibration.gimbal_yaw_zero_rad=0.0f;set_yaw_feedback(PI/2);
    /* SPIN translation must also follow the gimbal, regardless of chassis world yaw. */
    packet[6]=0xB5;ins_info.control.angle_rad.yaw=PI/3;run(packet);
    assert(fabsf(chassis.target.vx_m_s)<0.002f && chassis.target.vy_m_s>1.49f);
    assert(chassis.target.wz_rad_s==CHASSIS_SPIN_RATE_RAD_S);
    now+=50;run(packet);assert(chassis.status.mode==CHASSIS_MODE_SPIN && !chassis.measure.gimbal_yaw_valid);
    set_yaw_feedback(0);run(packet);assert(chassis.status.mode==CHASSIS_MODE_SPIN);
    now+=50;set_yaw_feedback(0);remote_chassis_snapshot(&snapshot);chassis_update(&snapshot);
    assert(chassis.status.mode==CHASSIS_MODE_OFF);
    for(unsigned i=0;i<4;i++)assert(chassis.output.wheel_current_raw[i]==0);
    now=UINT32_MAX-10;run(packet);now=10;set_yaw_feedback(0);
    remote_chassis_snapshot(&snapshot);assert(remote_is_online(&snapshot));
    chassis_calibration.gimbal_yaw_direction=0;run(packet);assert(chassis.status.mode==CHASSIS_MODE_SPIN && !chassis.measure.gimbal_yaw_valid);
    chassis_calibration.gimbal_yaw_direction=1;set_yaw_feedback(NAN);
    run(packet);assert(chassis.status.mode==CHASSIS_MODE_SPIN && !chassis.measure.gimbal_yaw_valid);
    packet[6] = 0xBF;
    set_yaw_feedback(0.1f);run(packet);
    assert(chassis.target.wz_rad_s > 0.0f);
    now += 50U;
    run(packet);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW && !chassis.measure.gimbal_yaw_valid);

    /* 0x311 carries IMU data and expires across tick wrap. */
    packet[0] = packet[1] = 0; /* 先以右杆回中验证纯反馈力矩。 */
    const uint8_t yaw_packet[8] = {0xFF, 0x83, 0, 0, 0, 0, 1, 0}; /* -1.25 deg */
    /* 上电后首个有效周期，角度误差进入外环，再由内环换算为力矩。 */
    const PidParameter *angle = &yaw_pid_defaults.manual.angle;
    const PidParameter *rate = &yaw_pid_defaults.manual.rate;
    const float yaw_torque_nm = -1.25f * (angle->kp + angle->ki + angle->kd) * (rate->kp + rate->ki + rate->kd);
    const uint8_t bad_yaw_packet[8] = {0x7F, 0xFF, 0, 0, 0, 0, 1, 0};
    now = UINT32_MAX - 20U;
    can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_packet);
    uint8_t stale_yaw_packet[8];
    memcpy(stale_yaw_packet, yaw_packet, sizeof(stale_yaw_packet));
    stale_yaw_packet[6] |= 4U;
    can1_dispatch_rx(YAW_INPUT_CAN_ID, stale_yaw_packet);
    /* 2026-11-26 IMU 停更只提示，报文在线及手动使能条件保留。 */
    expect_yaw_torque(0.0f);
    YawInput stale_input;
    can_yaw_input_snapshot(&stale_input);
    assert(stale_input.imu_stale);
    can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_packet);
    expect_yaw_torque(0.0f);
    packet[6] = 0xBF;
    set_yaw_feedback(0.0f);
    run(packet);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW);
    expect_yaw_torque(yaw_torque_nm);
    packet[1] = 10U; /* 右杆在死区边界。 */
    run(packet);
    expect_yaw_torque(yaw_torque_nm);
    packet[1] = 40U;
    run(packet);
    /* 下板只接收上板生成的轨迹，0x310 摇杆数据不会直接叠加到 Yaw。 */
    expect_yaw_torque(yaw_torque_nm);
    packet[1] = 0U;
    run(packet);
    expect_yaw_torque(yaw_torque_nm);
    chassis_calibration.gimbal_yaw_direction = -1.0f;
    expect_yaw_torque(-yaw_torque_nm);
    now = 28U;
    can1_dispatch_rx(YAW_INPUT_CAN_ID, bad_yaw_packet);
    expect_yaw_torque(-yaw_torque_nm);
    now = 29U;
    expect_yaw_torque(0.0f);

    packet[6] = 0xBD; /* 左中右上：展开跟随，底盘仍可平移。 */
    set_yaw_feedback(0.0f);
    chassis.heading.error_integral = 0.0f;
    run(packet);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW && chassis.target.wz_rad_s == 0.0f);
    can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_packet);
    chassis.output.wheel_current_raw[0] = 123;
    expect_follow_output = true;
    expect_yaw_torque(-yaw_torque_nm);
    packet[6] = 0xBE; /* 左中右下：底盘四轮为零，Yaw 仍输出。 */
    run(packet);
    assert(chassis.status.mode == CHASSIS_MODE_OFF);
    chassis.output.wheel_current_raw[0] = 123;
    expect_follow_output = false;
    expect_yaw_torque(-yaw_torque_nm);
    for (unsigned byte = 0U; byte < 8U; ++byte)
    {
        assert(fdcan3_tx_frame.data[byte] == 0U);
    }
    packet[6] = 0xB7; /* 左上右中：展开跟随，同时接收 Yaw 力矩。 */
    run(packet);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW);
    expect_yaw_torque(-yaw_torque_nm);
    now += 50U;
    can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_packet);
    expect_yaw_torque(0.0f); /* Fresh torque alone cannot keep the mode active. */

    chassis_calibration.gimbal_yaw_direction = 1.0f;
    test_yaw_enable_retry = true;
    yaw_enable_count = 0;
    prepare_yaw_enable_step();
    if (setjmp(can_cycle_done) == 0)
    {
        control_task(NULL);
    }
    test_yaw_enable_retry = false;
    puts("CAN remote validation, frozen sample, wrap, source isolation, gimbal coordinates and fail-stop passed");
}
