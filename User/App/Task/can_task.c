/**
  ******************************************************************************
  * @file           : can_task.c
  * @brief          : CAN task
  * @author         : GrassFam Wang
  * @date           : 2025/1/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include <string.h>
#include "can_task.h"
#include "chassis.h"
#include "yaw_control.h"
#include "motor.h"
#include "bsp_can.h"
#include "bsp_tick.h"
#include "fdcan.h"
#include "remote_control.h"
#include "referee_system.h"
#include "config.h"
#include "stm32h7xx.h"

#define CHASSIS_REMOTE_TIMEOUT_MS 50U
#define CAN_YAW_ENABLE_RETRY_INTERVAL_MS 100U
#define YAW_MOTOR_TX_PERIOD_MS 10U
#define SUPERCAP_TX_PERIOD_MS 10U
#define SUPERCAP_FEEDBACK_TIMEOUT_MS 100U
#define SUPERCAP_REFEREE_TIMEOUT_MS 500U
RemoteInfo chassis_remote_ctrl = { .rc_lost = true };
volatile uint8_t can1_remote_raw[BOARD_CAN_FRAME_SIZE];
static volatile YawInput yaw_input;
static volatile uint8_t yaw_input_reference_tag;
static volatile struct
{
    float target_deg;
    float rate_rad_s;
    float accel_rad_s2;
    uint32_t last_update_ms;
    uint8_t tag;
    bool manual;
} yaw_reference;
/* 2026-12-10 超电默认请求开启，实际使能仍由裁判数据和底盘供电许可决定。 */
volatile SupercapCommunication supercap = { .dcdc_requested = true };

static uint8_t chassis_remote_sequence;

static int32_t can_i16_be_decode(const uint8_t data[2]);
static void can_yaw_input_receive(const uint8_t data[BOARD_CAN_FRAME_SIZE]);
static void can_yaw_reference_receive(const uint8_t data[BOARD_CAN_FRAME_SIZE]);

/* CAN1 遥控接收及控制任务用的快照 */

/* 2026-12-11 CAN1 分发遥控、Yaw 目标与反馈以及视觉轨迹导数。 */
void can1_dispatch_rx(uint32_t identifier, const uint8_t data[BOARD_CAN_FRAME_SIZE])
{
    if (data == NULL)
    {
        return;
    }
    if (identifier == CHASSIS_REMOTE_CAN_ID)
    {
        for (size_t i = 0; i < sizeof(can1_remote_raw); ++i)
        {
            can1_remote_raw[i] = data[i];
        }
        (void) can_remote_frame_receive(data);
    }
    else if (identifier == YAW_INPUT_CAN_ID)
    {
        can_yaw_input_receive(data);
    }
    else if (identifier == YAW_REFERENCE_CAN_ID)
    {
        can_yaw_reference_receive(data);
    }
}

/* 2026-11-18 i16 是 16 位有符号整数，be 表示高字节在前。 */
static int32_t can_i16_be_decode(const uint8_t data[2])
{
    const uint16_t raw = ((uint16_t) data[0] << 8) | data[1];
    return raw < 0x8000U ? (int32_t) raw : (int32_t) raw - 65536;
}

/* 2026-12-06 解出 CAN（控制器局域网）0x311 的角度、角速度和状态位。 */
static bool can_yaw_input_decode(const uint8_t data[BOARD_CAN_FRAME_SIZE], YawInput *decoded)
{
    const int32_t target = can_i16_be_decode(&data[BOARD_CAN_YAW_TARGET_OFFSET]);
    const int32_t angle = can_i16_be_decode(&data[BOARD_CAN_YAW_ANGLE_OFFSET]);
    if (target < -BOARD_CAN_YAW_ANGLE_MAX_COUNT || target > BOARD_CAN_YAW_ANGLE_MAX_COUNT ||
        angle < -BOARD_CAN_YAW_ANGLE_MAX_COUNT || angle > BOARD_CAN_YAW_ANGLE_MAX_COUNT)
    {
        return false;
    }
    const uint8_t status = data[BOARD_CAN_YAW_STATUS_OFFSET];
    *decoded = (YawInput) {
        .target_deg = (float) target * (1.0f / BOARD_CAN_YAW_ANGLE_COUNTS_PER_DEG),
        .angle_deg = (float) angle * (1.0f / BOARD_CAN_YAW_ANGLE_COUNTS_PER_DEG),
        .gyro_rad_s = (float) can_i16_be_decode(&data[BOARD_CAN_YAW_GYRO_OFFSET]) * (1.0f / BOARD_CAN_YAW_GYRO_COUNTS_PER_RAD_S),
        .enabled = (status & BOARD_CAN_YAW_ACTIVE) != 0U,
        .vision = (status & BOARD_CAN_YAW_VISION) != 0U,
        .imu_stale = (status & BOARD_CAN_YAW_IMU_STALE) != 0U,
        .relock_hold = (status & BOARD_CAN_YAW_RELOCK_HOLD) != 0U,
        .relock_ack = data[BOARD_CAN_YAW_ACK_OFFSET],
    };
    return true;
}

/* 2026-12-11 接收 CAN（控制器局域网）0x311，更新 Yaw 输入、轨迹标记和时间。 */
static void can_yaw_input_receive(const uint8_t data[BOARD_CAN_FRAME_SIZE])
{
    YawInput decoded;
    if (can_yaw_input_decode(data, &decoded))
    {
        decoded.received = true;
        decoded.last_update_ms = bsp_time_ms();
        yaw_input = decoded;
        yaw_input_reference_tag = data[BOARD_CAN_YAW_STATUS_OFFSET] & BOARD_CAN_YAW_REFERENCE_TAG_MASK;
        if (yaw_reference.manual && (decoded.vision || !decoded.enabled || decoded.relock_hold || decoded.imu_stale ||
                                     yaw_input_reference_tag != BOARD_CAN_YAW_MANUAL_REFERENCE_TAG))
        {
            yaw_reference.tag = 0U;
        }
    }
}

/* 2026-12-11 接收 CAN（控制器局域网）0x313，保存同一周期的轨迹样本。 */
static void can_yaw_reference_receive(const uint8_t data[BOARD_CAN_FRAME_SIZE])
{
    yaw_reference.target_deg = (float) can_i16_be_decode(&data[BOARD_CAN_YAW_TARGET_OFFSET]) *
                               (1.0f / BOARD_CAN_YAW_ANGLE_COUNTS_PER_DEG);
    yaw_reference.rate_rad_s = (float) can_i16_be_decode(&data[BOARD_CAN_YAW_REF_RATE_OFFSET]) *
                               (1.0f / BOARD_CAN_YAW_GYRO_COUNTS_PER_RAD_S);
    yaw_reference.accel_rad_s2 = (float) can_i16_be_decode(&data[BOARD_CAN_YAW_REF_ACCEL_OFFSET]) *
                                 (1.0f / BOARD_CAN_YAW_REF_ACCEL_COUNTS_PER_RAD_S2);
    yaw_reference.last_update_ms = bsp_time_ms();
    yaw_reference.tag = data[BOARD_CAN_YAW_REF_TAG_OFFSET] & BOARD_CAN_YAW_REFERENCE_TAG_MASK;
    yaw_reference.manual = data[BOARD_CAN_YAW_REF_MANUAL_OFFSET] == 1U;
}

/* 2026-12-06 解出 CAN（控制器局域网）0x310 的摇杆和拨杆值。 */
static bool can_remote_frame_decode(const uint8_t data[BOARD_CAN_FRAME_SIZE], RemoteInfo *decoded)
{
    const int32_t right_x = can_i16_be_decode(&data[BOARD_CAN_REMOTE_RIGHT_X_OFFSET]);
    const int32_t left_x  = can_i16_be_decode(&data[BOARD_CAN_REMOTE_LEFT_X_OFFSET]);
    const int32_t left_y  = can_i16_be_decode(&data[BOARD_CAN_REMOTE_LEFT_Y_OFFSET]);
    if (right_x < -BOARD_CAN_REMOTE_STICK_MAX || right_x > BOARD_CAN_REMOTE_STICK_MAX ||
        left_x < -BOARD_CAN_REMOTE_STICK_MAX || left_x > BOARD_CAN_REMOTE_STICK_MAX ||
        left_y < -BOARD_CAN_REMOTE_STICK_MAX || left_y > BOARD_CAN_REMOTE_STICK_MAX)
    {
        return false;
    }
    const uint8_t status = data[BOARD_CAN_REMOTE_STATUS_OFFSET];
    const uint8_t left = (status >> BOARD_CAN_REMOTE_LEFT_SHIFT) & BOARD_CAN_REMOTE_SWITCH_MASK;
    const uint8_t right = status & BOARD_CAN_REMOTE_SWITCH_MASK;
    if (left == 0U || right == 0U)
    {
        return false;
    }
    *decoded = (RemoteInfo) { 0 };
    /* 两种遥控器的左杆通道顺序不同。 */
    decoded->dt7_rc.ch[0] = decoded->at9s_rc.ch[0] = (int16_t) right_x;
    decoded->dt7_rc.ch[2] = decoded->at9s_rc.ch[3] = (int16_t) left_x;
    decoded->dt7_rc.ch[3] = decoded->at9s_rc.ch[2] = (int16_t) left_y;
    decoded->dt7_rc.s[0] = decoded->at9s_rc.s[0] = left;
    decoded->dt7_rc.s[1] = decoded->at9s_rc.s[1] = right;
    return true;
}

/* 2026-11-18 接收 CAN（控制器局域网）0x310，只有新样本才刷新接收时间。 */
bool can_remote_frame_receive(const uint8_t data[BOARD_CAN_FRAME_SIZE])
{
    if (data == NULL || (data[BOARD_CAN_REMOTE_STATUS_OFFSET] & BOARD_CAN_REMOTE_TAG_MASK) != BOARD_CAN_REMOTE_TAG)
    {
        return false;
    }
    if ((data[BOARD_CAN_REMOTE_STATUS_OFFSET] & BOARD_CAN_REMOTE_VALID) == 0U)
    {
        remote_mark_lost(&chassis_remote_ctrl);
        return true;
    }
    RemoteInfo decoded;
    if ((chassis_remote_ctrl.received_frame && data[BOARD_CAN_REMOTE_SEQ_OFFSET] == chassis_remote_sequence) ||
        !can_remote_frame_decode(data, &decoded))
    {
        return false;
    }
    decoded.received_frame = true;
    decoded.last_update_ms = bsp_time_ms();
    decoded.loss_count = chassis_remote_ctrl.loss_count;
    chassis_remote_ctrl = decoded;
    chassis_remote_sequence = data[BOARD_CAN_REMOTE_SEQ_OFFSET];
    return true;
}

/* 2026-11-18 读取一份底盘遥控数据，50 ms 没有新 CAN 样本就标为离线。 */
void remote_chassis_snapshot(RemoteInfo *snapshot)
{
    remote_snapshot(&chassis_remote_ctrl, snapshot);
    if ((uint32_t) (bsp_time_ms() - snapshot->last_update_ms) >= CHASSIS_REMOTE_TIMEOUT_MS)
    {
        snapshot->rc_lost = true;
    }
}

/* 2026-12-11 读取 Yaw 快照。手动参考的角度、速度和加速度均取自同一帧 0x313。 */
void can_yaw_input_snapshot(YawInput *snapshot)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    *snapshot = yaw_input;
    if (yaw_input_reference_tag != 0U && yaw_input_reference_tag == yaw_reference.tag && yaw_input_allows_reference(snapshot) && (uint32_t) (bsp_time_ms() - yaw_reference.last_update_ms) < BOARD_CAN_YAW_REF_TIMEOUT_MS)
    {
        const bool manual = !snapshot->vision && yaw_reference.manual &&
                            yaw_reference.tag == BOARD_CAN_YAW_MANUAL_REFERENCE_TAG;
        const bool vision = snapshot->vision && !yaw_reference.manual &&
                            snapshot->target_deg == yaw_reference.target_deg;
        if (manual)
        {
            snapshot->target_deg = yaw_reference.target_deg;
        }
        if (manual || vision)
        {
            snapshot->target_rate_rad_s = yaw_reference.rate_rad_s;
            snapshot->target_accel_rad_s2 = yaw_reference.accel_rad_s2;
        }
    }
    __set_PRIMASK(key);
}

/* 2026-12-09 CAN（控制器局域网）1 0x312 发给上板。
 * 字节 0 重锁请求序号，1 Yaw 就绪状态，2-7 保留。
 */
void can_send_yaw_status(uint8_t sequence, bool ready)
{
    static uint32_t last_queued_ms;
    static uint8_t  last_status;
    const uint32_t now = bsp_time_ms();
    const uint8_t status = BOARD_CAN_YAW_READY_VALID | (ready ? BOARD_CAN_YAW_READY : 0U);
    if (sequence == BOARD_CAN_YAW_RELOCK_NO_REQUEST && status == last_status &&
        (uint32_t) (now - last_queued_ms) < BOARD_CAN_YAW_READY_PERIOD_MS)
    {
        return;
    }

    fdcan1_tx_frame.header.Identifier = YAW_RELOCK_CAN_ID;
    fdcan1_tx_frame.header.DataLength = FDCAN_DLC_BYTES_8;
    fdcan1_tx_frame.data[BOARD_CAN_YAW_RELOCK_SEQ_OFFSET] = sequence;
    fdcan1_tx_frame.data[BOARD_CAN_YAW_READY_OFFSET] = status;
    memset(&fdcan1_tx_frame.data[BOARD_CAN_YAW_READY_OFFSET + 1U], 0,
           BOARD_CAN_FRAME_SIZE - BOARD_CAN_YAW_READY_OFFSET - 1U);
    if (user_fdcan_add_message_to_tx_fifo_q(&fdcan1_tx_frame) == HAL_OK)
    {
        last_queued_ms = now;
        last_status    = status;
    }
}

/* 2026-12-17 将 float 按 IEEE-754 位型高字节在前写入 4 字节 CAN 负载。 */
static void can_f32_be_encode(uint8_t data[4], float value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    data[0] = (uint8_t) (raw >> 24);
    data[1] = (uint8_t) (raw >> 16);
    data[2] = (uint8_t) (raw >> 8);
    data[3] = (uint8_t) raw;
}

/* 2026-12-17 将下板 Yaw 电机位置按 0x314 转发给上板。 */
void can_send_yaw_motor_data(void)
{
    static uint32_t last_queued_ms;
    static bool queued_once;
    const uint32_t now = bsp_time_ms();
    if (queued_once && (uint32_t) (now - last_queued_ms) < YAW_MOTOR_TX_PERIOD_MS)
    {
        return;
    }

    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const float position_rad = dm_yaw_motor.data.position;
    __set_PRIMASK(key);

    fdcan1_tx_frame.header.Identifier = YAW_MOTOR_CAN_ID;
    fdcan1_tx_frame.header.DataLength = FDCAN_DLC_BYTES_8;
    memset(fdcan1_tx_frame.data, 0, BOARD_CAN_FRAME_SIZE);
    can_f32_be_encode(&fdcan1_tx_frame.data[BOARD_CAN_YAW_MOTOR_POSITION_OFFSET], position_rad);
    if (user_fdcan_add_message_to_tx_fifo_q(&fdcan1_tx_frame) == HAL_OK)
    {
        last_queued_ms = now;
        queued_once = true;
    }
}

/* 2026-12-06 通过 CAN（控制器局域网）2 向 Yaw 驱动发送使能命令。 */
void can_send_yaw_enable(void)
{
    (void) dm_motor_command(&fdcan2_tx_frame, &dm_yaw_motor, MOTOR_ENABLE);
}

/* 2026-12-04 处理驱动使能重试，并将本周期的 Yaw 力矩发到 CAN2。 */
void can_send_yaw_output(float torque_nm, bool retry_enable, uint32_t now, uint32_t *last_enable_ms)
{
    if (retry_enable && (uint32_t) (now - *last_enable_ms) >= CAN_YAW_ENABLE_RETRY_INTERVAL_MS)
    {
        *last_enable_ms = now;
        can_send_yaw_enable();
    }
    /* 零力矩仍发送，以便电机持续回报位置。 */
    dm_motor_can_tx_message(&fdcan2_tx_frame, &dm_yaw_motor, 0, 0, 0, 0, torque_nm);
}

/* 2026-11-18 i16 是 16 位有符号整数，be 表示高字节在前。
 * 将一个数写成两个字节，如 0x1234 写成 0x12、0x34。 */
static void can_i16_be_encode(uint8_t data[2], int16_t value)
{
    const uint16_t raw = (uint16_t) value;
    data[0] = (uint8_t) (raw >> 8);
    data[1] = (uint8_t) raw;
}

/* 2026-11-19 CAN（控制器局域网）3 0x200 四轮电流，每路两个字节，高字节在前。 */
void can_send_chassis_output(bool enabled)
{
    uint8_t *data = fdcan3_tx_frame.data;
    if (enabled)
    {
        const int16_t *current = chassis.output.wheel_current_raw;
        can_i16_be_encode(&data[0], current[WHEEL_LEFT_REAR]);
        can_i16_be_encode(&data[2], current[WHEEL_LEFT_FRONT]);
        can_i16_be_encode(&data[4], current[WHEEL_RIGHT_FRONT]);
        can_i16_be_encode(&data[6], current[WHEEL_RIGHT_REAR]);
    }
    else
    {
        memset(data, 0, 8);
    }
    (void) user_fdcan_add_message_to_tx_fifo_q(&fdcan3_tx_frame);
}

/* 2026-12-07 保留超电原始反馈与拒收计数，只有有效负载才更新时间。 */
void can_supercap_feedback_receive(const uint8_t data[SUPERCAP_FRAME_SIZE])
{
    for (size_t i = 0; i < SUPERCAP_FRAME_SIZE; ++i)
    {
        supercap.rx.raw[i] = data[i];
    }
    ++supercap.rx.frame_count;
    SupercapFeedback feedback;
    if (can_supercap_feedback_decode(data, &feedback))
    {
        supercap.rx.feedback = feedback;
        supercap.rx.last_rx_ms = bsp_time_ms();
        supercap.rx.received = true;
    }
    else
    {
        ++supercap.rx.rejected_count;
    }
}

/* 2026-12-07 一次读取完整超电反馈，并用接收时间判断是否在线。 */
void can_supercap_status_snapshot(SupercapRxStatus *snapshot)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    *snapshot = supercap.rx;
    __set_PRIMASK(key);
    snapshot->online = snapshot->received &&
        (uint32_t)(bsp_time_ms() - snapshot->last_rx_ms) < SUPERCAP_FEEDBACK_TIMEOUT_MS;
}

/* 2026-12-10 每 10 ms 从 CAN（控制器局域网）2 发送超电 0x210 命令。 */
void can_send_supercap_output(void)
{
    static uint32_t last_attempt_ms;
    static bool tx_started;
    SupercapRxStatus feedback;
    can_supercap_status_snapshot(&feedback);
    supercap.rx.online = feedback.online;
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = bsp_time_ms();
    const RefereePowerRx rx = referee_power_rx;
    const uint16_t power_limit_w = referee_system_info.robot_status.chassis_power_limit;
    const uint16_t buffer_energy_j = referee_system_info.power_heat_data.buffer_energy;
    const bool chassis_power_enabled = referee_system_info.robot_status.mains_power_chassis_output;
    __set_PRIMASK(key);

    const bool referee_online = rx.status_received && rx.buffer_received &&
        (uint32_t)(now - rx.status_ms) < SUPERCAP_REFEREE_TIMEOUT_MS &&
        (uint32_t)(now - rx.buffer_ms) < SUPERCAP_REFEREE_TIMEOUT_MS && power_limit_w != 0U;
    supercap.referee_online = referee_online;
    /* 首帧等待有效裁判数据。 */
    if (!tx_started && !referee_online)
    {
        return;
    }
    /* 开始发送后，每 10 ms 尝试一次，裁判离线也继续发送关闭使能的命令。 */
    if (tx_started && (uint32_t) (now - last_attempt_ms) < SUPERCAP_TX_PERIOD_MS)
    {
        return;
    }

    const bool enable = supercap.dcdc_requested && referee_online && chassis_power_enabled;
    FdcanTxFrame command = {
        .hcan                       = &hfdcan2,
        .header.Identifier          = SUPERCAP_COMMAND_CAN_ID, /* 0x210 */
        .header.IdType              = FDCAN_STANDARD_ID,
        .header.TxFrameType         = FDCAN_DATA_FRAME,
        .header.DataLength          = FDCAN_DLC_BYTES_8,
        .header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .header.BitRateSwitch       = FDCAN_BRS_OFF,
        .header.FDFormat            = FDCAN_CLASSIC_CAN,
        .header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
        .header.MessageMarker       = 0,
    };
    can_supercap_command_encode(command.data, power_limit_w, buffer_energy_j, enable, SUPERCAP_BUFFER_FROM_CAN);
    if (user_fdcan_add_message_to_tx_fifo_q(&command) == HAL_OK)
    {
        supercap.tx = (SupercapTxStatus) {
            .power_limit_w = power_limit_w,
            .buffer_energy_j = command.data[2],
            .buffer_source = SUPERCAP_BUFFER_FROM_CAN,
            .dcdc_enable = enable,
            .last_queued_ms = now,
            .queued = true,
        };
    }
    last_attempt_ms = now;
    tx_started = true;
}
