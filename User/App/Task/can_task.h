#ifndef CAN_TASK_H
#define CAN_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "remote_control.h"
#include "yaw_control.h"
#include "supercap.h"
#include "../../../../f407_gimbal/User/App/board_can_protocol.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* CAN1 接收中断调用。格式错误或序号重复时返回 false，不刷新遥控样本。 */
bool can_remote_frame_receive(const uint8_t data[BOARD_CAN_FRAME_SIZE]);
void can1_dispatch_rx(uint32_t identifier, const uint8_t data[BOARD_CAN_FRAME_SIZE]);
extern RemoteInfo chassis_remote_ctrl;
/* Watch 中查看最近一帧 CAN1 0x310 的原始数据，包含遥控解析拒绝的报文。 */
extern volatile uint8_t can1_remote_raw[BOARD_CAN_FRAME_SIZE];
/* 复制上板遥控快照到调用者缓冲区，并在副本上标记超时。 */
void remote_chassis_snapshot(RemoteInfo *snapshot);
/* 复制上板 Yaw 目标和反馈，供同一控制周期使用。 */
void can_yaw_input_snapshot(YawInput *snapshot);
void can_send_yaw_enable(void);
/* 10 ms 周期发布就绪状态；状态变化或有重锁请求时立即发送。 */
void can_send_yaw_status(uint8_t sequence, bool ready);
/* 10 ms 周期向上板转发 Yaw 电机位置。 */
void can_send_yaw_motor_data(void);
void can_send_yaw_output(float torque_nm, bool retry_enable, uint32_t now_ms, uint32_t *last_enable_ms);
void can_send_chassis_output(bool enabled);

typedef struct
{
    SupercapFeedback feedback; /* 最近一次通过字段检查的电容反馈。 */
    uint8_t raw[SUPERCAP_FRAME_SIZE]; /* 最近一帧符合 CAN 格式的 0x211 原始字节。 */
    uint32_t frame_count; /* 进入负载解码的电容反馈帧累计数，包含字段被拒绝的帧。 */
    uint32_t rejected_count; /* 通过 CAN 帧格式检查，但负载字段无效。 */
    uint32_t last_rx_ms; /* 最近有效反馈的接收时刻，ms。 */
    bool received; /* 曾收到有效反馈；不代表当前在线。 */
    bool online; /* 已收到有效反馈且未超时。 */
} SupercapRxStatus;

typedef struct
{
    uint16_t power_limit_w; /* 最近入队的功率上限，W。 */
    uint8_t buffer_energy_j; /* 最近入队的缓冲能量，J。 */
    SupercapBufferSource buffer_source; /* 最近入队的缓冲能量来源选择。 */
    bool dcdc_enable; /* 最近入队的 DC/DC 使能指令，不代表电容已执行。 */
    uint32_t last_queued_ms; /* 最近成功入 CAN 发送队列的时间，ms。 */
    bool queued; /* 曾成功入队，不代表收到设备应答。 */
} SupercapTxStatus;

typedef struct
{
    bool dcdc_requested; /* 默认开启，可在 Watch 中手动关闭。 */
    bool referee_online; /* 裁判系统数据是否可用于生成电容指令。 */
    SupercapTxStatus tx; /* 最近一次成功入队的 0x210。 */
    SupercapRxStatus rx; /* 最近一次有效的 0x211 与在线状态。 */
} SupercapCommunication;

extern volatile SupercapCommunication supercap;
void can_supercap_feedback_receive(const uint8_t data[SUPERCAP_FRAME_SIZE]);
void can_supercap_status_snapshot(SupercapRxStatus *snapshot);
void can_send_supercap_output(void);

#ifdef __cplusplus
}
#endif

#endif
