/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Remote_Control.c
  * @brief          : remote_control interfaces functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "config.h"

#ifdef __cplusplus
extern "C"
{
#endif/* Exported defines -----------------------------------------------------------*/

#define DJI_DBUS_FRAME_LENGTH  18U
#define AT9S_SBUS_FRAME_LENGTH 25U

#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
#define REMOTE_RX_FRAME_LENGTH AT9S_SBUS_FRAME_LENGTH
#elif REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_DT7_DBUS
#define REMOTE_RX_FRAME_LENGTH DJI_DBUS_FRAME_LENGTH
#else
#error "Remote frame length is not implemented for the selected protocol"
#endif

/**
 * @brief offset of remote control channel data
 */
#define DT7_DBUS_CH_VALUE_OFFSET  1024
#define AT9S_SBUS_CH_VALUE_OFFSET 1024

/* 两种协议分别配置摇杆去中值后的最大幅度。 */
#define DT7_STICK_MAX  660.0f
#define AT9S_STICK_MAX 660.0f	//没测过
#define REMOTE_STICK_DEADBAND 10

/**
 * @brief judgement keyboard set short time
 */
#define KEY_SET_SHORT_TIME 50U
/**
 * @brief judgement keyboard set long time
 */
#define KEY_SET_LONG_TIME 1000U
/**
 * @brief status of keyboard up
 */
#define KEY_UP 0x00U
/**
 * @brief status of keyboard down
 */
#define KEY_DOWN 0x01U

/**
 * @brief MAX speed of mouse speed
 */
#define MOUSE_SPEED_MAX 300U

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 拨杆位置（DT7 的定义，AT9S 解码时换算成同样的值）
 */
#define REMOTE_SWITCH_UP   1U
#define REMOTE_SWITCH_DOWN 2U
#define REMOTE_SWITCH_MID  3U

/**
 * @brief 摇杆
 */
typedef enum
{
    REMOTE_STICK_RIGHT_X = 0,
    REMOTE_STICK_RIGHT_Y,
    REMOTE_STICK_LEFT_X,
    REMOTE_STICK_LEFT_Y,
} RemoteStick;

/**
 * @brief typedef enum that contains the status of the keyboard.
 */
typedef enum
{
    UP,         /*!< up */
    SHORT_DOWN, /*!< short time down */
    DOWN,       /*!< long time down */
    PRESS,      /*!< 0->1 */
    RELAX,      /*!< 1->0 */
    KEY_BOARD_STATUS_NUM,
} KeyBoardStatus;

typedef struct
{
    uint16_t       count;
    KeyBoardStatus status;
    KeyBoardStatus last_status;
    bool           last_key_press;
    bool           key_press;
} KeyBoardInfo;

typedef struct
{
    KeyBoardInfo press_l;
    KeyBoardInfo press_r;
    KeyBoardInfo W;
    KeyBoardInfo S;
    KeyBoardInfo A;
    KeyBoardInfo D;
    KeyBoardInfo SHIFT;
    KeyBoardInfo CTRL;
    KeyBoardInfo Q;
    KeyBoardInfo E;
    KeyBoardInfo R;
    KeyBoardInfo F;
    KeyBoardInfo G;
    KeyBoardInfo Z;
    KeyBoardInfo X;
    KeyBoardInfo C;
    KeyBoardInfo V;
    KeyBoardInfo B;
} RemotePressed;

/**
 * @brief typedef structure that contains the information for the remote control.
 */
typedef struct
{
    /**
	 * @brief structure that contains the information for the lever/Switch.
	 */
    struct
    {
        int16_t ch[5]; /* 归一为去中位后的通道计数；0右横、1右纵、2左横、3左纵、4辅助。 */
        uint8_t s[2]; /* 拨杆编码；DT7 两项依次为左、右，取值见 REMOTE_SWITCH_*。 */
    } dt7_rc;

    struct
    {
        int16_t value[16]; /* AT9S 原始通道解码值，控制入口使用映射后的 ch/s。 */
        int16_t ch[5]; /* 归一为去中位后的通道计数；0右横、1右纵、2左横、3左纵、4辅助。 */
        uint8_t s[5]; /* 拨杆编码；DT7 两项依次为左、右，取值见 REMOTE_SWITCH_*。 */
    } at9s_rc;

    /**
	 * @brief structure that contains the information for the mouse.
	 */
    struct
    {
        int16_t x; /* 鼠标 X 原始增量计数，不是角速度。 */
        int16_t y; /* 鼠标 Y 原始增量计数，不是角速度。 */
        int16_t z; /* 鼠标滚轮原始计数。 */
        uint8_t press_l;
        uint8_t press_r;
    } mouse;

    /**
	 * @brief structure that contains the information for the keyboard.
	 */
    union
    {
        uint16_t v;
        struct
        {
            uint16_t W : 1;
            uint16_t S : 1;
            uint16_t A : 1;
            uint16_t D : 1;
            uint16_t SHIFT : 1;
            uint16_t CTRL : 1;
            uint16_t Q : 1;
            uint16_t E : 1;
            uint16_t R : 1;
            uint16_t F : 1;
            uint16_t G : 1;
            uint16_t Z : 1;
            uint16_t X : 1;
            uint16_t C : 1;
            uint16_t V : 1;
            uint16_t B : 1;
        } set;
    } key;

    bool     rc_lost; /* 遥控丢失标志，快照接口会结合超时更新。 */
    uint8_t  online_cnt; /*!< 兼容旧代码，超时不再依赖计数 */
    bool     received_frame; /* 曾接受完整有效帧；不等于当前仍在线。 */
    uint32_t last_update_ms; /* 最近有效输入样本时刻，ms，板间输入按接收路径维护。 */
    uint32_t loss_count; /*!< 丢失事件累计次数，仅供诊断 */
} RemoteInfo;

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief remote control structure variable
 */
extern RemoteInfo remote_ctrl;

/* mouse Exported defines -----------------------------------------------------*/
#define MOUSE_X_MOVE_SPEED  (remote_ctrl.mouse.x)
#define MOUSE_Y_MOVE_SPEED  (remote_ctrl.mouse.y)
#define MOUSE_Z_MOVE_SPEED  (remote_ctrl.mouse.z)
#define MOUSE_PRESSED_LEFT  (remote_ctrl.mouse.press_l)
#define MOUSE_PRESSED_RIGHT (remote_ctrl.mouse.press_r)

/* KeyBoard Exported defines --------------------------------------------------*/
#define KEY_BOARD_W     (remote_ctrl.key.set.W)
#define KEY_BOARD_S     (remote_ctrl.key.set.S)
#define KEY_BOARD_A     (remote_ctrl.key.set.A)
#define KEY_BOARD_D     (remote_ctrl.key.set.D)
#define KEY_BOARD_SHIFT (remote_ctrl.key.set.SHIFT)
#define KEY_BOARD_CTRL  (remote_ctrl.key.set.CTRL)
#define KEY_BOARD_Q     (remote_ctrl.key.set.Q)
#define KEY_BOARD_E     (remote_ctrl.key.set.E)
#define KEY_BOARD_R     (remote_ctrl.key.set.R)
#define KEY_BOARD_F     (remote_ctrl.key.set.F)
#define KEY_BOARD_G     (remote_ctrl.key.set.G)
#define KEY_BOARD_Z     (remote_ctrl.key.set.Z)
#define KEY_BOARD_X     (remote_ctrl.key.set.X)
#define KEY_BOARD_C     (remote_ctrl.key.set.C)
#define KEY_BOARD_V     (remote_ctrl.key.set.V)
#define KEY_BOARD_B     (remote_ctrl.key.set.B)

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief  Decode one frame using the protocol selected above.
  */
extern bool remote_control_decode(volatile const uint8_t *rx_buf, uint16_t length,
                                  RemoteInfo *remote_ctrl);

/**
  * @brief  Decode an 18-byte DJI DBUS frame.
  */
extern void dt7_dbus_to_rc(volatile const uint8_t *dbus_buf, RemoteInfo *remote_ctrl);

/**
  * @brief  Decode a 25-byte RadioLink AT9S SBUS frame.
  */
extern void at9s_sbus_to_rc(volatile const uint8_t *sbus_buf, RemoteInfo *remote_ctrl);

/* Compatibility entry point; dispatches according to REMOTE_CONTROL_PROTOCOL. */
extern void sbus_to_rc(volatile const uint8_t *sbus_buf, RemoteInfo *remote_ctrl);
/**
  * @brief  Update the offline flag; retain the last valid frame
  */
#define REMOTE_TIMEOUT_MS 200U
extern bool remote_is_online(const RemoteInfo *remote_ctrl);
extern void remote_mark_lost(RemoteInfo *remote_ctrl);
extern void remote_snapshot(const RemoteInfo *source, RemoteInfo *snapshot);
extern void remote_message_monitor(RemoteInfo *remote_ctrl);

/**
  * @brief 两种遥控器（DT7 / AT9S，由 config.h 选择）统一的读法。离线时仍返回最后有效帧的值，在线状态单独读取
  * @retval 摇杆：中位 0，约 ±660；拨杆：REMOTE_SWITCH_UP / MID / DOWN
  */
extern int16_t remote_get_stick(const RemoteInfo *remote_ctrl, RemoteStick stick);
/* 读取摇杆比例：中心死区内为 0，按所选协议归一化并限幅到 -1～1。
 * 无效指针或方向返回 0；与原始值接口一样，不根据在线状态清零。 */
extern float remote_get_stick_normalized(const RemoteInfo *remote_ctrl, RemoteStick stick);
/* 拨轮比例 -1～1；DT7 ch[4]，AT9S 沿用解码的 SBUS CH10。离线保留末值。 */
extern float remote_get_wheel_normalized(const RemoteInfo *remote_ctrl);
extern uint8_t remote_get_switch(const RemoteInfo *remote_ctrl, uint8_t index);

/**
  * @brief  report the cover status that acrroding the key_R swicthing
  */
extern bool key_r(void);
/**
  * @brief  report the auto aim status that acrroding the mouse right swicthing
  */
extern bool mouse_pressed_right(void);
#ifdef __cplusplus
}
#endif

#endif //REMOTE_CONTROL_H
