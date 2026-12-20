#ifndef BSP_FLASH_H
#define BSP_FLASH_H

/* MC02 内部 Flash 原语；目前写区为末尾两个扇区，须与两份链接脚本一致。
 * 新业务使用前先分配独立分区；现有 IMU 占用扇区 6/7，不能随意共用擦除单元。 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define BSP_FLASH_BASE         0x08000000U
#define BSP_FLASH_END          0x08100000U
#define BSP_FLASH_STORAGE_BASE 0x080C0000U
#define BSP_FLASH_SECTOR_BYTES 0x00020000U
#define BSP_FLASH_WORD_BYTES   32U

typedef enum
{
    BSP_FLASH_READ_OK,
    BSP_FLASH_READ_BAD_DATA,
    BSP_FLASH_READ_IO_ERROR,
} BspFlashReadStatus;

/* 阻塞接口，不可在 ISR 或关中断时调用。单次调用互斥（忙时返回失败），
 * 分区及跨调用事务由上层管理。
 * 读范围可为主 Flash 内任意非空字节区间；先扫描覆盖它的 128-byte 块，
 * data 须指向至少 length 字节的可写缓冲区。
 * ECC/IO/参数失败均不修改输出；相邻同块 ECC 错误也会拒绝读取。 */
BspFlashReadStatus bsp_flash_read(uint32_t address, void *data, uint32_t length);

/* 只允许操作 STORAGE_BASE..END 的预留区，防止擦写应用固件。
 * address 必须为扇区起点；单 Bank 擦写可能暂停 Flash 中的代码执行，
 * 上层需在停机维护时调用，并预先关闭需持续控制的加热等输出。 */
bool bsp_flash_erase_sector(uint32_t address);

/* 不自动擦除。address 和 length 必须为 32-byte 整数倍、length 非零。
 * data 至少有 length 字节，允许未对齐的 RAM 源；只写已擦除的 word，
 * 单次失败可能已有部分 word 写入，上层负责提交标记和掉电恢复。 */
bool bsp_flash_program(uint32_t address, const void *data, uint32_t length);

/* 获取本 MCU 的 96-bit UID，供业务层绑定参数所属主控；uid==NULL 时无操作。 */
void bsp_flash_uid(uint32_t uid[3]);

#ifdef __cplusplus
}
#endif

#endif
