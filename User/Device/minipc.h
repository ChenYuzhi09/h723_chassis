#ifndef DEVICE_MINIPC_H
#define DEVICE_MINIPC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* 返回 USB 状态：0 成功，1 忙，2 失败（未枚举、空指针或长度超限）。
 * 单次最多 APP_TX_DATA_SIZE 字节，数据在返回前复制到 USB 自有缓冲区。 */
uint8_t mini_pc_transmit_info(const uint8_t *buff, uint16_t length);

/* USB 中断写入，单个任务通过 mini_pc_read() 取出原始字节流。 */
void     mini_pc_recvive_info(uint8_t *buff, const uint32_t *length);
uint16_t mini_pc_read(uint8_t *buff, uint16_t capacity);
uint32_t mini_pc_rx_dropped_bytes(void);

#ifdef __cplusplus
}
#endif

#endif
