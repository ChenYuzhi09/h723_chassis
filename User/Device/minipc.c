#include "minipc.h"
#include "usbd_cdc_if.h"
#include <stddef.h>

#define MINIPC_RX_CAPACITY 512U
static uint8_t           rx_queue[MINIPC_RX_CAPACITY];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint32_t rx_dropped;

uint8_t mini_pc_transmit_info(const uint8_t *buff, uint16_t length)
{
    return CDC_Transmit_HS((uint8_t *) buff, length);
}

void mini_pc_recvive_info(uint8_t *buff, const uint32_t *length)
{
    if (buff == NULL || length == NULL)
    {
        return;
    }
    uint16_t head = rx_head;
    for (uint32_t i = 0; i < *length; i++)
    {
        if ((uint16_t) (head - rx_tail) >= MINIPC_RX_CAPACITY)
        {
            rx_dropped += *length - i; /* 队列满时丢弃新字节，保留已经排队的数据。 */
            break;
        }
        rx_queue[head % MINIPC_RX_CAPACITY] = buff[i];
        head++;
    }
    __DMB();
    rx_head = head;
}

uint16_t mini_pc_read(uint8_t *buff, uint16_t capacity)
{
    if (buff == NULL)
    {
        return 0;
    }
    uint16_t tail      = rx_tail;
    uint16_t available = (uint16_t) (rx_head - tail);
    __DMB();
    uint16_t count = available < capacity ? available : capacity;
    for (uint16_t i = 0; i < count; i++)
    {
        buff[i] = rx_queue[(uint16_t) (tail + i) % MINIPC_RX_CAPACITY];
    }
    __DMB();
    rx_tail = (uint16_t) (tail + count);
    return count;
}

uint32_t mini_pc_rx_dropped_bytes(void)
{
    return rx_dropped;
}
