#ifndef MOCK_IMU_FLASH_H
#define MOCK_IMU_FLASH_H
#include "bsp_flash.h"
#define MOCK_IMU_RECORD_BYTES 128U
extern unsigned char mock_slots[2][MOCK_IMU_RECORD_BYTES];
extern BspFlashReadStatus mock_read_status[2];
extern uint32_t mock_flash_uid[3];
extern int mock_write_bytes;
extern unsigned mock_writes;
extern bool mock_corrupt_write;
extern void (*mock_before_write)(void);
void mock_flash_reset(void);
#endif
