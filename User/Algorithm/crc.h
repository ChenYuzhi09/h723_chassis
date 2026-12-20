/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : crc.h
  * @brief          : crc check 
  * @author         : GrassFan Wang
  * @date           : 2023/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef CRC_H
#define CRC_H

#include "stdint.h"
#include "stdbool.h"

#ifdef __cplusplus
extern "C"
{
#endif

extern uint8_t get_crc8_check_sum(unsigned char *pch_message, unsigned int dw_length,
                                  unsigned char uc_crc8);

extern bool verify_crc8_check_sum(unsigned char *pch_message, unsigned int dw_length);

extern void append_crc8_check_sum(unsigned char *pch_message, unsigned int dw_length);

extern uint16_t get_crc16_check_sum(uint8_t *pch_message, uint32_t dw_length, uint16_t w_crc);

extern bool verify_crc16_check_sum(uint8_t *pch_message, uint32_t dw_length);

extern void append_crc16_check_sum(uint8_t *pch_message, uint32_t dw_length);
#ifdef __cplusplus
}
#endif

#endif
