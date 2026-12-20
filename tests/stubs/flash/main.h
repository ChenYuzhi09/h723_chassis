#ifndef FLASH_TEST_MAIN_H
#define FLASH_TEST_MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK,HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t TypeCRC,BurstSize,Bank,Sector,NbSectors,CRCStartAddr,CRCEndAddr; } FLASH_CRCInitTypeDef;
typedef struct { uint32_t TypeErase,Banks,Sector,NbSectors,VoltageRange; } FLASH_EraseInitTypeDef;
#define FLASH_CRC_ADDR 0
#define FLASH_CRC_BURST_SIZE_4 0
#define FLASH_BANK_1 1
#define FLASH_FLAG_DBECCERR_BANK1 1
#define FLASH_FLAG_SNECCERR_BANK1 2
#define FLASH_FLAG_ALL_ERRORS_BANK1 15
#define FLASH_TYPEERASE_SECTORS 1
#define FLASH_VOLTAGE_RANGE_3 3
#define FLASH_TYPEPROGRAM_FLASHWORD 1
extern unsigned test_flash_flags,test_isr,test_flash_primask;
#define __HAL_FLASH_GET_FLAG_BANK1(flag) ((test_flash_flags & (flag)) == (flag))
#define __HAL_FLASH_CLEAR_FLAG_BANK1(flag) (test_flash_flags &= ~(flag))
static inline unsigned __get_IPSR(void) { return test_isr; }
static inline unsigned __get_PRIMASK(void) { return test_flash_primask; }
static inline void __disable_irq(void) { test_flash_primask=1; }
static inline void __set_PRIMASK(unsigned value) { test_flash_primask=value; }
static inline void __DMB(void) {}
static inline void __DSB(void) {}
static inline void __ISB(void) {}
void SCB_InvalidateDCache_by_Addr(uint32_t *,int32_t);
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASHEx_ComputeCRC(FLASH_CRCInitTypeDef *,uint32_t *);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *,uint32_t *);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t,uint32_t,uint32_t);
uint32_t HAL_GetUIDw0(void);
uint32_t HAL_GetUIDw1(void);
uint32_t HAL_GetUIDw2(void);
#endif
