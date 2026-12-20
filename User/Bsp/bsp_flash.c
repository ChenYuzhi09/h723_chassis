/* 模块职责：封装 MC02 / STM32H723 主 Flash 的 ECC 检查、读、扇区擦除及编程。
 * 只处理地址、长度和硬件约束；参数分区、记录格式、版本及提交顺序由上层管理。
 * 不主动保存任何业务数据，单次操作忙时立即失败，调用方按需安排重试。 */
#include "bsp_flash.h"
#include "main.h"
#include <string.h>

/* STORAGE_BASE 与 dm_mc02.ld/.sct 同步，具体业务分区由上层管理。 */
#define FLASH_CRC_BLOCK_BYTES 128U
static volatile bool flash_busy;

static bool flash_begin(void)
{
    /* 只在抢占检查/占用标志时短暂关中断；HAL 等待期间保留时基中断。 */
    if (__get_IPSR() != 0U)
    {
        return false;
    }
    const uint32_t primask = __get_PRIMASK();
    if (primask != 0U)
    {
        return false;
    }
    __disable_irq();
    const bool available = !flash_busy;
    if (available)
    {
        flash_busy = true;
    }
    __set_PRIMASK(primask);
    return available;
}

static void flash_end(void)
{
    __DMB();
    flash_busy = false;
}

static bool flash_range_valid(uint32_t address, uint32_t length, uint32_t first)
{
    /* 先限定起点，再用减法比较长度，避免 address + length 溢出绕过检查。 */
    return address >= first && address < BSP_FLASH_END && length > 0U
           && length <= BSP_FLASH_END - address;
}

static void invalidate_range(uint32_t address, uint32_t length)
{
    /* Cortex-M7 D-Cache 按整行失效，避免擦写后仍读取旧的缓存数据。 */
    const uint32_t first = address & ~(BSP_FLASH_WORD_BYTES - 1U);
    const uint32_t end =
        (address + length + BSP_FLASH_WORD_BYTES - 1U) & ~(BSP_FLASH_WORD_BYTES - 1U);
    __DSB();
    SCB_InvalidateDCache_by_Addr((uint32_t *) first, (int32_t) (end - first));
    __DSB();
    __ISB();
}

BspFlashReadStatus bsp_flash_read(uint32_t address, void *data, uint32_t length)
{
    if (data == NULL || !flash_range_valid(address, length, BSP_FLASH_BASE) || !flash_begin())
    {
        return BSP_FLASH_READ_IO_ERROR;
    }
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        flash_end();
        return BSP_FLASH_READ_IO_ERROR;
    }

    FLASH_CRCInitTypeDef scan = {
        .TypeCRC      = FLASH_CRC_ADDR,
        .BurstSize    = FLASH_CRC_BURST_SIZE_4,
        .Bank         = FLASH_BANK_1,
        .CRCStartAddr = address & ~(FLASH_CRC_BLOCK_BYTES - 1U),
        .CRCEndAddr   = (address + length - 1U) | (FLASH_CRC_BLOCK_BYTES - 1U),
    };
    /* 此 CRC 仅用于先触发控制器 ECC 检查，不代替业务记录自己的 CRC 校验。 */
    uint32_t unused_crc;
    __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_ALL_ERRORS_BANK1);
    /* 控制器扫描先于 CPU 读取；损坏的 ECC word 不进入 memcpy。 */
    const HAL_StatusTypeDef status    = HAL_FLASHEx_ComputeCRC(&scan, &unused_crc);
    const bool              ecc_error = __HAL_FLASH_GET_FLAG_BANK1(FLASH_FLAG_DBECCERR_BANK1)
                                        || __HAL_FLASH_GET_FLAG_BANK1(FLASH_FLAG_SNECCERR_BANK1);
    __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_ALL_ERRORS_BANK1);
    const bool locked = HAL_FLASH_Lock() == HAL_OK;
    if (!locked)
    {
        flash_end();
        return BSP_FLASH_READ_IO_ERROR;
    }
    if (ecc_error)
    {
        flash_end();
        return BSP_FLASH_READ_BAD_DATA;
    }
    if (status != HAL_OK)
    {
        flash_end();
        return BSP_FLASH_READ_IO_ERROR;
    }
    invalidate_range(address, length);
    memcpy(data, (const void *) address, length);
    flash_end();
    return BSP_FLASH_READ_OK;
}

bool bsp_flash_erase_sector(uint32_t address)
{
    if (!flash_range_valid(address, BSP_FLASH_SECTOR_BYTES, BSP_FLASH_STORAGE_BASE)
        || (address - BSP_FLASH_BASE) % BSP_FLASH_SECTOR_BYTES != 0U || !flash_begin())
    {
        return false;
    }
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        flash_end();
        return false;
    }
    __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_ALL_ERRORS_BANK1);
    FLASH_EraseInitTypeDef erase = {
        .TypeErase    = FLASH_TYPEERASE_SECTORS,
        .Banks        = FLASH_BANK_1,
        .Sector       = (address - BSP_FLASH_BASE) / BSP_FLASH_SECTOR_BYTES,
        .NbSectors    = 1U,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,
    };
    uint32_t   sector_error = UINT32_MAX;
    const bool ok           = HAL_FLASHEx_Erase(&erase, &sector_error) == HAL_OK;
    const bool locked       = HAL_FLASH_Lock() == HAL_OK;
    invalidate_range(address, BSP_FLASH_SECTOR_BYTES);
    flash_end();
    return ok && locked;
}

bool bsp_flash_program(uint32_t address, const void *data, uint32_t length)
{
    if (data == NULL || !flash_range_valid(address, length, BSP_FLASH_STORAGE_BASE)
        || address % BSP_FLASH_WORD_BYTES != 0U || length % BSP_FLASH_WORD_BYTES != 0U
        || !flash_begin())
    {
        return false;
    }
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        flash_end();
        return false;
    }
    __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_ALL_ERRORS_BANK1);
    bool ok = true;
    for (uint32_t offset = 0; ok && offset < length; offset += BSP_FLASH_WORD_BYTES)
    {
        /* HAL 源地址需 32-bit 对齐；逐 word 复制，避免大数据占用可变长度栈。 */
        uint32_t word[BSP_FLASH_WORD_BYTES / sizeof(uint32_t)];
        memcpy(word, (const uint8_t *) data + offset, sizeof(word));
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, address + offset, (uint32_t) word)
             == HAL_OK;
    }
    const bool locked = HAL_FLASH_Lock() == HAL_OK;
    invalidate_range(address, length);
    flash_end();
    return ok && locked;
}

void bsp_flash_uid(uint32_t uid[3])
{
    if (uid != NULL)
    {
        uid[0] = HAL_GetUIDw0();
        uid[1] = HAL_GetUIDw1();
        uid[2] = HAL_GetUIDw2();
    }
}
