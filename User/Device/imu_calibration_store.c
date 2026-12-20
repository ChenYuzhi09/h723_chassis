/* 模块职责：把一组 IMU 热态零偏编码成可恢复的双槽持久记录。
 * 本层拥有槽地址、MCU UID/配置兼容性、CRC 和最后写入提交标记的顺序；
 * bsp_flash 只负责硬件操作。读取不标定，保存不负责判断整车是否已经停机。 */
#include "imu_calibration_store.h"
#include "bsp_flash.h"
#include "config.h"
#include "bmi088.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define IMU_STORE_MAGIC   0x494D5543U
#define IMU_STORE_VERSION 1U
#define IMU_STORE_COMMIT  0x53415645U
/* IMU 业务分区与记录格式由本层管理，BSP 只接收字节地址和长度。 */
#define IMU_STORE_BASE         0x080C0000U
#define IMU_STORE_SLOT_COUNT   2U
#define IMU_STORE_RECORD_BYTES 128U
/* 包括带宽、量程及标定流程版本；改变标定定义时递增高位版本。 */
#define IMU_STORE_PROFILE (0x00010000U | (BMI088_GYRO_2000 << 8U) | IMU_GYRO_BANDWIDTH_CONFIG)

typedef struct
{
    /* 前两个 Flash word 保存参数，第三个保存提交标记；格式变更须更新版本。 */
    uint32_t magic, version, generation, profile;
    uint32_t uid[3];
    float    offset[3];
    float    temperature_c;
    uint32_t reserved[4];
    uint32_t crc;
    uint32_t commit[8];
    uint32_t padding[8];
} ImuStoredCalibration;

_Static_assert(sizeof(ImuStoredCalibration) == IMU_STORE_RECORD_BYTES, "Flash record size");
_Static_assert(offsetof(ImuStoredCalibration, commit) == 64U, "Commit word alignment");
_Static_assert(IMU_STORE_BASE >= BSP_FLASH_STORAGE_BASE
                   && IMU_STORE_BASE + IMU_STORE_SLOT_COUNT * BSP_FLASH_SECTOR_BYTES
                          <= BSP_FLASH_END,
               "IMU partition must fit reserved Flash");

static uint32_t store_address(uint32_t slot)
{
    return IMU_STORE_BASE + slot * BSP_FLASH_SECTOR_BYTES;
}

static uint32_t record_crc(const ImuStoredCalibration *record)
{
    const uint8_t *bytes = (const uint8_t *) record;
    uint32_t       crc   = UINT32_MAX;
    for (size_t i = 0; i < offsetof(ImuStoredCalibration, crc); i++)
    {
        crc ^= bytes[i];
        for (uint8_t bit = 0; bit < 8U; bit++)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) != 0U ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

static bool offsets_valid(const float offset[3])
{
    if (offset == NULL)
    {
        return false;
    }
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        if (!isfinite(offset[axis]) || fabsf(offset[axis]) > IMU_CALIBRATION_MAX_GYRO_RAD_S)
        {
            return false;
        }
    }
    return true;
}

static bool record_valid(const ImuStoredCalibration *record)
{
    uint32_t uid[3];
    bsp_flash_uid(uid);
    if (record->magic != IMU_STORE_MAGIC || record->version != IMU_STORE_VERSION
        || record->profile != IMU_STORE_PROFILE || memcmp(uid, record->uid, sizeof(uid)) != 0
        || !offsets_valid(record->offset) || !isfinite(record->temperature_c)
        || fabsf(record->temperature_c - 40.0f) > IMU_CALIBRATION_TEMP_TOLERANCE_C
        || record->crc != record_crc(record))
    {
        return false;
    }
    for (uint8_t word = 0; word < 8U; word++)
    {
        if (record->commit[word] != (IMU_STORE_COMMIT ^ record->generation ^ word))
        {
            return false;
        }
    }
    return true;
}

/* 返回最新有效槽；任何非数据损坏的 IO 失败都禁止继续擦写。 */
static bool read_records(ImuStoredCalibration records[2], int *latest)
{
    *latest = -1;
    for (uint32_t slot = 0; slot < IMU_STORE_SLOT_COUNT; slot++)
    {
        BspFlashReadStatus status =
            bsp_flash_read(store_address(slot), &records[slot], sizeof(records[slot]));
        if (status == BSP_FLASH_READ_IO_ERROR)
        {
            return false;
        }
        if (status != BSP_FLASH_READ_OK || !record_valid(&records[slot]))
        {
            continue;
        }
        const uint32_t delta =
            *latest < 0 ? 1U : records[slot].generation - records[*latest].generation;
        if (delta != 0U && delta < 0x80000000U)
        {
            *latest = (int) slot;
        }
    }
    return true;
}

bool imu_calibration_store_load(float offset[3])
{
    if (offset == NULL)
    {
        return false;
    }
    ImuStoredCalibration records[2];
    int                  latest;
    if (!read_records(records, &latest) || latest < 0)
    {
        return false;
    }
    memcpy(offset, records[latest].offset, sizeof(records[latest].offset));
    return true;
}

bool imu_calibration_store_save(const float offset[3], float temperature_c)
{
    if (!offsets_valid(offset) || !isfinite(temperature_c)
        || fabsf(temperature_c - 40.0f) > IMU_CALIBRATION_TEMP_TOLERANCE_C)
    {
        return false;
    }
    ImuStoredCalibration records[2];
    int                  latest;
    if (!read_records(records, &latest))
    {
        return false;
    }
    const uint32_t slot = latest < 0 ? 0U : 1U - (uint32_t) latest;
    /* 只覆盖非最新槽，保留上一次有效记录供保存中断后的启动恢复。 */
    ImuStoredCalibration next = { 0 };
    next.magic                = IMU_STORE_MAGIC;
    next.version              = IMU_STORE_VERSION;
    next.generation           = latest < 0 ? 1U : records[latest].generation + 1U;
    next.profile              = IMU_STORE_PROFILE;
    bsp_flash_uid(next.uid);
    memcpy(next.offset, offset, sizeof(next.offset));
    next.temperature_c = temperature_c;
    next.crc           = record_crc(&next);
    for (uint8_t word = 0; word < 8U; word++)
    {
        next.commit[word] = IMU_STORE_COMMIT ^ next.generation ^ word;
    }
    memset(next.padding, 0xFF, sizeof(next.padding));
    const uint32_t address = store_address(slot);
    /* 上层明确先写数据、最后写提交标记，BSP 不认识 IMU 记录或槽号。 */
    if (!bsp_flash_erase_sector(address)
        || !bsp_flash_program(address, &next, offsetof(ImuStoredCalibration, commit))
        || !bsp_flash_program(address + offsetof(ImuStoredCalibration, commit), next.commit,
                              sizeof(next.commit)))
    {
        return false;
    }
    ImuStoredCalibration verify;
    return bsp_flash_read(address, &verify, sizeof(verify)) == BSP_FLASH_READ_OK
           && record_valid(&verify) && memcmp(&next, &verify, sizeof(next)) == 0;
}
