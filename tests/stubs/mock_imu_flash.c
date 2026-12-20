#include "mock_imu_flash.h"
#include <assert.h>
#include <string.h>
unsigned char mock_slots[2][MOCK_IMU_RECORD_BYTES];
BspFlashReadStatus mock_read_status[2];
uint32_t mock_flash_uid[3];
int mock_write_bytes = 96;
unsigned mock_writes;
bool mock_corrupt_write;
void (*mock_before_write)(void);
void mock_flash_reset(void)
{
    memset(mock_slots, 0xFF, sizeof(mock_slots));
    memset(mock_read_status, 0, sizeof(mock_read_status));
    mock_write_bytes=96; mock_writes=0; mock_corrupt_write=false; mock_before_write=NULL;
    mock_flash_uid[0]=0x01234567;mock_flash_uid[1]=0x89ABCDEF;mock_flash_uid[2]=0xDEADBEEF;
}
BspFlashReadStatus bsp_flash_read(uint32_t address,void *out,uint32_t length)
{
    assert(address>=BSP_FLASH_STORAGE_BASE);
    unsigned slot=(address-BSP_FLASH_STORAGE_BASE)/BSP_FLASH_SECTOR_BYTES;
    assert(slot<2 && out && length==MOCK_IMU_RECORD_BYTES);
    assert(address==BSP_FLASH_STORAGE_BASE+slot*BSP_FLASH_SECTOR_BYTES);
    if(mock_read_status[slot] == BSP_FLASH_READ_OK)memcpy(out,mock_slots[slot],length);
    return mock_read_status[slot];
}
bool bsp_flash_erase_sector(uint32_t address)
{
    unsigned slot=(address-BSP_FLASH_STORAGE_BASE)/BSP_FLASH_SECTOR_BYTES;
    assert(slot<2 && address==BSP_FLASH_STORAGE_BASE+slot*BSP_FLASH_SECTOR_BYTES);
    if(mock_before_write)mock_before_write();
    mock_writes++;
    memset(mock_slots[slot],0xFF,MOCK_IMU_RECORD_BYTES);
    return true;
}
bool bsp_flash_program(uint32_t address,const void *data,uint32_t length)
{
    unsigned slot=(address-BSP_FLASH_STORAGE_BASE)/BSP_FLASH_SECTOR_BYTES;
    unsigned offset=(address-BSP_FLASH_STORAGE_BASE)%BSP_FLASH_SECTOR_BYTES;
    assert(slot<2 && data && ((offset==0 && length==64) || (offset==64 && length==32)));
    assert(mock_write_bytes>=0 && mock_write_bytes<=96);
    unsigned count=(unsigned)mock_write_bytes>offset?(unsigned)mock_write_bytes-offset:0;
    if(count>length)count=length;
    memcpy(mock_slots[slot]+offset,data,count);
    if(mock_corrupt_write && offset==0)mock_slots[slot][28]^=0x40;
    return count==length;
}
void bsp_flash_uid(uint32_t uid[3])
{
    memcpy(uid,mock_flash_uid,sizeof(mock_flash_uid));
}
