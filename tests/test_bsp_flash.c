#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "stubs/flash/main.h"
#include "bsp_flash.h"

unsigned test_flash_flags,test_isr,test_flash_primask;
static unsigned char flash_bytes[BSP_FLASH_END-BSP_FLASH_BASE];
static unsigned unlock_calls,lock_calls,crc_calls,erase_calls,program_calls,read_copies,cache_calls;
static unsigned scan_flags,last_scan_start,last_scan_end,last_cache_address,last_cache_length;
static bool unlock_fail,lock_fail,crc_fail,erase_fail,reenter;
static int program_fail=-1;
static unsigned char *program_source;
static uint32_t program_addresses[16];
static void *test_memcpy(void *dst,const void *src,size_t size)
{
    uintptr_t address=(uintptr_t)src;
    if(address>=BSP_FLASH_BASE && address<BSP_FLASH_END)
    {
        assert(address+size<=BSP_FLASH_END && crc_calls>0 && !scan_flags && !crc_fail);
        read_copies++;return memcpy(dst,flash_bytes+address-BSP_FLASH_BASE,size);
    }
    if(size==BSP_FLASH_WORD_BYTES)program_source=dst;
    return memcpy(dst,src,size);
}
#define memcpy test_memcpy
#include "../User/Bsp/bsp_flash.c"
#undef memcpy

HAL_StatusTypeDef HAL_FLASH_Unlock(void) { unlock_calls++;return unlock_fail?HAL_ERROR:HAL_OK; }
HAL_StatusTypeDef HAL_FLASH_Lock(void) { lock_calls++;return lock_fail?HAL_ERROR:HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_ComputeCRC(FLASH_CRCInitTypeDef *p,uint32_t *out)
{
    assert(p->Bank==1 && p->TypeCRC==FLASH_CRC_ADDR && p->BurstSize==FLASH_CRC_BURST_SIZE_4);
    assert(p->CRCStartAddr>=BSP_FLASH_BASE && p->CRCEndAddr<BSP_FLASH_END);
    assert((p->CRCStartAddr&127)==0 && (p->CRCEndAddr&127)==127);
    assert(p->CRCEndAddr>=p->CRCStartAddr && test_flash_flags==0);
    if(reenter)
    {
        unsigned before=unlock_calls;unsigned char data[32]={0};
        assert(bsp_flash_read(BSP_FLASH_BASE,data,1)==BSP_FLASH_READ_IO_ERROR);
        assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE));
        assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,32));
        assert(unlock_calls==before);
    }
    last_scan_start=p->CRCStartAddr;last_scan_end=p->CRCEndAddr;
    crc_calls++;test_flash_flags|=scan_flags;*out=0;return crc_fail?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *p,uint32_t *error)
{
    assert(p->TypeErase==FLASH_TYPEERASE_SECTORS && p->Banks==1 && p->NbSectors==1);
    assert((p->Sector==6 || p->Sector==7) && p->VoltageRange==FLASH_VOLTAGE_RANGE_3);
    assert(test_flash_flags==0);erase_calls++;*error=0xFFFFFFFF;
    if(erase_fail)return HAL_ERROR;
    memset(flash_bytes+p->Sector*BSP_FLASH_SECTOR_BYTES,0xFF,BSP_FLASH_SECTOR_BYTES);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type,uint32_t address,uint32_t source)
{
    assert(type==FLASH_TYPEPROGRAM_FLASHWORD && (address&31)==0);
    assert(address>=BSP_FLASH_STORAGE_BASE && address+32<=BSP_FLASH_END);
    assert(source==(uint32_t)(uintptr_t)program_source && (source&3)==0);
    assert(program_calls<16);program_addresses[program_calls++]=address;
    if((int)program_calls==program_fail)return HAL_ERROR;
    memcpy(flash_bytes+address-BSP_FLASH_BASE,program_source,32);return HAL_OK;
}
void SCB_InvalidateDCache_by_Addr(uint32_t *address,int32_t length)
{
    uintptr_t value=(uintptr_t)address;
    assert(value>=BSP_FLASH_BASE && value+(unsigned)length<=BSP_FLASH_END);
    assert((value&31)==0 && length>0 && (length&31)==0);
    last_cache_address=(unsigned)value;last_cache_length=(unsigned)length;cache_calls++;
}
uint32_t HAL_GetUIDw0(void) { return 1; }
uint32_t HAL_GetUIDw1(void) { return 2; }
uint32_t HAL_GetUIDw2(void) { return 3; }
static void reset(void)
{
    assert(!flash_busy && !test_flash_primask);
    memset(flash_bytes,0xFF,sizeof(flash_bytes));test_flash_flags=15;test_isr=0;
    unlock_calls=lock_calls=crc_calls=erase_calls=program_calls=read_copies=cache_calls=0;
    scan_flags=0;unlock_fail=lock_fail=crc_fail=erase_fail=reenter=false;program_fail=-1;
}
int main(void)
{
    unsigned char out[128],data[129];for(unsigned i=0;i<129;i++)data[i]=(unsigned char)i;
    reset();assert(bsp_flash_read(BSP_FLASH_STORAGE_BASE,out,128)==BSP_FLASH_READ_OK);
    assert(read_copies==1 && crc_calls==1 && cache_calls==1 && lock_calls==1);
    reset();assert(bsp_flash_read(BSP_FLASH_BASE+127,out,2)==BSP_FLASH_READ_OK);
    assert(last_scan_start==BSP_FLASH_BASE && last_scan_end==BSP_FLASH_BASE+255);
    assert(last_cache_address==BSP_FLASH_BASE+96 && last_cache_length==64);
    reset();assert(bsp_flash_read(BSP_FLASH_END-1,out,1)==BSP_FLASH_READ_OK);
    assert(last_scan_end==BSP_FLASH_END-1);
    for(unsigned flag=1;flag<=2;flag++)
    {
        reset();memset(out,99,128);scan_flags=flag;
        assert(bsp_flash_read(BSP_FLASH_STORAGE_BASE,out,128)==BSP_FLASH_READ_BAD_DATA);
        assert(read_copies==0 && out[0]==99 && test_flash_flags==0 && lock_calls==1);
    }
    reset();crc_fail=true;assert(bsp_flash_read(BSP_FLASH_BASE,out,128)==BSP_FLASH_READ_IO_ERROR);
    assert(read_copies==0 && lock_calls==1);
    reset();unlock_fail=true;assert(bsp_flash_read(BSP_FLASH_BASE,out,128)==BSP_FLASH_READ_IO_ERROR);
    assert(crc_calls==0 && lock_calls==0);
    reset();lock_fail=true;assert(bsp_flash_read(BSP_FLASH_BASE,out,128)==BSP_FLASH_READ_IO_ERROR);
    assert(read_copies==0);
    reset();reenter=true;assert(bsp_flash_read(BSP_FLASH_BASE,out,1)==BSP_FLASH_READ_OK);
    assert(!flash_busy && !test_flash_primask);

    reset();memset(flash_bytes,0x55,sizeof(flash_bytes));
    assert(bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE));
    assert(erase_calls==1 && lock_calls==1 && cache_calls==1 && last_cache_length==BSP_FLASH_SECTOR_BYTES);
    assert(flash_bytes[BSP_FLASH_STORAGE_BASE-BSP_FLASH_BASE]==255);
    assert(flash_bytes[BSP_FLASH_STORAGE_BASE-BSP_FLASH_BASE+BSP_FLASH_SECTOR_BYTES-1]==255);
    assert(flash_bytes[0]==0x55 && flash_bytes[BSP_FLASH_END-BSP_FLASH_BASE-1]==0x55);
    reset();assert(bsp_flash_program(BSP_FLASH_STORAGE_BASE+32,data+1,96));
    assert(program_calls==3 && erase_calls==0 && lock_calls==1 && cache_calls==1);
    for(unsigned i=0;i<3;i++)assert(program_addresses[i]==BSP_FLASH_STORAGE_BASE+32+i*32);
    assert(memcmp(flash_bytes+BSP_FLASH_STORAGE_BASE-BSP_FLASH_BASE+32,data+1,96)==0);
    reset();assert(bsp_flash_program(BSP_FLASH_END-32,data,32));
    for(int fail=1;fail<=3;fail++)
    {
        reset();program_fail=fail;assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,96));
        assert(program_calls==(unsigned)fail && lock_calls==1 && cache_calls==1 && !flash_busy);
    }
    reset();erase_fail=true;assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE));
    assert(!program_calls && lock_calls==1 && !flash_busy);
    reset();unlock_fail=true;assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE));assert(!erase_calls);
    assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,32));assert(!program_calls && !flash_busy);
    reset();lock_fail=true;assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,32));assert(lock_calls==1);
    assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE));assert(!flash_busy);

    reset();test_isr=1;assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,32));
    assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE));
    assert(bsp_flash_read(BSP_FLASH_BASE,out,1)==BSP_FLASH_READ_IO_ERROR && !unlock_calls);
    reset();test_flash_primask=1;assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE));
    assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,32));
    assert(bsp_flash_read(BSP_FLASH_BASE,out,1)==BSP_FLASH_READ_IO_ERROR && !unlock_calls);
    test_flash_primask=0;
    reset();assert(!bsp_flash_erase_sector(BSP_FLASH_BASE));
    assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE-32));
    assert(!bsp_flash_erase_sector(BSP_FLASH_STORAGE_BASE+32));
    assert(!bsp_flash_erase_sector(BSP_FLASH_END));
    assert(!bsp_flash_program(BSP_FLASH_BASE,data,32));
    assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE+1,data,32));
    assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,1));
    assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,0));
    assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,NULL,32));
    assert(!bsp_flash_program(BSP_FLASH_END-32,data,64));
    assert(!bsp_flash_program(BSP_FLASH_STORAGE_BASE,data,UINT32_MAX));
    assert(bsp_flash_read(BSP_FLASH_BASE-1,out,1)==BSP_FLASH_READ_IO_ERROR);
    assert(bsp_flash_read(BSP_FLASH_END,out,1)==BSP_FLASH_READ_IO_ERROR);
    assert(bsp_flash_read(BSP_FLASH_END-1,out,2)==BSP_FLASH_READ_IO_ERROR);
    assert(bsp_flash_read(BSP_FLASH_BASE,out,UINT32_MAX)==BSP_FLASH_READ_IO_ERROR);
    assert(bsp_flash_read(BSP_FLASH_BASE,out,0)==BSP_FLASH_READ_IO_ERROR);
    assert(bsp_flash_read(BSP_FLASH_BASE,NULL,1)==BSP_FLASH_READ_IO_ERROR && !unlock_calls);
    uint32_t uid[3];bsp_flash_uid(uid);bsp_flash_uid(NULL);assert(uid[0]==1 && uid[1]==2 && uid[2]==3);
    puts("PASS: generic read/erase/program, ECC, byte reads, alignment/overflow bounds, application protection, busy/ISR guards");
    return 0;
}
