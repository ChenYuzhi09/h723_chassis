#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "mock_imu_flash.h"
#include "../User/Device/imu_calibration_store.c"

static const float first[3]={0.004f,-0.003f,0.002f};
static const float second[3]={0.003f,-0.002f,0.001f};
static void loaded(const float expected[3])
{
    float result[3]={99,99,99};assert(imu_calibration_store_load(result));
    assert(memcmp(result,expected,sizeof(result))==0);
}
static void rejected(void)
{
    float result[3]={99,99,99};assert(!imu_calibration_store_load(result));
    assert(result[0]==99 && result[1]==99 && result[2]==99);
}
static void replace_record(unsigned slot,ImuStoredCalibration *record)
{
    record->crc=record_crc(record);memcpy(mock_slots[slot],record,sizeof(*record));
}
int main(int argc,char **argv)
{
    mock_flash_reset();rejected();assert(!imu_calibration_store_load(NULL));
    assert(imu_calibration_store_save(first,40));loaded(first);assert(mock_writes==1);
    assert(imu_calibration_store_save(second,39.75f));loaded(second);
    unsigned char backup[sizeof(mock_slots)];memcpy(backup,mock_slots,sizeof(backup));
    for(unsigned byte=0;byte<96;byte++)
    {
        for(unsigned bit=0;bit<8;bit++)
        {
            memcpy(mock_slots,backup,sizeof(backup));mock_slots[1][byte]^=(1U<<bit);
            loaded(first);
        }
    }
    memcpy(mock_slots,backup,sizeof(backup));
    mock_read_status[1]=BSP_FLASH_READ_BAD_DATA;loaded(first);
    mock_read_status[1]=BSP_FLASH_READ_IO_ERROR;rejected();
    unsigned writes=mock_writes;assert(!imu_calibration_store_save(first,40) && mock_writes==writes);

    /* Every possible interrupted byte position keeps the previously committed slot. */
    for(int cut=0;cut<96;cut++)
    {
        mock_flash_reset();assert(imu_calibration_store_save(first,40));
        mock_write_bytes=cut;assert(!imu_calibration_store_save(second,40));loaded(first);
    }
    mock_flash_reset();assert(imu_calibration_store_save(first,40));
    mock_corrupt_write=true;assert(!imu_calibration_store_save(second,40));loaded(first);
    mock_flash_reset();assert(imu_calibration_store_save(first,40));
    ImuStoredCalibration record;memcpy(&record,mock_slots[0],sizeof(record));
    ImuStoredCalibration bad=record;bad.uid[0]^=1;replace_record(0,&bad);rejected();
    bad=record;bad.version++;replace_record(0,&bad);rejected();
    bad=record;bad.profile++;replace_record(0,&bad);rejected();
    bad=record;bad.offset[1]=NAN;replace_record(0,&bad);rejected();
    bad=record;bad.offset[1]=0.051f;replace_record(0,&bad);rejected();
    bad=record;bad.temperature_c=39;replace_record(0,&bad);rejected();

    mock_flash_reset();writes=mock_writes;
    const float nan[3]={0,NAN,0}, inf[3]={0,0,INFINITY}, too_large[3]={0.051f,0,0};
    assert(!imu_calibration_store_save(NULL,40));assert(!imu_calibration_store_save(nan,40));
    assert(!imu_calibration_store_save(inf,40));assert(!imu_calibration_store_save(too_large,40));
    assert(!imu_calibration_store_save(first,NAN));assert(!imu_calibration_store_save(first,39));
    assert(mock_writes==writes);

    /* Generation wrap still selects the newly committed zero generation. */
    assert(imu_calibration_store_save(first,40));memcpy(&record,mock_slots[0],sizeof(record));
    record.generation=UINT32_MAX;
    for(unsigned i=0;i<8;i++)record.commit[i]=IMU_STORE_COMMIT ^ record.generation ^ i;
    replace_record(0,&record);assert(imu_calibration_store_save(second,40));loaded(second);
    memcpy(&record,mock_slots[1],sizeof(record));assert(record.generation==0);
    if(argc>1)
    {
        /* Optional real-board snapshot written before the generic-BSP refactor. */
        mock_flash_reset();FILE *snapshot=fopen(argv[1],"rb");assert(snapshot);
        assert(fread(mock_slots[0],1,MOCK_IMU_RECORD_BYTES,snapshot)==MOCK_IMU_RECORD_BYTES);
        fclose(snapshot);memcpy(&record,mock_slots[0],sizeof(record));
        memcpy(mock_flash_uid,record.uid,sizeof(mock_flash_uid));
        const float legacy_offset[3]={-0.0020927118603140116f,0.0015745324781164527f,-0.004514060448855162f};
        loaded(legacy_offset);puts("PASS: pre-refactor real-board Flash record loads without migration");
    }
    puts("PASS: dual-slot recovery, 768 corruptions, 96 torn writes, ECC/IO, UID/profile, invalid inputs and sequence wrap");
    return 0;
}
