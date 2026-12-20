#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "spi.h"
#include "bmi088.h"
#include "config.h"

SPI_HandleTypeDef hspi2;
static uint8_t accel_regs[256], gyro_regs[256];
static unsigned selected, byte_index, sample_delays;
static uint8_t address;
static bool reading, fail_spi;
static const char *scenario;

void BMI088_ACCEL_NS_L(void) { selected=1; byte_index=0; }
void BMI088_ACCEL_NS_H(void) { selected=0; }
void BMI088_GYRO_NS_L(void) { selected=2; byte_index=0; }
void BMI088_GYRO_NS_H(void) { selected=0; }
void delay_us(uint32_t n) { UNUSED(n); }

static void set_axis(uint8_t *regs, unsigned base, unsigned axis, int16_t raw)
{
    regs[base + axis * 2] = (uint8_t)raw;
    regs[base + axis * 2 + 1] = (uint8_t)((uint16_t)raw >> 8);
}

static void sample(void)
{
    int raw[3] = {3, -4, 8};
    if (!strcmp(scenario,"moving") || (!strcmp(scenario,"restart") && sample_delays<200)) raw[0]=1000;
    if (!strcmp(scenario,"noise")) raw[0]=sample_delays%2 ? 15 : -15;
    for (unsigned i=0;i<3;i++) set_axis(gyro_regs,BMI088_GYRO_X_L,i,(int16_t)raw[i]);
    set_axis(accel_regs,BMI088_ACCEL_XOUT_L,0,0);
    set_axis(accel_regs,BMI088_ACCEL_XOUT_L,1,0);
    set_axis(accel_regs,BMI088_ACCEL_XOUT_L,2,5416);
    if (!strcmp(scenario,"no_gravity")) set_axis(accel_regs,BMI088_ACCEL_XOUT_L,2,0);
    if (!strcmp(scenario,"accel_noise")) set_axis(accel_regs,BMI088_ACCEL_XOUT_L,0,sample_delays%2 ? 200 : -200);
    if (!strcmp(scenario,"spi_failure") && sample_delays>=100) fail_spi=true;
}

void delay_ms(uint32_t n)
{
    if (n==1) { sample_delays++; sample(); }
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h,uint8_t *tx,uint8_t *rx,uint16_t n,uint32_t timeout)
{
    UNUSED(h); assert(n==1 && timeout==2 && selected!=0);
    if (fail_spi) return HAL_TIMEOUT;
    uint8_t *regs=selected==1 ? accel_regs : gyro_regs;
    *rx=0;
    if (byte_index==0) { address=*tx & 0x7F; reading=(*tx & 0x80)!=0; }
    else if (!reading) regs[address+byte_index-1]=*tx;
    else if (byte_index >= (selected==1 ? 2U : 1U)) *rx=regs[address+byte_index-(selected==1 ? 2U : 1U)];
    byte_index++; return HAL_OK;
}

int main(int argc, char **argv)
{
    assert(argc==2); scenario=argv[1];
    accel_regs[BMI088_ACCEL_CHIP_ID]=BMI088_ACCEL_CHIP_ID_VALUE;
    gyro_regs[BMI088_GYRO_CHIP_ID]=BMI088_GYRO_CHIP_ID_VALUE;
    sample();
    bmi088_init();
    bool success=!strcmp(scenario,"still") || !strcmp(scenario,"restart");
    if (success) {
        assert(bmi088_info.init_status==BMI088_NO_ERROR && bmi088_info.offsets_init);
        assert(bmi088_info.calibration_samples==IMU_CALIBRATION_SAMPLES);
        assert(fabsf(bmi088_info.offsets_gyro_x-3*BMI088_GYRO_2000_SEN)<1e-6f);
        assert(fabsf(bmi088_info.offsets_gyro_y+4*BMI088_GYRO_2000_SEN)<1e-6f);
        assert(fabsf(bmi088_info.offsets_gyro_z-8*BMI088_GYRO_2000_SEN)<1e-6f);
        assert(bmi088_info_update(&bmi088_info));
        for(unsigned i=0;i<3;i++) assert(fabsf(bmi088_info.gyro[i])<1e-6f);
        if (!strcmp(scenario,"restart")) assert(sample_delays>=IMU_CALIBRATION_SAMPLES+199U);
    } else {
        assert(!bmi088_info.offsets_init);
        assert(bmi088_info.init_status==(!strcmp(scenario,"spi_failure") ? BMI088_NO_SENSOR : BMI088_CALIBRATION_FAILED));
        assert(!bmi088_info_update(&bmi088_info));
    }
    printf("Gyro calibration: %s passed (%u sample intervals)\n",scenario,sample_delays);
    return 0;
}
