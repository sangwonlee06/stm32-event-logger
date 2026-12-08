/*
  ***************************************************************************************************************
  ***************************************************************************************************************
  ***************************************************************************************************************

  File:		  BME280_STM32.c
  Author:     ControllersTech.com
  Updated:    Dec 14, 2021

  ***************************************************************************************************************
  Copyright (C) 2017 ControllersTech.com

  This is a free software under the GNU license, you can redistribute it and/or modify it under the terms
  of the GNU General Public License version 3 as published by the Free Software Foundation.
  This software library is shared with public for educational purposes, without WARRANTY and Author is not liable for any damages caused directly
  or indirectly by this software, read more about this on the GNU General Public License.

  ***************************************************************************************************************
*/

#include "BME280_STM32.h"

static int TrimRead(void);
static int BMEReadRaw(void);
static int32_t BME280_compensate_T_int32(int32_t adc_T);
#if SUPPORT_64BIT
static uint32_t BME280_compensate_P_int64(int32_t adc_P);
#elif SUPPORT_32BIT
static uint32_t BME280_compensate_P_int32(int32_t adc_P);
#endif
static uint32_t bme280_compensate_H_int32(int32_t adc_H);

static int32_t tRaw, pRaw, hRaw;

static uint16_t dig_T1, dig_P1, dig_H1, dig_H3;
static int16_t dig_T2, dig_T3;
static int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
static int16_t dig_H2, dig_H4, dig_H5, dig_H6;

static int32_t t_fine;
static uint8_t chipID;

#define BME_TIMEOUT_MS 25U

static HAL_StatusTypeDef BmeRead(
    uint8_t reg,
    uint8_t *data,
    uint16_t n)
{
    return HAL_I2C_Mem_Read(
        &BME280_I2C,
        BME280_ADDRESS,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        n,
        BME_TIMEOUT_MS
    );
}

static HAL_StatusTypeDef BmeWrite(
    uint8_t reg,
    uint8_t data)
{
    return HAL_I2C_Mem_Write(
        &BME280_I2C,
        BME280_ADDRESS,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        BME_TIMEOUT_MS
    );
}

int BME280_Config (uint8_t osrs_t, uint8_t osrs_p, uint8_t osrs_h, uint8_t mode, uint8_t t_sb, uint8_t filter)
{
	uint8_t check;

	// Check sensor identity
	if (BmeRead(ID_REG, &chipID, 1) != HAL_OK ||
	    chipID != 0x60)
	{
	    return 9;
	}

	// Software reset
	if (BmeWrite(RESET_REG, 0xB6) != HAL_OK)
	{
	    return 2;
	}

	HAL_Delay(5);

	// Check whether calibration data is ready
	if (BmeRead(STATUS_REG, &check, 1) != HAL_OK ||
	    (check & 1U))
	{
	    return 10;
	}

	// Read calibration coefficients
	if (TrimRead() != 0 || dig_P1 == 0)
	{
	    return 1;
	}

	uint8_t cfg = (t_sb << 5) | (filter << 2);

	uint8_t meas = (osrs_t << 5) |
	               (osrs_p << 2) |
	               mode;

	// Humidity configuration
	if (BmeWrite(CTRL_HUM_REG, osrs_h) != HAL_OK)
	    return 3;

	if (BmeRead(CTRL_HUM_REG, &check, 1) != HAL_OK ||
	    check != osrs_h)
	    return 4;

	// Filter and standby configuration
	if (BmeWrite(CONFIG_REG, cfg) != HAL_OK)
	    return 5;

	if (BmeRead(CONFIG_REG, &check, 1) != HAL_OK ||
	    check != cfg)
	    return 6;

	// Measurement configuration
	if (BmeWrite(CTRL_MEAS_REG, meas) != HAL_OK)
	    return 7;

	if (BmeRead(CTRL_MEAS_REG, &check, 1) != HAL_OK ||
	    check != meas)
	    return 8;

	return 0;
}

/* To be used when doing the force measurement
 * the Device need to be put in forced mode every time the measurement is needed
 */
void BME280_WakeUP(void)
{
	uint8_t datatowrite = 0;

	// first read the register
	HAL_I2C_Mem_Read(&BME280_I2C, BME280_ADDRESS, CTRL_MEAS_REG, 1, &datatowrite, 1, 1000);

	// modify the data with the forced mode
	datatowrite = datatowrite | MODE_FORCED;

	// write the new data to the register
	HAL_I2C_Mem_Write(&BME280_I2C, BME280_ADDRESS, CTRL_MEAS_REG, 1, &datatowrite, 1, 1000);

	HAL_Delay (100);
}

int BME280_Measure(float *temperature,
                   float *pressure,
                   float *humidity)
{
    int result = BMEReadRaw();

    if (result != 0)
    {
        return result;
    }

    /* Pressure and humidity compensation both depend on t_fine. */
    float t = BME280_compensate_T_int32(tRaw) / 100.0f;

#if SUPPORT_64BIT
    float p = BME280_compensate_P_int64(pRaw) / 256.0f;
#else
    float p = BME280_compensate_P_int32(pRaw);
#endif

    float h = bme280_compensate_H_int32(hRaw) / 1024.0f;

    if (p <= 0.0f)
    {
        return 13;
    }

    *temperature = t;
    *pressure = p;
    *humidity = h;

    return 0;
}

/* Read the factory calibration coefficients from nonvolatile memory. */
static int TrimRead(void)
{
	uint8_t trimdata[32];

	// Temperature and pressure calibration
	if (BmeRead(0x88, trimdata, 24) != HAL_OK)
	{
	    return 1;
	}

	// Humidity calibration coefficient H1
	if (BmeRead(0xA1, trimdata + 24, 1) != HAL_OK)
	{
	    return 1;
	}

	// Remaining humidity calibration coefficients
	if (BmeRead(0xE1, trimdata + 25, 7) != HAL_OK)
	{
	    return 2;
	}

	// Temperature coefficients
	dig_T1 = (uint16_t)(trimdata[1] << 8 | trimdata[0]);
	dig_T2 = (int16_t)(trimdata[3] << 8 | trimdata[2]);
	dig_T3 = (int16_t)(trimdata[5] << 8 | trimdata[4]);

	// Pressure coefficients
	dig_P1 = (uint16_t)(trimdata[7] << 8 | trimdata[6]);
	dig_P2 = (int16_t)(trimdata[9] << 8 | trimdata[8]);
	dig_P3 = (int16_t)(trimdata[11] << 8 | trimdata[10]);
	dig_P4 = (int16_t)(trimdata[13] << 8 | trimdata[12]);
	dig_P5 = (int16_t)(trimdata[15] << 8 | trimdata[14]);
	dig_P6 = (int16_t)(trimdata[17] << 8 | trimdata[16]);
	dig_P7 = (int16_t)(trimdata[19] << 8 | trimdata[18]);
	dig_P8 = (int16_t)(trimdata[21] << 8 | trimdata[20]);
	dig_P9 = (int16_t)(trimdata[23] << 8 | trimdata[22]);

	// Humidity coefficients
	dig_H1 = trimdata[24];
	dig_H2 = (int16_t)(trimdata[26] << 8 | trimdata[25]);
	dig_H3 = trimdata[27];
	dig_H4 = (int16_t)((int8_t)trimdata[28] * 16 + (trimdata[29] & 0x0F));
	dig_H5 = (int16_t)((int8_t)trimdata[30] * 16 + (trimdata[29] >> 4));
	dig_H6 = (int8_t)trimdata[31];

	return 0; //Success
}

static int BMEReadRaw(void)
{
    uint8_t data[8];

    // Verify communication and sensor identity
    if (BmeRead(ID_REG, &chipID, 1) != HAL_OK ||
        chipID != 0x60)
    {
        return 9;
    }

    // Read all eight measurement registers
    if (BmeRead(PRESS_MSB_REG, data,
                sizeof(data)) != HAL_OK)
    {
        return 11;
    }

    // Extract raw measurements
    pRaw = (data[0] << 12) |
           (data[1] << 4) |
           (data[2] >> 4);

    tRaw = (data[3] << 12) |
           (data[4] << 4) |
           (data[5] >> 4);

    hRaw = (data[6] << 8) |
           data[7];

    // Reject unavailable measurements
    if (tRaw == 0x80000 ||
        pRaw == 0x80000 ||
        hRaw == 0x8000)
    {
        return 12;
    }

    return 0;
}

/************* COMPENSATION CALCULATION AS PER DATASHEET (page 25) **************************/

/* Returns temperature in DegC, resolution is 0.01 DegC. Output value of “5123” equals 51.23 DegC.
   t_fine carries fine temperature as global value
*/
static int32_t BME280_compensate_T_int32(int32_t adc_T)
{
	int32_t var1, var2, T;
	var1 = ((((adc_T>>3) - ((int32_t)dig_T1<<1))) * ((int32_t)dig_T2)) >> 11;
	var2 = (((((adc_T>>4) - ((int32_t)dig_T1)) * ((adc_T>>4) - ((int32_t)dig_T1)))>> 12) *((int32_t)dig_T3)) >> 14;
	t_fine = var1 + var2;
	T = (t_fine * 5 + 128) >> 8;
	return T;
}

#if SUPPORT_64BIT
/* Returns pressure in Pa as unsigned 32 bit integer in Q24.8 format (24 integer bits and 8 fractional bits).
   Output value of “24674867” represents 24674867/256 = 96386.2 Pa = 963.862 hPa
*/
static uint32_t BME280_compensate_P_int64(int32_t adc_P)
{
	int64_t var1, var2, p;
	var1 = ((int64_t)t_fine) - 128000;
	var2 = var1 * var1 * (int64_t)dig_P6;
	var2 = var2 + ((var1*(int64_t)dig_P5)<<17);
	var2 = var2 + (((int64_t)dig_P4)<<35);
	var1 = ((var1 * var1 * (int64_t)dig_P3)>>8) + ((var1 * (int64_t)dig_P2)<<12);
	var1 = (((((int64_t)1)<<47)+var1))*((int64_t)dig_P1)>>33;
	if (var1 == 0)
	{
		return 0; // avoid exception caused by division by zero
	}
	p = 1048576-adc_P;
	p = (((p<<31)-var2)*3125)/var1;
	var1 = (((int64_t)dig_P9) * (p>>13) * (p>>13)) >> 25;
	var2 = (((int64_t)dig_P8) * p) >> 19;
	p = ((p + var1 + var2) >> 8) + (((int64_t)dig_P7)<<4);
	return (uint32_t)p;
}

#elif SUPPORT_32BIT
// Returns pressure in Pa as unsigned 32 bit integer. Output value of “96386” equals 96386 Pa = 963.86 hPa
static uint32_t BME280_compensate_P_int32(int32_t adc_P)
{
	int32_t var1, var2;
	uint32_t p;
	var1 = (((int32_t)t_fine)>>1) - (int32_t)64000;
	var2 = (((var1>>2) * (var1>>2)) >> 11 ) * ((int32_t)dig_P6);
	var2 = var2 + ((var1*((int32_t)dig_P5))<<1);
	var2 = (var2>>2)+(((int32_t)dig_P4)<<16);
	var1 = (((dig_P3 * (((var1>>2) * (var1>>2)) >> 13 )) >> 3) + ((((int32_t)dig_P2) *var1)>>1))>>18;
	var1 =((((32768+var1))*((int32_t)dig_P1))>>15);
	if (var1 == 0)
	{
		return 0; // avoid exception caused by division by zero
	}
	p = (((uint32_t)(((int32_t)1048576)-adc_P)-(var2>>12)))*3125;
	if (p < 0x80000000)
	{
		p = (p << 1) / ((uint32_t)var1);
	}
	else
	{
		p = (p / (uint32_t)var1) * 2;
	}
	var1 = (((int32_t)dig_P9) * ((int32_t)(((p>>3) * (p>>3))>>13)))>>12;
	var2 = (((int32_t)(p>>2)) * ((int32_t)dig_P8))>>13;
	p = (uint32_t)((int32_t)p + ((var1 + var2 + dig_P7) >> 4));
	return p;
}
#endif

/* Returns humidity in %RH as unsigned 32 bit integer in Q22.10 format (22 integer and 10 fractional bits).
   Output value of “47445” represents 47445/1024 = 46.333 %RH
*/
static uint32_t bme280_compensate_H_int32(int32_t adc_H)
{
	int32_t v_x1_u32r;
	v_x1_u32r = (t_fine - ((int32_t)76800));
	v_x1_u32r = (((((adc_H << 14) - (((int32_t)dig_H4) * 1048576) - (((int32_t)dig_H5) *\
			v_x1_u32r)) + ((int32_t)16384)) >> 15) * (((((((v_x1_u32r *\
					((int32_t)dig_H6)) >> 10) * (((v_x1_u32r * ((int32_t)dig_H3)) >> 11) +\
							((int32_t)32768))) >> 10) + ((int32_t)2097152)) * ((int32_t)dig_H2) +\
					8192) >> 14));
	v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) *\
			((int32_t)dig_H1)) >> 4));
	v_x1_u32r = (v_x1_u32r < 0 ? 0 : v_x1_u32r);
	v_x1_u32r = (v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r);
	return (uint32_t)(v_x1_u32r>>12);
}
/*********************************************************************************************************/
