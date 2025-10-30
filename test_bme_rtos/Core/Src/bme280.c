/*
 * bme280.c
 *
 *  Created on: Jul 30, 2025
 *      Author: mubasher
 */


#include "bme280.h"
#include <string.h>
#include <math.h>

#define REG_CHIPID      0xD0
#define REG_RESET       0xE0
#define REG_CTRL_HUM    0xF2
#define REG_STATUS      0xF3
#define REG_CTRL_MEAS   0xF4
#define REG_CONFIG      0xF5
#define REG_PRESS_MSB   0xF7
#define REG_TEMP_MSB    0xFA
#define REG_HUM_MSB     0xFD

static bool bme280_read_calib(bme280_t *dev);

static HAL_StatusTypeDef i2c_read_mem(bme280_t *dev, uint8_t reg, uint8_t *buf, uint16_t len) {
    return HAL_I2C_Mem_Read(dev->hi2c, (dev->address << 1), reg, 1, buf, len, HAL_MAX_DELAY);
}
static HAL_StatusTypeDef i2c_write(bme280_t *dev, uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(dev->hi2c, (dev->address << 1), reg, 1, &value, 1, HAL_MAX_DELAY);
}

bool bme280_check_id(bme280_t *dev) {
    uint8_t id = 0;
    return (i2c_read_mem(dev, REG_CHIPID, &id, 1) == HAL_OK && id == BME280_CHIP_ID);
}

bool bme280_init(bme280_t *dev, I2C_HandleTypeDef *hi2c, uint8_t i2caddr) {
    dev->hi2c   = hi2c;
    dev->address = i2caddr;
    dev->t_fine = 0;
    if (!bme280_check_id(dev)) return false;
    // Reset device
    i2c_write(dev, REG_RESET, 0xB6);
    HAL_Delay(5);
    // Read calibration
    return bme280_read_calib(dev);
}

bool bme280_configure(bme280_t *dev,
                      bme280_oversample_t osrs_t,
                      bme280_oversample_t osrs_p,
                      bme280_oversample_t osrs_h,
                      bme280_mode_t mode,
                      bme280_filter_t filter,
                      bme280_standby_t standby)
{
    // First, set humidity ctrl register (must set before ctrl_meas)
    if (i2c_write(dev, REG_CTRL_HUM, osrs_h) != HAL_OK) return false;
    // Config filter and standby (only written in sleep mode, but normal mode is fine directly after reset)
    uint8_t config = ((standby & 0x07) << 5) | ((filter & 0x07) << 2);
    if (i2c_write(dev, REG_CONFIG, config) != HAL_OK) return false;
    // Measurement control register: temp, pressure, and mode
    uint8_t ctrl_meas = ((osrs_t & 0x07) << 5) | ((osrs_p & 0x07) << 2) | (mode & 0x03);
    if (i2c_write(dev, REG_CTRL_MEAS, ctrl_meas) != HAL_OK) return false;
    return true;
}

bool bme280_read_all(bme280_t *dev, bme280_data *out)
{
    uint8_t raw[8];
    // Pressure, temp, humidity: 8 bytes from 0xF7
    if (i2c_read_mem(dev, REG_PRESS_MSB, raw, 8) != HAL_OK) return false;

    int32_t adc_p = ((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((raw[2] >> 4) & 0x0F);
    int32_t adc_t = ((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((raw[5] >> 4) & 0x0F);
    int32_t adc_h = ((uint32_t)raw[6] << 8)  | ((uint32_t)raw[7]);

    // ---- Temperature compensation (as per datasheet/Adafruit) ----
    int32_t var1, var2, t_fine;
    var1 = ((((adc_t >> 3) - ((int32_t)dev->calib.dig_T1 << 1)))
        * ((int32_t)dev->calib.dig_T2)) >> 11;
    var2 = (((((adc_t >> 4) - ((int32_t)dev->calib.dig_T1))
        * ((adc_t >> 4) - ((int32_t)dev->calib.dig_T1))) >> 12)
        * ((int32_t)dev->calib.dig_T3)) >> 14;
    t_fine = var1 + var2;
    dev->t_fine = t_fine;
    float temp = (t_fine * 5 + 128) >> 8;
    out->temperature = temp / 100.0f;

    // ---- Pressure compensation (as per datasheet/Adafruit) ----
    int64_t var1_p, var2_p, p;
    var1_p = ((int64_t)t_fine) - 128000;
    var2_p = var1_p * var1_p * (int64_t)dev->calib.dig_P6;
    var2_p = var2_p + ((var1_p * (int64_t)dev->calib.dig_P5) << 17);
    var2_p = var2_p + (((int64_t)dev->calib.dig_P4) << 35);
    var1_p = ((var1_p * var1_p * (int64_t)dev->calib.dig_P3) >> 8)
           + ((var1_p * (int64_t)dev->calib.dig_P2) << 12);
    var1_p = (((((int64_t)1) << 47) + var1_p)) * ((int64_t)dev->calib.dig_P1) >> 33;
    if (var1_p == 0) {
        out->pressure = 0;
    } else {
        p = 1048576 - adc_p;
        p = (((p << 31) - var2_p) * 3125) / var1_p;
        var1_p = (((int64_t)dev->calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
        var2_p = (((int64_t)dev->calib.dig_P8) * p) >> 19;
        p = ((p + var1_p + var2_p) >> 8) + (((int64_t)dev->calib.dig_P7) << 4);
        out->pressure = p / 25600.0f; // hPa
    }

    // ---- Humidity compensation (as per datasheet/Adafruit) ----
    int32_t v_x1_u32r;
    v_x1_u32r = t_fine - ((int32_t)76800);
    v_x1_u32r = (((((adc_h << 14) - (((int32_t)dev->calib.dig_H4) << 20)
                 - (((int32_t)dev->calib.dig_H5) * v_x1_u32r)) + 16384) >> 15)
                 * (((((((v_x1_u32r * (int32_t)dev->calib.dig_H6) >> 10)
                 * (((v_x1_u32r * (int32_t)dev->calib.dig_H3) >> 11) + 32768)) >> 10) + 2097152)
                 * (int32_t)dev->calib.dig_H2 + 8192) >> 14));
    v_x1_u32r = v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7)
                   * (int32_t)dev->calib.dig_H1) >> 4);
    v_x1_u32r = v_x1_u32r < 0 ? 0 : v_x1_u32r;
    v_x1_u32r = v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r;
    out->humidity = (float)(v_x1_u32r >> 12) / 1024.0f;
    return true;
}

float bme280_calculate_altitude(float pressure, float sea_level_hpa) {
    // barometric formula
    return 44330.0f * (1.0f - powf(pressure / sea_level_hpa, 0.1903f));
}

// --- Calibration block read ---
static bool bme280_read_calib(bme280_t *dev)
{
    uint8_t calib1[26];
    uint8_t calib2[7];
    if (i2c_read_mem(dev, 0x88, calib1, 26) != HAL_OK) return false;
    if (i2c_read_mem(dev, 0xE1, calib2, 7) != HAL_OK) return false;

    dev->calib.dig_T1 = (uint16_t)(calib1[1] << 8) | calib1[0];
    dev->calib.dig_T2 = (int16_t)(calib1[3] << 8) | calib1[2];
    dev->calib.dig_T3 = (int16_t)(calib1[5] << 8) | calib1[4];

    dev->calib.dig_P1 = (uint16_t)(calib1[7] << 8) | calib1[6];
    dev->calib.dig_P2 = (int16_t)(calib1[9] << 8) | calib1[8];
    dev->calib.dig_P3 = (int16_t)(calib1[11] << 8) | calib1[10];
    dev->calib.dig_P4 = (int16_t)(calib1[13] << 8) | calib1[12];
    dev->calib.dig_P5 = (int16_t)(calib1[15] << 8) | calib1[14];
    dev->calib.dig_P6 = (int16_t)(calib1[17] << 8) | calib1[16];
    dev->calib.dig_P7 = (int16_t)(calib1[19] << 8) | calib1[18];
    dev->calib.dig_P8 = (int16_t)(calib1[21] << 8) | calib1[20];
    dev->calib.dig_P9 = (int16_t)(calib1[23] << 8) | calib1[22];

    dev->calib.dig_H1 = calib1[25];
    dev->calib.dig_H2 = (int16_t)(calib2[1] << 8) | calib2[0];
    dev->calib.dig_H3 = calib2[2];
    dev->calib.dig_H4 = ((int16_t)calib2[3] << 4) | (calib2[4] & 0x0F);
    dev->calib.dig_H5 = ((int16_t)calib2[5] << 4) | (calib2[4] >> 4);
    dev->calib.dig_H6 = (int8_t)calib2[6];
    return true;
}
