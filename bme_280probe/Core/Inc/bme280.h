/*
 * bme280.h
 *
 *  Created on: Jul 30, 2025
 *      Author: mubasher
 */

#ifndef BME280_H_
#define BME280_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define BME280_I2C_ADDRESS_0   0x76
#define BME280_I2C_ADDRESS_1   0x77
#define BME280_DEFAULT_ADDR    BME280_I2C_ADDRESS_0

#define BME280_CHIP_ID         0x60

typedef enum {
    BME280_OSRS_OFF = 0,
    BME280_OSRS_1   = 1,
    BME280_OSRS_2   = 2,
    BME280_OSRS_4   = 3,
    BME280_OSRS_8   = 4,
    BME280_OSRS_16  = 5
} bme280_oversample_t;

typedef enum {
    BME280_MODE_SLEEP = 0,
    BME280_MODE_FORCED = 1,
    BME280_MODE_NORMAL = 3
} bme280_mode_t;

typedef enum {
    BME280_FILTER_OFF = 0,
    BME280_FILTER_2   = 1,
    BME280_FILTER_4   = 2,
    BME280_FILTER_8   = 3,
    BME280_FILTER_16  = 4
} bme280_filter_t;

typedef enum {
    BME280_STANDBY_0_5_MS = 0,
    BME280_STANDBY_62_5_MS = 1,
    BME280_STANDBY_125_MS = 2,
    BME280_STANDBY_250_MS = 3,
    BME280_STANDBY_500_MS = 4,
    BME280_STANDBY_1000_MS = 5,
    BME280_STANDBY_10_MS = 6,
    BME280_STANDBY_20_MS = 7
} bme280_standby_t;

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;
} bme280_calib_data;

typedef struct {
    float temperature;
    float pressure;
    float humidity;
} bme280_data;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t            address;
    bme280_calib_data  calib;
    int32_t            t_fine;
} bme280_t;

// ----- Configuration and operation -----
bool bme280_init(bme280_t *dev, I2C_HandleTypeDef *hi2c, uint8_t i2caddr);
bool bme280_check_id(bme280_t *dev);
bool bme280_configure(bme280_t *dev,
                      bme280_oversample_t osrs_t,
                      bme280_oversample_t osrs_p,
                      bme280_oversample_t osrs_h,
                      bme280_mode_t mode,
                      bme280_filter_t filter,
                      bme280_standby_t standby);

// ----- Data reading -----
bool bme280_read_all(bme280_t *dev, bme280_data *out);

// ----- Altitude helpers -----
float bme280_calculate_altitude(float pressure, float sea_level_hpa);

#endif
