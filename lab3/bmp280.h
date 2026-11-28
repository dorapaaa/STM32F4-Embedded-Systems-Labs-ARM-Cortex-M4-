#ifndef BMP280_H_
#define BMP280_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BMP280_I2C_ADDR_PRIM       0x76u
#define BMP280_I2C_ADDR_SEC        0x77u
#define BMP280_CHIP_ID_VALUE       0x58u
#define BMP280_DEFAULT_P0_HPA      1013.25f

/* Negative values are errors, 0 is OK. */
typedef enum
{
    BMP280_OK              = 0,
    BMP280_E_NULL         = -1,
    BMP280_E_COMM         = -2,
    BMP280_E_BAD_ID       = -3,
    BMP280_E_TIMEOUT      = -4,
    BMP280_E_INVALID_ARG  = -5
} BMP280_Status;

typedef enum
{
    BMP280_BUS_I2C = 0,
    BMP280_BUS_SPI = 1
} BMP280_Bus;

/* Values match ctrl_meas.mode[1:0]. */
typedef enum
{
    BMP280_MODE_SLEEP  = 0x00,
    BMP280_MODE_FORCED = 0x01,
    BMP280_MODE_NORMAL = 0x03
} BMP280_SensorMode;

/* Assignment-level operating mode. */
typedef enum
{
    BMP280_RUN_ACTIVE_NORMAL = 0,
    BMP280_RUN_ECO_FORCED    = 1
} BMP280_RunMode;

/* Values match osrs_t/osrs_p fields. */
typedef enum
{
    BMP280_OSRS_SKIP = 0,
    BMP280_OSRS_X1   = 1,
    BMP280_OSRS_X2   = 2,
    BMP280_OSRS_X4   = 3,
    BMP280_OSRS_X8   = 4,
    BMP280_OSRS_X16  = 5
} BMP280_Oversampling;

/* Values match config.filter[2:0]. */
typedef enum
{
    BMP280_FILTER_OFF = 0,
    BMP280_FILTER_X2  = 1,
    BMP280_FILTER_X4  = 2,
    BMP280_FILTER_X8  = 3,
    BMP280_FILTER_X16 = 4
} BMP280_Filter;

/* Values match config.t_sb[2:0]. */
typedef enum
{
    BMP280_TSB_0_5_MS  = 0,
    BMP280_TSB_62_5_MS = 1,
    BMP280_TSB_125_MS  = 2,
    BMP280_TSB_250_MS  = 3,
    BMP280_TSB_500_MS  = 4,
    BMP280_TSB_1000_MS = 5,
    BMP280_TSB_2000_MS = 6,
    BMP280_TSB_4000_MS = 7
} BMP280_StandbyTime;

/*
 * Raw board-level I2C callbacks.
 *
 * These are intentionally NOT BMP280-register-aware.
 * The BMP280 driver handles register addressing internally.
 *
 * dev_addr is the 7-bit BMP280 address: 0x76 or 0x77, not shifted.
 * Return 0 on success, non-zero on failure/timeout.
 */
typedef int8_t (*BMP280_I2C_WriteFn)(uint8_t dev_addr, const uint8_t *data, uint16_t len);

typedef int8_t (*BMP280_I2C_ReadFn)(uint8_t dev_addr, uint8_t *data, uint16_t len);

/*
 * Raw board-level SPI callbacks.
 *
 * spi_transfer must clock len bytes. tx points to bytes to send.
 * rx may be NULL when received data is not needed.
 * The BMP280 driver handles CS and BMP280 SPI read/write bits internally.
 */
typedef int8_t (*BMP280_SPI_TransferFn)(const uint8_t *tx, uint8_t *rx, uint16_t len);

typedef void (*BMP280_SPI_CsFn)(void);
typedef void (*BMP280_DelayMsFn)(uint32_t ms);

typedef struct
{
    BMP280_Bus bus;
    uint8_t i2c_addr;              /* 0x76 or 0x77. Ignored for SPI. */

    BMP280_I2C_WriteFn    i2c_write;
    BMP280_I2C_ReadFn     i2c_read;

    BMP280_SPI_TransferFn spi_transfer;
    BMP280_SPI_CsFn       spi_cs_low;
    BMP280_SPI_CsFn       spi_cs_high;

    BMP280_DelayMsFn      delay_ms;
} BMP280_Config;

typedef struct
{
    BMP280_Config cfg;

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
    int32_t  t_fine;

    BMP280_Oversampling osrs_t;
    BMP280_Oversampling osrs_p;
    BMP280_Filter       filter;
    BMP280_StandbyTime  standby;
    BMP280_RunMode      run_mode;
} BMP280_Handle;

/* Minimal API needed by the assignment. */
BMP280_Status bmp280_init(BMP280_Handle *dev, const BMP280_Config *cfg);
BMP280_Status bmp280_set_active_mode(BMP280_Handle *dev);
BMP280_Status bmp280_set_eco_mode(BMP280_Handle *dev);
BMP280_Status bmp280_set_iir_filter(BMP280_Handle *dev, uint8_t enable);
BMP280_Status bmp280_read(BMP280_Handle *dev, float *temperature_c, float *pressure_hpa);
float bmp280_altitude_m(float pressure_hpa, float p0_hpa);

/* Optional fixed-point read: temperature in 0.01 degC, pressure in Pa. */
BMP280_Status bmp280_read_fixed(BMP280_Handle *dev, int32_t *temperature_centi_c, uint32_t *pressure_pa);

#ifdef __cplusplus
}
#endif

#endif /* BMP280_H_ */
