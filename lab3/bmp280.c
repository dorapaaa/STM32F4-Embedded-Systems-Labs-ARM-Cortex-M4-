#include "bmp280.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define BMP280_REG_CALIB_START  0x88u
#define BMP280_REG_ID           0xD0u
#define BMP280_REG_RESET        0xE0u
#define BMP280_REG_STATUS       0xF3u
#define BMP280_REG_CTRL_MEAS    0xF4u
#define BMP280_REG_CONFIG       0xF5u
#define BMP280_REG_PRESS_MSB    0xF7u

#define BMP280_RESET_CMD        0xB6u
#define BMP280_STATUS_MEASURING 0x08u
#define BMP280_STATUS_IM_UPDATE 0x01u
#define BMP280_MAX_TRANSFER_LEN 32u

static BMP280_Status bus_read(BMP280_Handle *dev, uint8_t reg, uint8_t *data, uint16_t len)
{
    if ((dev == NULL) || (data == NULL) || (len == 0u))
    {
        return BMP280_E_NULL;
    }

    if (dev->cfg.bus == BMP280_BUS_I2C)
    {
        if ((dev->cfg.i2c_write == NULL) || (dev->cfg.i2c_read == NULL))
        {
            return BMP280_E_NULL;
        }
        
        // BMP280 I2C read: write register address, then read payload bytes.
        if (dev->cfg.i2c_write(dev->cfg.i2c_addr, &reg, 1u) != 0)
        {
            return BMP280_E_COMM;
        }

        if (dev->cfg.i2c_read(dev->cfg.i2c_addr, data, len) != 0)
        {
            return BMP280_E_COMM;
        }

        return BMP280_OK;
    }

    if (dev->cfg.bus == BMP280_BUS_SPI)
    {
        uint8_t tx[BMP280_MAX_TRANSFER_LEN];
        uint8_t rx[BMP280_MAX_TRANSFER_LEN];

        if ((dev->cfg.spi_transfer == NULL) ||
            (dev->cfg.spi_cs_low == NULL) ||
            (dev->cfg.spi_cs_high == NULL))
        {
            return BMP280_E_NULL;
        }

        if (((uint32_t)len + 1u) > BMP280_MAX_TRANSFER_LEN)
        {
            return BMP280_E_INVALID_ARG;
        }

        tx[0] = (uint8_t)(reg | 0x80u);  /* BMP280 SPI read bit. */
        memset(tx + 1, 0xFF, len);
        memset(rx, 0, (size_t)len + 1u);

        dev->cfg.spi_cs_low();
        if (dev->cfg.spi_transfer(tx, rx, (uint16_t)(len + 1u)) != 0)
        {
            dev->cfg.spi_cs_high();
            return BMP280_E_COMM;
        }
        dev->cfg.spi_cs_high();

        memcpy(data, rx + 1, len);
        return BMP280_OK;
    }

    return BMP280_E_INVALID_ARG;
}

static BMP280_Status bus_write(BMP280_Handle *dev, uint8_t reg, const uint8_t *data, uint16_t len)
{
    uint8_t tx[BMP280_MAX_TRANSFER_LEN];

    if ((dev == NULL) || (data == NULL) || (len == 0u))
    {
        return BMP280_E_NULL;
    }

    if (((uint32_t)len + 1u) > BMP280_MAX_TRANSFER_LEN)
    {
        return BMP280_E_INVALID_ARG;
    }

    if (dev->cfg.bus == BMP280_BUS_I2C)
    {
        if (dev->cfg.i2c_write == NULL)
        {
            return BMP280_E_NULL;
        }

        /* BMP280 I2C write: register address followed by payload bytes. */
        tx[0] = reg;
        memcpy(tx + 1, data, len);

        return (dev->cfg.i2c_write(dev->cfg.i2c_addr, tx, (uint16_t)(len + 1u)) == 0) ? BMP280_OK : BMP280_E_COMM;
    }

    if (dev->cfg.bus == BMP280_BUS_SPI)
    {
        if ((dev->cfg.spi_transfer == NULL) ||
            (dev->cfg.spi_cs_low == NULL) ||
            (dev->cfg.spi_cs_high == NULL))
        {
            return BMP280_E_NULL;
        }

        tx[0] = (uint8_t)(reg & 0x7Fu);  /* BMP280 SPI write bit. */
        memcpy(tx + 1, data, len);

        dev->cfg.spi_cs_low();
        if (dev->cfg.spi_transfer(tx, NULL, (uint16_t)(len + 1u)) != 0)
        {
            dev->cfg.spi_cs_high();
            return BMP280_E_COMM;
        }
        dev->cfg.spi_cs_high();

        return BMP280_OK;
    }

    return BMP280_E_INVALID_ARG;
}

static inline BMP280_Status read_u8(BMP280_Handle *dev, uint8_t reg, uint8_t *value)
{
    return bus_read(dev, reg, value, 1u);
}

static inline BMP280_Status write_u8(BMP280_Handle *dev, uint8_t reg, uint8_t value)
{
    return bus_write(dev, reg, &value, 1u);
}

static inline uint16_t u16_le(const uint8_t *b)
{
    return (uint16_t)(((uint16_t)b[1] << 8) | b[0]);
}

static inline int16_t s16_le(const uint8_t *b)
{
    return (int16_t)u16_le(b);
}

static BMP280_Status wait_status_clear(BMP280_Handle *dev, uint8_t mask, uint32_t timeout_ms)
{
    uint8_t status = 0u;

    while (timeout_ms-- > 0u)
    {
        BMP280_Status rslt = read_u8(dev, BMP280_REG_STATUS, &status);

        if (rslt != BMP280_OK)
        {
            return rslt;
        }

        if ((status & mask) == 0u)
        {
            return BMP280_OK;
        }

        if (dev->cfg.delay_ms != NULL)
        {
            dev->cfg.delay_ms(1u);
        }
    }

    return BMP280_E_TIMEOUT;
}

static BMP280_Status read_calibration(BMP280_Handle *dev)
{
    uint8_t c[24];
    BMP280_Status rslt = bus_read(dev, BMP280_REG_CALIB_START, c, (uint16_t)sizeof(c));

    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    dev->dig_T1 = u16_le(&c[0]);
    dev->dig_T2 = s16_le(&c[2]);
    dev->dig_T3 = s16_le(&c[4]);
    dev->dig_P1 = u16_le(&c[6]);
    dev->dig_P2 = s16_le(&c[8]);
    dev->dig_P3 = s16_le(&c[10]);
    dev->dig_P4 = s16_le(&c[12]);
    dev->dig_P5 = s16_le(&c[14]);
    dev->dig_P6 = s16_le(&c[16]);
    dev->dig_P7 = s16_le(&c[18]);
    dev->dig_P8 = s16_le(&c[20]);
    dev->dig_P9 = s16_le(&c[22]);

    /* dig_P1 must not be zero because the pressure formula divides by it. */
    return (dev->dig_P1 == 0u) ? BMP280_E_INVALID_ARG : BMP280_OK;
}

static inline uint8_t make_config(BMP280_Handle *dev)
{
    /* config = t_sb[7:5] | filter[4:2] | spi3w_en[0]. Use 4-wire SPI, so bit0 = 0. */
    return (uint8_t)(((uint8_t)dev->standby << 5) | ((uint8_t)dev->filter << 2));
}

static inline uint8_t make_ctrl_meas(BMP280_Handle *dev, BMP280_SensorMode mode)
{
    /* ctrl_meas = osrs_t[7:5] | osrs_p[4:2] | mode[1:0]. */
    return (uint8_t)(((uint8_t)dev->osrs_t << 5) | ((uint8_t)dev->osrs_p << 2) | (uint8_t)mode);
}

static inline BMP280_Status write_config(BMP280_Handle *dev)
{
    return write_u8(dev, BMP280_REG_CONFIG, make_config(dev));
}

static inline BMP280_Status write_ctrl_meas(BMP280_Handle *dev, BMP280_SensorMode mode)
{
    return write_u8(dev, BMP280_REG_CTRL_MEAS, make_ctrl_meas(dev, mode));
}

static BMP280_Status trigger_forced_and_wait(BMP280_Handle *dev)
{
    BMP280_Status rslt = write_ctrl_meas(dev, BMP280_MODE_FORCED);

    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    /* Ultra-high-resolution max conversion time is 43.2 ms; 100 ms gives margin. */
    return wait_status_clear(dev, BMP280_STATUS_MEASURING, 100u);
}

static int32_t compensate_temperature(BMP280_Handle *dev, int32_t adc_T)
{
    int32_t var1;
    int32_t var2;
    int32_t T;

    // The compensation formula is from the BMP280 datasheet, section 3.11.3.
    var1 = ((((adc_T >> 3) - ((int32_t)dev->dig_T1 << 1))) * ((int32_t)dev->dig_T2)) >> 11;

    var2 = (((((adc_T >> 4) - ((int32_t)dev->dig_T1)) * ((adc_T >> 4) - ((int32_t)dev->dig_T1))) >> 12) * ((int32_t)dev->dig_T3)) >> 14;

    dev->t_fine = var1 + var2;
    T = (dev->t_fine * 5 + 128) >> 8;

    return T; /* 0.01 degC */
}

static uint32_t compensate_pressure_q24_8(BMP280_Handle *dev, int32_t adc_P)
{
    int64_t var1;
    int64_t var2;
    int64_t p;

    // The compensation formula is from the BMP280 datasheet, section 3.11.3.
    var1 = ((int64_t)dev->t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)dev->dig_P6;
    var2 = var2 + ((var1 * (int64_t)dev->dig_P5) << 17);
    var2 = var2 + (((int64_t)dev->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)dev->dig_P3) >> 8) + ((var1 * (int64_t)dev->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1) * ((int64_t)dev->dig_P1)) >> 33;

    if (var1 == 0)
    {
        return 0u;
    }

    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)dev->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)dev->dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)dev->dig_P7) << 4);

    if (p < 0)
    {
        return 0u;
    }

    return (uint32_t)p; /* Pa in Q24.8 */
}

BMP280_Status bmp280_init(BMP280_Handle *dev, const BMP280_Config *cfg)
{
    uint8_t id = 0u;
    BMP280_Status rslt;

    if ((dev == NULL) || (cfg == NULL))
    {
        return BMP280_E_NULL;
    }

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    if (dev->cfg.bus == BMP280_BUS_I2C)
    {
        if ((dev->cfg.i2c_write == NULL) || (dev->cfg.i2c_read == NULL))
        {
            return BMP280_E_NULL;
        }

        if (dev->cfg.i2c_addr == 0u)
        {
            dev->cfg.i2c_addr = BMP280_I2C_ADDR_PRIM;
        }
    }
    else if (dev->cfg.bus == BMP280_BUS_SPI)
    {
        if ((dev->cfg.spi_transfer == NULL) || (dev->cfg.spi_cs_low == NULL) || (dev->cfg.spi_cs_high == NULL))
        {
            return BMP280_E_NULL;
        }
    }
    else
    {
        return BMP280_E_INVALID_ARG;
    }

    if (dev->cfg.delay_ms != NULL)
    {
        dev->cfg.delay_ms(2u);
    }

    rslt = read_u8(dev, BMP280_REG_ID, &id);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    if (id != BMP280_CHIP_ID_VALUE)
    {
        return BMP280_E_BAD_ID;
    }

    rslt = write_u8(dev, BMP280_REG_RESET, BMP280_RESET_CMD);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    if (dev->cfg.delay_ms != NULL)
    {
        dev->cfg.delay_ms(2u);
    }

    rslt = wait_status_clear(dev, BMP280_STATUS_IM_UPDATE, 10u);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    rslt = read_calibration(dev);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    /* Assignment defaults: high resolution, IIR on, Active/Normal mode. */
    dev->osrs_t  = BMP280_OSRS_X2;
    dev->osrs_p  = BMP280_OSRS_X16;
    dev->filter  = BMP280_FILTER_X4;
    dev->standby = BMP280_TSB_1000_MS;
    dev->run_mode = BMP280_RUN_ACTIVE_NORMAL;

    rslt = write_config(dev);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    return write_ctrl_meas(dev, BMP280_MODE_NORMAL);
}

BMP280_Status bmp280_set_active_mode(BMP280_Handle *dev)
{
    BMP280_Status rslt;

    if (dev == NULL)
    {
        return BMP280_E_NULL;
    }

    dev->run_mode = BMP280_RUN_ACTIVE_NORMAL;
    dev->standby = BMP280_TSB_1000_MS;

    rslt = write_config(dev);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    return write_ctrl_meas(dev, BMP280_MODE_NORMAL);
}

BMP280_Status bmp280_set_eco_mode(BMP280_Handle *dev)
{
    BMP280_Status rslt;

    if (dev == NULL)
    {
        return BMP280_E_NULL;
    }

    dev->run_mode = BMP280_RUN_ECO_FORCED;

    rslt = write_config(dev);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    /* In Eco mode the sensor stays asleep until bmp280_read() triggers one forced sample. */
    return write_ctrl_meas(dev, BMP280_MODE_SLEEP);
}

BMP280_Status bmp280_set_iir_filter(BMP280_Handle *dev, uint8_t enable)
{
    if (dev == NULL)
    {
        return BMP280_E_NULL;
    }

    dev->filter = (enable != 0u) ? BMP280_FILTER_X4 : BMP280_FILTER_OFF;
    return write_config(dev);
}

BMP280_Status bmp280_read_fixed(BMP280_Handle *dev, int32_t *temperature_centi_c, uint32_t *pressure_pa)
{
    uint8_t data[6];
    int32_t adc_P;
    int32_t adc_T;
    int32_t temp;
    uint32_t press_q24_8;
    BMP280_Status rslt;

    if ((dev == NULL) || (temperature_centi_c == NULL) || (pressure_pa == NULL))
    {
        return BMP280_E_NULL;
    }

    if (dev->run_mode == BMP280_RUN_ECO_FORCED)
    {
        rslt = trigger_forced_and_wait(dev);
        if (rslt != BMP280_OK)
        {
            return rslt;
        }
    }
    else
    {
        rslt = wait_status_clear(dev, BMP280_STATUS_MEASURING, 100u);
        if (rslt != BMP280_OK)
        {
            return rslt;
        }
    }

    rslt = bus_read(dev, BMP280_REG_PRESS_MSB, data, (uint16_t)sizeof(data));
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    adc_P = (((int32_t)data[0]) << 12) | (((int32_t)data[1]) << 4)  | (((int32_t)data[2]) >> 4);

    adc_T = (((int32_t)data[3]) << 12) | (((int32_t)data[4]) << 4)  | (((int32_t)data[5]) >> 4);

    temp = compensate_temperature(dev, adc_T);
    press_q24_8 = compensate_pressure_q24_8(dev, adc_P);

    *temperature_centi_c = temp;
    *pressure_pa = (press_q24_8 + 128u) >> 8; /* rounded Pa */

    return BMP280_OK;
}

BMP280_Status bmp280_read(BMP280_Handle *dev, float *temperature_c, float *pressure_hpa)
{
    int32_t t_centi = 0;
    uint32_t p_pa = 0u;
    BMP280_Status rslt;

    if ((temperature_c == NULL) || (pressure_hpa == NULL))
    {
        return BMP280_E_NULL;
    }

    rslt = bmp280_read_fixed(dev, &t_centi, &p_pa);
    if (rslt != BMP280_OK)
    {
        return rslt;
    }

    *temperature_c = ((float)t_centi) / 100.0f;
    *pressure_hpa = ((float)p_pa) / 100.0f;

    return BMP280_OK;
}

float bmp280_altitude_m(float pressure_hpa, float p0_hpa)
{
    if ((pressure_hpa <= 0.0f) || (p0_hpa <= 0.0f))
    {
        return 0.0f;
    }

    return 44330.0f * (1.0f - powf(pressure_hpa / p0_hpa, 1.0f / 5.255f));
}
