/* ============================================================================
 * vl53l0x.c
 * Реалізація драйвера ToF-сенсора VL53L0X для PSoC 4200 (SCB I2C Master).
 *
 * Джерело алгоритму та таблиці налаштування регістрів (адаптація на C):
 *   Pololu VL53L0X library for Arduino (MIT License)
 *   https://github.com/pololu/vl53l0x-arduino
 *   (базується на STMicroelectronics API STSW-IMG005).
 * ============================================================================
 */

#include "vl53l0x.h"
#include "project.h"
#include <stddef.h>

/* ----------------------------------------------------------------------------
 * Константи таймаутів та адреси регістрів VL53L0X
 * ----------------------------------------------------------------------------
 */
#define VL53L0X_I2C_TIMEOUT_MS                      (10u)
#define VL53L0X_DEFAULT_IO_TIMEOUT_MS               (200u)

#define REG_SYSRANGE_START                          (0x00u)
#define REG_SYSTEM_SEQUENCE_CONFIG                  (0x01u)
#define REG_SYSTEM_INTERMEASUREMENT_PERIOD          (0x04u)
#define REG_SYSTEM_INTERRUPT_CONFIG_GPIO            (0x0Au)
#define REG_SYSTEM_INTERRUPT_CLEAR                  (0x0Bu)
#define REG_RESULT_INTERRUPT_STATUS                 (0x13u)
#define REG_RESULT_RANGE_STATUS                     (0x14u)
#define REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE       (0x44u)
#define REG_MSRC_CONFIG_TIMEOUT_MACROP              (0x46u)
#define REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD     (0x4Eu)
#define REG_DYNAMIC_SPAD_REF_EN_START_OFFSET        (0x4Fu)
#define REG_PRE_RANGE_CONFIG_VCSEL_PERIOD           (0x50u)
#define REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI      (0x51u)
#define REG_MSRC_CONFIG_CONTROL                     (0x60u)
#define REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD         (0x70u)
#define REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI    (0x71u)
#define REG_GPIO_HV_MUX_ACTIVE_HIGH                 (0x84u)
#define REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV        (0x89u)
#define REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0        (0xB0u)
#define REG_GLOBAL_CONFIG_REF_EN_START_SELECT       (0xB6u)
#define REG_IDENTIFICATION_MODEL_ID                 (0xC0u)
#define REG_OSC_CALIBRATE_VAL                       (0xF8u)

/* Таблиця заводського тюнінгу VL53L0X (DefaultTuningSettings з ST API / Pololu) */
typedef struct
{
    uint8_t reg;
    uint8_t val;
} reg_pair_t;

static const reg_pair_t s_default_tuning[] =
{
    {0xFFu, 0x01u}, {0x00u, 0x00u},
    {0xFFu, 0x00u}, {0x09u, 0x00u}, {0x10u, 0x00u}, {0x11u, 0x00u},
    {0x24u, 0x01u}, {0x25u, 0xFFu}, {0x75u, 0x00u},
    {0xFFu, 0x01u}, {0x4Eu, 0x2Cu}, {0x48u, 0x00u}, {0x30u, 0x20u},
    {0xFFu, 0x00u}, {0x30u, 0x09u}, {0x54u, 0x00u}, {0x31u, 0x04u},
    {0x32u, 0x03u}, {0x40u, 0x83u}, {0x46u, 0x25u}, {0x60u, 0x00u},
    {0x27u, 0x00u}, {0x50u, 0x06u}, {0x51u, 0x00u}, {0x52u, 0x96u},
    {0x56u, 0x08u}, {0x57u, 0x30u}, {0x61u, 0x00u}, {0x62u, 0x00u},
    {0x64u, 0x00u}, {0x65u, 0x00u}, {0x66u, 0xA0u},
    {0xFFu, 0x01u}, {0x22u, 0x32u}, {0x47u, 0x14u}, {0x49u, 0xFFu}, {0x4Au, 0x00u},
    {0xFFu, 0x00u}, {0x7Au, 0x0Au}, {0x7Bu, 0x00u}, {0x78u, 0x21u},
    {0xFFu, 0x01u}, {0x23u, 0x34u}, {0x42u, 0x00u}, {0x44u, 0xFFu},
    {0x45u, 0x26u}, {0x46u, 0x05u}, {0x40u, 0x40u}, {0x0Eu, 0x06u},
    {0x20u, 0x1Au}, {0x43u, 0x40u},
    {0xFFu, 0x00u}, {0x34u, 0x03u}, {0x35u, 0x44u},
    {0xFFu, 0x01u}, {0x31u, 0x04u}, {0x4Bu, 0x09u}, {0x4Cu, 0x05u}, {0x4Du, 0x04u},
    {0xFFu, 0x00u}, {0x44u, 0x00u}, {0x45u, 0x20u}, {0x47u, 0x08u},
    {0x48u, 0x28u}, {0x67u, 0x00u}, {0x70u, 0x04u}, {0x71u, 0x01u},
    {0x72u, 0xFEu}, {0x76u, 0x00u}, {0x77u, 0x00u},
    {0xFFu, 0x01u}, {0x0Du, 0x01u},
    {0xFFu, 0x00u}, {0x80u, 0x01u}, {0x01u, 0xF8u},
    {0xFFu, 0x01u}, {0x8Eu, 0x01u}, {0x00u, 0x01u},
    {0xFFu, 0x00u}, {0x80u, 0x00u}
};

/* ----------------------------------------------------------------------------
 * Нижній рівень I2C (PSoC 4 SCB Master із таймаутами та очищенням шини)
 * ----------------------------------------------------------------------------
 */
static vl53l0x_status_t i2c_write_multi(uint8_t addr, uint8_t reg,
                                        const uint8_t *data, uint8_t len)
{
    uint32_t err;
    uint8_t i;

    I2C_I2CMasterClearStatus();

    err = I2C_I2CMasterSendStart(addr, I2C_I2C_WRITE_XFER_MODE, VL53L0X_I2C_TIMEOUT_MS);
    if (err != I2C_I2C_MSTR_NO_ERROR)
    {
        (void)I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
        return VL53L0X_ERR_I2C;
    }

    err = I2C_I2CMasterWriteByte(reg, VL53L0X_I2C_TIMEOUT_MS);
    if (err != I2C_I2C_MSTR_NO_ERROR)
    {
        (void)I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
        return VL53L0X_ERR_I2C;
    }

    for (i = 0u; i < len; i++)
    {
        err = I2C_I2CMasterWriteByte(data[i], VL53L0X_I2C_TIMEOUT_MS);
        if (err != I2C_I2C_MSTR_NO_ERROR)
        {
            (void)I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
            return VL53L0X_ERR_I2C;
        }
    }

    err = I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
    if (err == I2C_I2C_MSTR_NO_ERROR)
    {
        return VL53L0X_OK;
    }
    return VL53L0X_ERR_I2C;
}

static vl53l0x_status_t i2c_read_multi(uint8_t addr, uint8_t reg,
                                       uint8_t *data, uint8_t len)
{
    uint32_t err;
    uint8_t i;

    I2C_I2CMasterClearStatus();

    /* Фаза запису адреси регістра */
    err = I2C_I2CMasterSendStart(addr, I2C_I2C_WRITE_XFER_MODE, VL53L0X_I2C_TIMEOUT_MS);
    if (err != I2C_I2C_MSTR_NO_ERROR)
    {
        (void)I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
        return VL53L0X_ERR_I2C;
    }

    err = I2C_I2CMasterWriteByte(reg, VL53L0X_I2C_TIMEOUT_MS);
    if (err != I2C_I2C_MSTR_NO_ERROR)
    {
        (void)I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
        return VL53L0X_ERR_I2C;
    }

    /* Повторний START для читання даних */
    err = I2C_I2CMasterSendRestart(addr, I2C_I2C_READ_XFER_MODE, VL53L0X_I2C_TIMEOUT_MS);
    if (err != I2C_I2C_MSTR_NO_ERROR)
    {
        (void)I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
        return VL53L0X_ERR_I2C;
    }

    for (i = 0u; i < len; i++)
    {
        uint32_t ack;
        if (i == (uint8_t)(len - 1u))
        {
            ack = I2C_I2C_NAK_DATA;
        }
        else
        {
            ack = I2C_I2C_ACK_DATA;
        }

        err = I2C_I2CMasterReadByte(ack, &data[i], VL53L0X_I2C_TIMEOUT_MS);
        if (err != I2C_I2C_MSTR_NO_ERROR)
        {
            (void)I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
            return VL53L0X_ERR_I2C;
        }
    }

    err = I2C_I2CMasterSendStop(VL53L0X_I2C_TIMEOUT_MS);
    if (err == I2C_I2C_MSTR_NO_ERROR)
    {
        return VL53L0X_OK;
    }
    return VL53L0X_ERR_I2C;
}

static vl53l0x_status_t write_reg8(uint8_t addr, uint8_t reg, uint8_t val)
{
    return i2c_write_multi(addr, reg, &val, 1u);
}

static vl53l0x_status_t write_reg16(uint8_t addr, uint8_t reg, uint16_t val)
{
    uint8_t buf[2];
    buf[0] = (uint8_t)(val >> 8);   /* VL53L0X використовує Big-Endian */
    buf[1] = (uint8_t)(val & 0xFFu);
    return i2c_write_multi(addr, reg, buf, 2u);
}

static vl53l0x_status_t write_reg32(uint8_t addr, uint8_t reg, uint32_t val)
{
    uint8_t buf[4];
    buf[0] = (uint8_t)((val >> 24) & 0xFFu);
    buf[1] = (uint8_t)((val >> 16) & 0xFFu);
    buf[2] = (uint8_t)((val >> 8)  & 0xFFu);
    buf[3] = (uint8_t)(val & 0xFFu);
    return i2c_write_multi(addr, reg, buf, 4u);
}

static vl53l0x_status_t read_reg8(uint8_t addr, uint8_t reg, uint8_t *val)
{
    return i2c_read_multi(addr, reg, val, 1u);
}

static vl53l0x_status_t read_reg16(uint8_t addr, uint8_t reg, uint16_t *val)
{
    uint8_t buf[2];
    vl53l0x_status_t st = i2c_read_multi(addr, reg, buf, 2u);
    if (st == VL53L0X_OK)
    {
        *val = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    }
    return st;
}

/* Допоміжний макрос для чистого повернення при помилці */
#define CHECK_OK(expr) do { vl53l0x_status_t _s = (expr); if (_s != VL53L0X_OK) return _s; } while (0)

/* ----------------------------------------------------------------------------
 * Допоміжні математичні функції для розрахунку timing budget (цілочисельні)
 * ----------------------------------------------------------------------------
 */
static uint32_t decode_timeout(uint16_t reg_val)
{
    /* Формат: (LSByte * 2^MSByte) + 1 */
    return ((uint32_t)(reg_val & 0x00FFu) << ((reg_val & 0xFF00u) >> 8)) + 1u;
}

static uint16_t encode_timeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0u;
    uint16_t ms_byte = 0u;

    if (timeout_mclks > 0u)
    {
        ls_byte = timeout_mclks - 1u;
        while ((ls_byte & 0xFFFFFF00u) > 0u)
        {
            ls_byte >>= 1;
            ms_byte++;
        }
        return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFFu));
    }
    return 0u;
}

static uint32_t calc_macro_period_ns(uint8_t vcsel_period_pclks)
{
    /* 2304 * vcsel_period * 1.655 ns */
    return (((uint32_t)2304u * (uint32_t)vcsel_period_pclks * 1655u) + 500u) / 1000u;
}

static uint32_t timeout_mclks_to_us(uint32_t mclks, uint8_t vcsel_pclks)
{
    uint32_t macro_period_ns = calc_macro_period_ns(vcsel_pclks);
    return ((mclks * macro_period_ns) + 500u) / 1000u;
}

static uint32_t timeout_us_to_mclks(uint32_t us, uint8_t vcsel_pclks)
{
    uint32_t macro_period_ns = calc_macro_period_ns(vcsel_pclks);
    return (((us * 1000u) + (macro_period_ns / 2u)) / macro_period_ns);
}

static uint8_t decode_vcsel_period(uint8_t reg_val)
{
    return (uint8_t)(((uint16_t)reg_val + 1u) << 1);
}

/* ----------------------------------------------------------------------------
 * Внутрішні етапи ініціалізації VL53L0X (SPAD та калібрування)
 * ----------------------------------------------------------------------------
 */
static vl53l0x_status_t get_spad_info(vl53l0x_dev_t *dev,
                                      uint8_t *count, bool *type_is_aperture)
{
    uint8_t addr = dev->address;
    uint8_t tmp = 0u;
    uint16_t waited_ms = 0u;

    CHECK_OK(write_reg8(addr, 0x80u, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x01u));
    CHECK_OK(write_reg8(addr, 0x00u, 0x00u));

    CHECK_OK(write_reg8(addr, 0xFFu, 0x06u));
    CHECK_OK(read_reg8(addr, 0x83u, &tmp));
    CHECK_OK(write_reg8(addr, 0x83u, (uint8_t)(tmp | 0x04u)));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x07u));
    CHECK_OK(write_reg8(addr, 0x81u, 0x01u));

    CHECK_OK(write_reg8(addr, 0x80u, 0x01u));
    CHECK_OK(write_reg8(addr, 0x94u, 0x6Bu));
    CHECK_OK(write_reg8(addr, 0x83u, 0x00u));

    /* Очікування готовності SPAD-інформації з таймаутом */
    while (1)
    {
        CHECK_OK(read_reg8(addr, 0x83u, &tmp));
        if (tmp != 0x00u)
        {
            break;
        }
        CyDelay(1u);
        waited_ms++;
        if (waited_ms >= dev->io_timeout_ms)
        {
            return VL53L0X_ERR_TIMEOUT;
        }
    }

    CHECK_OK(write_reg8(addr, 0x83u, 0x01u));
    CHECK_OK(read_reg8(addr, 0x92u, &tmp));

    *count = (uint8_t)(tmp & 0x7Fu);
    *type_is_aperture = ((tmp >> 7) & 0x01u) != 0u;

    CHECK_OK(write_reg8(addr, 0x81u, 0x00u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x06u));
    CHECK_OK(read_reg8(addr, 0x83u, &tmp));
    CHECK_OK(write_reg8(addr, 0x83u, (uint8_t)(tmp & (uint8_t)(~0x04u))));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x01u));
    CHECK_OK(write_reg8(addr, 0x00u, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x00u));
    CHECK_OK(write_reg8(addr, 0x80u, 0x00u));

    return VL53L0X_OK;
}

static vl53l0x_status_t perform_single_ref_calibration(vl53l0x_dev_t *dev,
                                                       uint8_t vhv_init_byte)
{
    uint8_t addr = dev->address;
    uint8_t status = 0u;
    uint16_t waited_ms = 0u;

    CHECK_OK(write_reg8(addr, REG_SYSRANGE_START, (uint8_t)(0x01u | vhv_init_byte)));

    while (1)
    {
        CHECK_OK(read_reg8(addr, REG_RESULT_INTERRUPT_STATUS, &status));
        if ((status & 0x07u) != 0u)
        {
            break;
        }
        CyDelay(1u);
        waited_ms++;
        if (waited_ms >= dev->io_timeout_ms)
        {
            return VL53L0X_ERR_TIMEOUT;
        }
    }

    CHECK_OK(write_reg8(addr, REG_SYSTEM_INTERRUPT_CLEAR, 0x01u));
    CHECK_OK(write_reg8(addr, REG_SYSRANGE_START, 0x00u));

    return VL53L0X_OK;
}

/* Допоміжна функція читання сирого результату після появи прапорця готовності */
static vl53l0x_status_t read_result_registers(vl53l0x_dev_t *dev,
                                              vl53l0x_measurement_t *meas)
{
    uint8_t raw_status = 0u;
    uint16_t range_mm = 0u;

    CHECK_OK(read_reg8(dev->address, REG_RESULT_RANGE_STATUS, &raw_status));
    CHECK_OK(read_reg16(dev->address, (uint8_t)(REG_RESULT_RANGE_STATUS + 10u), &range_mm));
    CHECK_OK(write_reg8(dev->address, REG_SYSTEM_INTERRUPT_CLEAR, 0x01u));

    meas->range_status = (uint8_t)((raw_status & 0x78u) >> 3);
    meas->distance_mm  = range_mm;
    meas->is_valid     = (meas->range_status == VL53L0X_RANGE_STATUS_VALID) &&
                         (range_mm >= 20u) &&
                         (range_mm < VL53L0X_OUT_OF_RANGE_MM);

    return VL53L0X_OK;
}

/* ----------------------------------------------------------------------------
 * Публічний API
 * ----------------------------------------------------------------------------
 */
void vl53l0x_hardware_reset(void)
{
    /* XSHUT має активний низький рівень: 0 = shutdown, 1 = робочий режим */
    Pin_XSHUT_Write(0u);
    CyDelay(10u);
    Pin_XSHUT_Write(1u);
    CyDelay(10u);
}

vl53l0x_status_t vl53l0x_check_id(uint8_t address, uint8_t *model_id)
{
    uint8_t id = 0u;
    CHECK_OK(read_reg8(address, REG_IDENTIFICATION_MODEL_ID, &id));

    if (model_id != NULL)
    {
        *model_id = id;
    }
    if (id == VL53L0X_EXPECTED_MODEL_ID)
    {
        return VL53L0X_OK;
    }
    return VL53L0X_ERR_ID;
}

vl53l0x_status_t vl53l0x_init(vl53l0x_dev_t *dev, uint8_t address)
{
    uint8_t tmp = 0u;
    uint8_t spad_count = 0u;
    bool spad_type_is_aperture = false;
    uint8_t ref_spad_map[6];
    uint8_t first_spad_to_enable;
    uint8_t spads_enabled = 0u;
    uint8_t i;

    if (dev == NULL)
    {
        return VL53L0X_ERR_PARAM;
    }

    dev->address          = address;
    dev->stop_variable    = 0u;
    dev->timing_budget_us = 33000u;
    dev->io_timeout_ms    = VL53L0X_DEFAULT_IO_TIMEOUT_MS;
    dev->initialized      = false;

    /* 1. Перевірка ідентифікатора чипа (0xC0 == 0xEE) */
    CHECK_OK(vl53l0x_check_id(address, NULL));

    /* 2. DataInit: режим 2.8V I/O та стандартний режим I2C */
    CHECK_OK(read_reg8(address, REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, &tmp));
    CHECK_OK(write_reg8(address, REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, (uint8_t)(tmp | 0x01u)));
    CHECK_OK(write_reg8(address, 0x88u, 0x00u));

    /* Зчитування службової змінної stop_variable */
    CHECK_OK(write_reg8(address, 0x80u, 0x01u));
    CHECK_OK(write_reg8(address, 0xFFu, 0x01u));
    CHECK_OK(write_reg8(address, 0x00u, 0x00u));
    CHECK_OK(read_reg8(address, 0x91u, &dev->stop_variable));
    CHECK_OK(write_reg8(address, 0x00u, 0x01u));
    CHECK_OK(write_reg8(address, 0xFFu, 0x00u));
    CHECK_OK(write_reg8(address, 0x80u, 0x00u));

    /* Вимкнення перевірок SIGNAL_RATE_MSRC і SIGNAL_RATE_PRE_RANGE */
    CHECK_OK(read_reg8(address, REG_MSRC_CONFIG_CONTROL, &tmp));
    CHECK_OK(write_reg8(address, REG_MSRC_CONFIG_CONTROL, (uint8_t)(tmp | 0x12u)));

    /* Мінімальний поріг сигналу = 0.25 MCPS у форматі Q9.7 (0.25 * 128 = 32) */
    CHECK_OK(write_reg16(address, REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE, 32u));
    CHECK_OK(write_reg8(address, REG_SYSTEM_SEQUENCE_CONFIG, 0xFFu));

    /* 3. StaticInit: налаштування матриці фотодіодів SPAD */
    CHECK_OK(get_spad_info(dev, &spad_count, &spad_type_is_aperture));
    CHECK_OK(i2c_read_multi(address, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6u));

    CHECK_OK(write_reg8(address, 0xFFu, 0x01u));
    CHECK_OK(write_reg8(address, REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00u));
    CHECK_OK(write_reg8(address, REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2Cu));
    CHECK_OK(write_reg8(address, 0xFFu, 0x00u));
    CHECK_OK(write_reg8(address, REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4u));

    if (spad_type_is_aperture)
    {
        first_spad_to_enable = 12u;
    }
    else
    {
        first_spad_to_enable = 0u;
    }
    for (i = 0u; i < 48u; i++)
    {
        if ((i < first_spad_to_enable) || (spads_enabled == spad_count))
        {
            ref_spad_map[i / 8u] &= (uint8_t)(~(1u << (i % 8u)));
        }
        else if (((ref_spad_map[i / 8u] >> (i % 8u)) & 0x01u) != 0u)
        {
            spads_enabled++;
        }
    }
    CHECK_OK(i2c_write_multi(address, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6u));

    /* 4. Завантаження стандартної таблиці тюнінгу (80 регістрів) */
    for (i = 0u; i < (uint8_t)(sizeof(s_default_tuning) / sizeof(s_default_tuning[0])); i++)
    {
        CHECK_OK(write_reg8(address, s_default_tuning[i].reg, s_default_tuning[i].val));
    }

    /* 5. Конфігурація прапорця готовності нового виміру */
    CHECK_OK(write_reg8(address, REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04u));
    CHECK_OK(read_reg8(address, REG_GPIO_HV_MUX_ACTIVE_HIGH, &tmp));
    CHECK_OK(write_reg8(address, REG_GPIO_HV_MUX_ACTIVE_HIGH, (uint8_t)(tmp & (uint8_t)(~0x10u))));
    CHECK_OK(write_reg8(address, REG_SYSTEM_INTERRUPT_CLEAR, 0x01u));

    /* 6. Увімкнення кроків послідовності (DSS + Pre-range + Final-range) і бюджет часу 33 мс */
    CHECK_OK(write_reg8(address, REG_SYSTEM_SEQUENCE_CONFIG, 0xE8u));
    CHECK_OK(vl53l0x_set_timing_budget(dev, 33000u));

    /* 7. Калібрування VHV та Phase */
    CHECK_OK(write_reg8(address, REG_SYSTEM_SEQUENCE_CONFIG, 0x01u));
    CHECK_OK(perform_single_ref_calibration(dev, 0x40u));

    CHECK_OK(write_reg8(address, REG_SYSTEM_SEQUENCE_CONFIG, 0x02u));
    CHECK_OK(perform_single_ref_calibration(dev, 0x00u));

    /* Повернення робочої послідовності вимірювання */
    CHECK_OK(write_reg8(address, REG_SYSTEM_SEQUENCE_CONFIG, 0xE8u));

    dev->initialized = true;
    return VL53L0X_OK;
}

vl53l0x_status_t vl53l0x_set_timing_budget(vl53l0x_dev_t *dev, uint32_t budget_us)
{
    /* Константи накладних витрат ST API (мікросекунди) */
    const uint32_t start_overhead_us       = 1910u;
    const uint32_t end_overhead_us         = 960u;
    const uint32_t msrc_overhead_us        = 660u;
    const uint32_t tcc_overhead_us         = 590u;
    const uint32_t dss_overhead_us         = 690u;
    const uint32_t pre_range_overhead_us   = 660u;
    const uint32_t final_range_overhead_us = 550u;
    const uint32_t min_timing_budget_us    = 20000u;

    uint8_t  addr;
    uint8_t  seq_cfg = 0u;
    uint8_t  pre_vcsel_reg = 0u;
    uint8_t  final_vcsel_reg = 0u;
    uint8_t  msrc_reg = 0u;
    uint16_t pre_timeout_reg = 0u;

    uint8_t  pre_vcsel_pclks;
    uint8_t  final_vcsel_pclks;
    uint32_t msrc_dss_tcc_us;
    uint32_t pre_range_mclks;
    uint32_t pre_range_us;
    uint32_t used_budget_us;
    uint32_t final_range_us;
    uint32_t final_range_mclks;

    if ((dev == NULL) || (budget_us < min_timing_budget_us))
    {
        return VL53L0X_ERR_PARAM;
    }

    addr = dev->address;

    CHECK_OK(read_reg8(addr, REG_SYSTEM_SEQUENCE_CONFIG, &seq_cfg));
    CHECK_OK(read_reg8(addr, REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, &pre_vcsel_reg));
    CHECK_OK(read_reg8(addr, REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, &final_vcsel_reg));
    CHECK_OK(read_reg8(addr, REG_MSRC_CONFIG_TIMEOUT_MACROP, &msrc_reg));
    CHECK_OK(read_reg16(addr, REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, &pre_timeout_reg));

    pre_vcsel_pclks   = decode_vcsel_period(pre_vcsel_reg);
    final_vcsel_pclks = decode_vcsel_period(final_vcsel_reg);

    msrc_dss_tcc_us = timeout_mclks_to_us((uint32_t)msrc_reg + 1u, pre_vcsel_pclks);
    pre_range_mclks = decode_timeout(pre_timeout_reg);
    pre_range_us    = timeout_mclks_to_us(pre_range_mclks, pre_vcsel_pclks);

    used_budget_us = start_overhead_us + end_overhead_us;

    if ((seq_cfg & 0x10u) != 0u) /* TCC */
    {
        used_budget_us += (msrc_dss_tcc_us + tcc_overhead_us);
    }
    if ((seq_cfg & 0x08u) != 0u) /* DSS */
    {
        used_budget_us += 2u * (msrc_dss_tcc_us + dss_overhead_us);
    }
    else if ((seq_cfg & 0x04u) != 0u) /* MSRC */
    {
        used_budget_us += (msrc_dss_tcc_us + msrc_overhead_us);
    }
    if ((seq_cfg & 0x40u) != 0u) /* PRE_RANGE */
    {
        used_budget_us += (pre_range_us + pre_range_overhead_us);
    }

    if ((seq_cfg & 0x80u) != 0u) /* FINAL_RANGE */
    {
        used_budget_us += final_range_overhead_us;
        if (used_budget_us > budget_us)
        {
            return VL53L0X_ERR_PARAM;
        }

        final_range_us    = budget_us - used_budget_us;
        final_range_mclks = timeout_us_to_mclks(final_range_us, final_vcsel_pclks);

        if ((seq_cfg & 0x40u) != 0u)
        {
            final_range_mclks += pre_range_mclks;
        }

        CHECK_OK(write_reg16(addr, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI,
                             encode_timeout(final_range_mclks)));
        dev->timing_budget_us = budget_us;
    }

    return VL53L0X_OK;
}

vl53l0x_status_t vl53l0x_start_continuous(vl53l0x_dev_t *dev, uint32_t period_ms)
{
    uint8_t addr = dev->address;

    CHECK_OK(write_reg8(addr, 0x80u, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x01u));
    CHECK_OK(write_reg8(addr, 0x00u, 0x00u));
    CHECK_OK(write_reg8(addr, 0x91u, dev->stop_variable));
    CHECK_OK(write_reg8(addr, 0x00u, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x00u));
    CHECK_OK(write_reg8(addr, 0x80u, 0x00u));

    if (period_ms != 0u)
    {
        uint16_t osc_cal = 0u;
        CHECK_OK(read_reg16(addr, REG_OSC_CALIBRATE_VAL, &osc_cal));
        if (osc_cal != 0u)
        {
            period_ms *= osc_cal;
        }
        CHECK_OK(write_reg32(addr, REG_SYSTEM_INTERMEASUREMENT_PERIOD, period_ms));
        CHECK_OK(write_reg8(addr, REG_SYSRANGE_START, 0x04u)); /* Timed continuous */
    }
    else
    {
        CHECK_OK(write_reg8(addr, REG_SYSRANGE_START, 0x02u)); /* Back-to-back */
    }

    return VL53L0X_OK;
}

vl53l0x_status_t vl53l0x_stop_continuous(vl53l0x_dev_t *dev)
{
    uint8_t addr = dev->address;

    CHECK_OK(write_reg8(addr, REG_SYSRANGE_START, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x01u));
    CHECK_OK(write_reg8(addr, 0x00u, 0x00u));
    CHECK_OK(write_reg8(addr, 0x91u, 0x00u));
    CHECK_OK(write_reg8(addr, 0x00u, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x00u));

    return VL53L0X_OK;
}

vl53l0x_status_t vl53l0x_data_ready(vl53l0x_dev_t *dev, bool *ready)
{
    uint8_t status = 0u;
    CHECK_OK(read_reg8(dev->address, REG_RESULT_INTERRUPT_STATUS, &status));
    *ready = ((status & 0x07u) != 0u);
    return VL53L0X_OK;
}

vl53l0x_status_t vl53l0x_read_continuous(vl53l0x_dev_t *dev, vl53l0x_measurement_t *meas)
{
    uint8_t status = 0u;
    uint16_t waited_ms = 0u;

    while (1)
    {
        CHECK_OK(read_reg8(dev->address, REG_RESULT_INTERRUPT_STATUS, &status));
        if ((status & 0x07u) != 0u)
        {
            break;
        }
        CyDelay(1u);
        waited_ms++;
        if (waited_ms >= dev->io_timeout_ms)
        {
            return VL53L0X_ERR_TIMEOUT;
        }
    }

    return read_result_registers(dev, meas);
}

vl53l0x_status_t vl53l0x_read_single(vl53l0x_dev_t *dev, vl53l0x_measurement_t *meas)
{
    uint8_t addr = dev->address;
    uint8_t reg_val = 0u;
    uint16_t waited_ms = 0u;

    CHECK_OK(write_reg8(addr, 0x80u, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x01u));
    CHECK_OK(write_reg8(addr, 0x00u, 0x00u));
    CHECK_OK(write_reg8(addr, 0x91u, dev->stop_variable));
    CHECK_OK(write_reg8(addr, 0x00u, 0x01u));
    CHECK_OK(write_reg8(addr, 0xFFu, 0x00u));
    CHECK_OK(write_reg8(addr, 0x80u, 0x00u));

    CHECK_OK(write_reg8(addr, REG_SYSRANGE_START, 0x01u));

    /* Чекаємо, поки сенсор прийме команду запуску */
    while (1)
    {
        CHECK_OK(read_reg8(addr, REG_SYSRANGE_START, &reg_val));
        if ((reg_val & 0x01u) == 0u)
        {
            break;
        }
        CyDelay(1u);
        waited_ms++;
        if (waited_ms >= dev->io_timeout_ms)
        {
            return VL53L0X_ERR_TIMEOUT;
        }
    }

    return vl53l0x_read_continuous(dev, meas);
}
