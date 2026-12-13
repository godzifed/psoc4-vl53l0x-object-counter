/* ============================================================================
 * vl53l0x.h
 * Драйвер лазерного ToF-сенсора відстані VL53L0X для PSoC 4200 (SCB I2C Master).
 *
 * Джерело алгоритму ініціалізації та регістрів (адаптація на чистий C):
 *   Pololu VL53L0X library for Arduino (MIT License),
 *   https://github.com/pololu/vl53l0x-arduino
 *   (яка базується на офіційному API STMicroelectronics STSW-IMG005).
 *
 * Адаптація для PSoC Creator 4.4 / CY8C4245AXI-483:
 *   - Нижній рівень I2C переписано під PSoC 4 SCB API (I2C_I2CMaster*)
 *     з контролем помилок шини та апаратними таймаутами.
 *   - Вилучено арифметику з плаваючою комою (усі розрахунки у uint32_t).
 *   - Додано підтримку апаратного скидання через Pin_XSHUT та зчитування
 *     статусу достовірності виміру (range_status).
 * ============================================================================
 */

#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>
#include <stdbool.h>

/* 7-бітна I2C-адреса VL53L0X за замовчуванням */
#define VL53L0X_I2C_ADDR                (0x29u)

/* Очікуване значення регістра IDENTIFICATION_MODEL_ID (0xC0) */
#define VL53L0X_EXPECTED_MODEL_ID       (0xEEu)

/* Значення відстані, що означає "поза діапазоном / ціль не виявлено" */
#define VL53L0X_OUT_OF_RANGE_MM         (8190u)

/* Статус виміру з регістра RESULT_RANGE_STATUS (біти [6:3]):
 * 11 (0x0B) означає достовірний вимір (Range Valid). */
#define VL53L0X_RANGE_STATUS_VALID      (11u)

/* Коди повернення функцій драйвера */
typedef enum
{
    VL53L0X_OK = 0,             /* Успішне виконання */
    VL53L0X_ERR_I2C,            /* Помилка шини I2C (NACK, Bus Error, Timeout) */
    VL53L0X_ERR_ID,             /* Невірний Model ID (сенсор не VL53L0X) */
    VL53L0X_ERR_TIMEOUT,        /* Таймаут очікування готовності сенсора */
    VL53L0X_ERR_PARAM           /* Некоректний параметр (напр. замалий бюджет часу) */
} vl53l0x_status_t;

/* Результат одного вимірювання відстані */
typedef struct
{
    uint16_t distance_mm;       /* Виміряна відстань у міліметрах */
    uint8_t  range_status;      /* Код статусу VL53L0X (11 = валідний вимір) */
    bool     is_valid;          /* true, якщо вимір достовірний і в робочому діапазоні */
} vl53l0x_measurement_t;

/* Дескриптор стану драйвера */
typedef struct
{
    uint8_t  address;           /* 7-бітна адреса на шині I2C (зазвичай 0x29) */
    uint8_t  stop_variable;     /* Службова змінна ST API, зчитана при init */
    uint32_t timing_budget_us;  /* Поточний бюджет часу вимірювання (мкс) */
    uint16_t io_timeout_ms;     /* Таймаут очікування сенсора (мс) */
    bool     initialized;       /* Прапорець успішної ініціалізації */
} vl53l0x_dev_t;

/* ----------------------------------------------------------------------------
 * Публічний API драйвера
 * ----------------------------------------------------------------------------
 */

/* Апаратне скидання сенсора через Pin_XSHUT (низький імпульс 10 мс) */
void vl53l0x_hardware_reset(void);

/* Перевірка наявності сенсора на шині I2C (читає регістр 0xC0, очікує 0xEE).
 * Якщо model_id != NULL, записує туди фактично зчитаний байт. */
vl53l0x_status_t vl53l0x_check_id(uint8_t address, uint8_t *model_id);

/* Повна ініціалізація VL53L0X (DataInit, SPAD, DefaultTuning, VHV/Phase калібрування).
 * Після ініціалізації встановлює бюджет часу ~33 мс (можна змінити окремо). */
vl53l0x_status_t vl53l0x_init(vl53l0x_dev_t *dev, uint8_t address);

/* Налаштування бюджету часу вимірювання в мікросекундах (мінімум 20000 мкс = 20 мс).
 * Менший бюджет = вища швидкість опитування (краще для швидких об'єктів). */
vl53l0x_status_t vl53l0x_set_timing_budget(vl53l0x_dev_t *dev, uint32_t budget_us);

/* Запуск безперервного режиму вимірювань.
 * period_ms == 0: режим back-to-back (максимальна частота).
 * period_ms > 0:  періодичний режим із заданим інтервалом. */
vl53l0x_status_t vl53l0x_start_continuous(vl53l0x_dev_t *dev, uint32_t period_ms);

/* Зупинка безперервного режиму вимірювань */
vl53l0x_status_t vl53l0x_stop_continuous(vl53l0x_dev_t *dev);

/* Неблокуюча перевірка, чи готовий новий вимір у безперервному режимі */
vl53l0x_status_t vl53l0x_data_ready(vl53l0x_dev_t *dev, bool *ready);

/* Зчитування готового виміру (викликати, коли vl53l0x_data_ready повернув ready == true,
 * або із блокуванням до io_timeout_ms) */
vl53l0x_status_t vl53l0x_read_continuous(vl53l0x_dev_t *dev, vl53l0x_measurement_t *meas);

/* Одиночний запуск та зчитування виміру (блокуючий із таймаутом) */
vl53l0x_status_t vl53l0x_read_single(vl53l0x_dev_t *dev, vl53l0x_measurement_t *meas);

#endif /* VL53L0X_H */
