/* ============================================================================
 * main.c
 * Проєкт 29: Лічильник об'єктів на VL53L0X (PSoC 4200 — CY8C4245AXI-483)
 *
 * Використана периферія (TopDesign):
 *   - I2C (SCB1, P3[0] SCL, P3[1] SDA, 100 кГц): обмін із VL53L0X (0x29)
 *   - UART (SCB0, P4[0] RX, P4[1] TX, 115200 8N1): вивід подій і команди
 *   - Timer_1ms (TCPWM1, 1 МГц, Period=999) + isr_Timer_1ms: тік 1 мс
 *   - Counter_Dwell (TCPWM0, 1 кГц, Period=65535): апаратний лічильник
 *     тривалості перебування об'єкта в зоні (мс)
 *   - GPIO: Pin_Btn (P2[0], KY-004, Pull-Up), Pin_LED (P0[2], вбудований LED), Pin_XSHUT (P2[2])
 *
 * Режими збірки:
 *   APP_PERIPH_TEST_MODE = 1u -> Етап 2: поетапний тест периферії (LED, кнопка,
 *                                UART, Timer/Counter, I2C-сканер + ID VL53L0X)
 *   APP_PERIPH_TEST_MODE = 0u -> Етапи 3–6: повна робоча прошивка лічильника
 * ============================================================================
 */

#include "project.h"
#include "vl53l0x.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* ============================================================================
 * НАЛАШТУВАННЯ ПРОЄКТУ (зручно змінювати під стенд або на захисті)
 * ============================================================================
 */
#define APP_PERIPH_TEST_MODE    (0u)        /* 1u = тест периферії, 0u = основний режим */

/* Вбудований зелений LED на CY8CKIT-042 (P0[2]) має активний низький рівень */
#define LED_ON                  (0u)
#define LED_OFF                 (1u)

#define VL53L0X_BUDGET_US       (20000u)    /* Бюджет часу виміру VL53L0X: 20 мс */
#define SAMPLE_PERIOD_MS        (25u)       /* Період опитування сенсора за таймером (мс) */

#define DEFAULT_ENTER_MM        (150u)      /* Поріг входу об'єкта в зону (мм) */
#define DEFAULT_EXIT_MM         (190u)      /* Поріг виходу із зони (мм, гістерезис 40 мм) */
#define MIN_THRESH_MM           (30u)       /* Мінімально допустимий поріг (мм) */
#define MAX_THRESH_MM           (1200u)     /* Максимально допустимий поріг (мм) */
#define MIN_HYSTERESIS_MM       (10u)       /* Мінімальна ширина гістерезису (мм) */

#define INVALID_EXIT_SAMPLES    (3u)        /* Скільки підряд "поза діапазоном" = вихід */
#define MAX_CONSEC_I2C_ERRORS   (3u)        /* Помилок I2C підряд до переходу в аварію */
#define SENSOR_RETRY_MS         (1000u)     /* Інтервал спроб відновлення сенсора (мс) */
#define STUCK_WARN_MS           (5000u)     /* Поріг попередження про "затор" у зоні (мс) */

#define BTN_DEBOUNCE_MS         (35u)       /* Час антибрязкоту кнопки KY-004 (мс) */
#define BTN_LONG_PRESS_MS       (1500u)     /* Довге натискання -> перемикання діагностики */
#define DIAG_PRINT_PERIOD_MS    (100u)      /* Період виводу у діагностичному режимі (мс) */

/* ============================================================================
 * ТИПИ ТА ГЛОБАЛЬНІ ЗМІННІ
 * ============================================================================
 */
typedef enum
{
    FSM_IDLE = 0,       /* Зона вільна, очікуємо об'єкт */
    FSM_PRESENT,        /* Об'єкт зараз у зоні (Counter_Dwell рахує час) */
    FSM_ERROR           /* Аварійний стан (відмова I2C / сенсора) */
} app_fsm_state_t;

typedef struct
{
    uint32_t obj_count;         /* Загальна кількість зафіксованих об'єктів */
    uint32_t last_dwell_ms;     /* Тривалість останнього об'єкта (мс) */
    uint32_t min_dwell_ms;      /* Мінімальна тривалість (мс) */
    uint32_t max_dwell_ms;      /* Максимальна тривалість (мс) */
    uint32_t sum_dwell_ms;      /* Сума тривалостей для середнього (мс) */
    uint32_t last_gap_ms;       /* Інтервал перед останнім об'єктом (мс) */
    uint32_t min_gap_ms;        /* Мінімальний зафіксований інтервал між об'єктами (мс) */
    uint32_t last_exit_ms;      /* Часова мітка виходу попереднього об'єкта (мс) */
    bool     has_prev_exit;     /* Чи був хоча б один завершений об'єкт */
} counter_stats_t;

/* Системний лічильник часу (оновлюється в ISR що 1 мс) */
static volatile uint32_t g_ms = 0u;
static volatile uint16_t g_sample_div = 0u;
static volatile bool     g_sample_due = false;

#if (APP_PERIPH_TEST_MODE == 0u)
/* Стан програми (основний режим) */
static vl53l0x_dev_t   g_sensor;
static app_fsm_state_t g_state = FSM_IDLE;
static counter_stats_t g_stats;

static uint16_t g_thresh_enter_mm = DEFAULT_ENTER_MM;
static uint16_t g_thresh_exit_mm  = DEFAULT_EXIT_MM;

static uint16_t g_obj_min_dist_mm = 0xFFFFu;
static uint8_t  g_invalid_streak  = 0u;
static uint8_t  g_i2c_err_streak  = 0u;
static bool     g_stuck_warned    = false;
static bool     g_diag_mode       = false;

static uint32_t g_last_retry_ms   = 0u;
static uint32_t g_last_blink_ms   = 0u;
static uint32_t g_last_diag_ms    = 0u;

/* Буфер прийому команд UART */
static char    g_cmd_buf[32];
static uint8_t g_cmd_len = 0u;

/* Стан антибрязкоту кнопки KY-004 */
static bool     g_btn_raw_prev     = true;  /* true = відпущена (Pull-Up = 1) */
static bool     g_btn_stable       = true;
static uint32_t g_btn_change_ms    = 0u;
static uint32_t g_btn_press_ms     = 0u;
static bool     g_btn_long_handled = false;
#endif /* APP_PERIPH_TEST_MODE == 0u */

/* ============================================================================
 * ОБРОБНИК ПЕРЕРИВАННЯ ТАЙМЕРА (1 мс)
 * ============================================================================
 */
CY_ISR(timer_1ms_isr)
{
    Timer_1ms_ClearInterrupt(Timer_1ms_INTR_MASK_TC);
    g_ms++;

    g_sample_div++;
    if (g_sample_div >= SAMPLE_PERIOD_MS)
    {
        g_sample_div = 0u;
        g_sample_due = true;
    }
}

/* ============================================================================
 * ДОПОМІЖНІ ФУНКЦІЇ UART ТА I2C-СКАНЕР
 * ============================================================================
 */
static void uart_puts(const char *s)
{
    UART_UartPutString(s);
}

static void run_i2c_scan(void)
{
    char buf[64];
    uint8_t addr;
    uint8_t found = 0u;
    uint8_t model_id = 0u;

    uart_puts("\r\n[I2C] Scanning bus (0x08..0x77)...\r\n");

    for (addr = 0x08u; addr <= 0x77u; addr++)
    {
        uint32_t err;
        I2C_I2CMasterClearStatus();
        err = I2C_I2CMasterSendStart(addr, I2C_I2C_WRITE_XFER_MODE, 5u);
        (void)I2C_I2CMasterSendStop(5u);

        if (err == I2C_I2C_MSTR_NO_ERROR)
        {
            snprintf(buf, sizeof(buf), "  Found device at 0x%02X\r\n", addr);
            uart_puts(buf);
            found++;
        }
    }

    if (found == 0u)
    {
        uart_puts("  No I2C devices found! Check wiring, GND, 3.3V (J9) and XSHUT.\r\n");
    }

    if (vl53l0x_check_id(VL53L0X_I2C_ADDR, &model_id) == VL53L0X_OK)
    {
        snprintf(buf, sizeof(buf), "[I2C] VL53L0X ID = 0x%02X (OK)\r\n", model_id);
        uart_puts(buf);
    }
    else
    {
        snprintf(buf, sizeof(buf), "[I2C] VL53L0X ID check FAILED (read=0x%02X, expected=0xEE)\r\n",
                 model_id);
        uart_puts(buf);
    }
}

/* ============================================================================
 * КЕРУВАННЯ АПАРАТНИМ ЛІЧИЛЬНИКОМ COUNTER_DWELL І СТАТИСТИКОЮ
 * ============================================================================
 */
static void dwell_counter_start_zero(void)
{
    Counter_Dwell_Stop();
    Counter_Dwell_WriteCounter(0u);
    Counter_Dwell_Enable();
}

#if (APP_PERIPH_TEST_MODE == 0u)
static uint32_t dwell_counter_stop_read(void)
{
    uint32_t val = Counter_Dwell_ReadCounter();
    Counter_Dwell_Stop();
    return val;
}

static void reset_statistics(const char *source)
{
    char buf[64];

    if (g_state == FSM_PRESENT)
    {
        (void)dwell_counter_stop_read();
        g_state = FSM_IDLE;
        Pin_LED_Write(LED_OFF);
    }

    memset(&g_stats, 0, sizeof(g_stats));
    g_obj_min_dist_mm = 0xFFFFu;
    g_invalid_streak  = 0u;
    g_stuck_warned    = false;

    snprintf(buf, sizeof(buf), "[RESET] Counter cleared (%s)\r\n", source);
    uart_puts(buf);
}

static void print_help(void)
{
    uart_puts("\r\n--- Commands (send with Enter) ---\r\n");
    uart_puts("  S               : Show statistics\r\n");
    uart_puts("  R               : Reset counter\r\n");
    uart_puts("  D               : Toggle diagnostic live stream\r\n");
    uart_puts("  T <enter> <exit>: Set thresholds in mm (e.g. T 150 190)\r\n");
    uart_puts("  P               : Run I2C bus scan & VL53L0X ID check\r\n");
    uart_puts("  H               : Show this help\r\n");
    uart_puts("Button KY-004: Short press = Reset | Long press (1.5s) = Toggle Diag\r\n\r\n");
}

static void print_statistics(void)
{
    char buf[96];
    uint32_t avg_dwell = 0u;
    const char *st_str;
    const char *diag_str;

    if (g_stats.obj_count > 0u)
    {
        avg_dwell = g_stats.sum_dwell_ms / g_stats.obj_count;
    }

    if (g_state == FSM_IDLE)
    {
        st_str = "IDLE";
    }
    else if (g_state == FSM_PRESENT)
    {
        st_str = "PRESENT";
    }
    else
    {
        st_str = "ERROR";
    }

    if (g_diag_mode)
    {
        diag_str = "ON";
    }
    else
    {
        diag_str = "OFF";
    }

    uart_puts("\r\n=== OBJECT COUNTER STATS ===\r\n");
    snprintf(buf, sizeof(buf), "State      : %s | Diag: %s\r\n", st_str, diag_str);
    uart_puts(buf);

    snprintf(buf, sizeof(buf), "Thresholds : enter <= %u mm | exit >= %u mm (hyst=%u mm)\r\n",
             g_thresh_enter_mm, g_thresh_exit_mm,
             (unsigned int)(g_thresh_exit_mm - g_thresh_enter_mm));
    uart_puts(buf);

    snprintf(buf, sizeof(buf), "Objects    : %lu\r\n", (unsigned long)g_stats.obj_count);
    uart_puts(buf);

    if (g_stats.obj_count > 0u)
    {
        snprintf(buf, sizeof(buf), "Dwell (ms) : last=%lu | min=%lu | max=%lu | avg=%lu\r\n",
                 (unsigned long)g_stats.last_dwell_ms,
                 (unsigned long)g_stats.min_dwell_ms,
                 (unsigned long)g_stats.max_dwell_ms,
                 (unsigned long)avg_dwell);
        uart_puts(buf);
    }

    if (g_stats.min_gap_ms > 0u)
    {
        snprintf(buf, sizeof(buf), "Gap (ms)   : last=%lu | min=%lu\r\n",
                 (unsigned long)g_stats.last_gap_ms,
                 (unsigned long)g_stats.min_gap_ms);
        uart_puts(buf);
    }
    uart_puts("============================\r\n\r\n");
}

/* ============================================================================
 * ІНІЦІАЛІЗАЦІЯ ТА АВТО-ВІДНОВЛЕННЯ VL53L0X
 * ============================================================================
 */
static bool sensor_start_pipeline(void)
{
    I2C_Stop();
    I2C_Start();
    vl53l0x_hardware_reset();

    if (vl53l0x_init(&g_sensor, VL53L0X_I2C_ADDR) != VL53L0X_OK)
    {
        return false;
    }

    if (vl53l0x_set_timing_budget(&g_sensor, VL53L0X_BUDGET_US) != VL53L0X_OK)
    {
        return false;
    }

    /* Безперервний режим back-to-back (максимальна частота ~50 Гц при budget=20 мс) */
    if (vl53l0x_start_continuous(&g_sensor, 0u) != VL53L0X_OK)
    {
        return false;
    }

    g_i2c_err_streak = 0u;
    return true;
}

static void enter_error_state(const char *reason)
{
    char buf[80];
    if (g_state == FSM_PRESENT)
    {
        (void)dwell_counter_stop_read();
    }
    g_state = FSM_ERROR;
    g_last_retry_ms = g_ms;
    g_last_blink_ms = g_ms;

    snprintf(buf, sizeof(buf), "[ERR] Sensor fault (%s). Retrying every %u ms...\r\n",
             reason, SENSOR_RETRY_MS);
    uart_puts(buf);
}

/* ============================================================================
 * ОБРОБКА КНОПКИ KY-004 (АНТИБРЯЗКІТ + КОРОТКЕ / ДОВГЕ НАТИСКАННЯ)
 * ============================================================================
 */
static void process_button(uint32_t now_ms)
{
    bool raw_released = (Pin_Btn_Read() != 0u); /* Pull-Up: 1 = відпущена, 0 = натиснута */

    if (raw_released != g_btn_raw_prev)
    {
        g_btn_raw_prev = raw_released;
        g_btn_change_ms = now_ms;
    }

    if ((now_ms - g_btn_change_ms) >= BTN_DEBOUNCE_MS)
    {
        if (raw_released != g_btn_stable)
        {
            g_btn_stable = raw_released;

            if (!g_btn_stable)
            {
                /* Кнопку щойно натиснули */
                g_btn_press_ms = now_ms;
                g_btn_long_handled = false;
            }
            else
            {
                /* Кнопку відпустили: якщо не було довгого — це коротке (скидання) */
                if (!g_btn_long_handled)
                {
                    reset_statistics("button");
                }
            }
        }
    }

    /* Перевірка довгого натискання для перемикання діагностичного режиму */
    if ((!g_btn_stable) && (!g_btn_long_handled) &&
        ((now_ms - g_btn_press_ms) >= BTN_LONG_PRESS_MS))
    {
        g_btn_long_handled = true;
        g_diag_mode = !g_diag_mode;
        if (g_diag_mode)
        {
            uart_puts("[MODE] Diagnostic stream ON\r\n");
        }
        else
        {
            uart_puts("[MODE] Diagnostic stream OFF\r\n");
        }
    }
}

/* ============================================================================
 * ПАРСЕР UART-КОМАНД (ДОДАТКОВИЙ РЕЖИМ + ДІАГНОСТИКА)
 * ============================================================================
 */
static bool parse_uint16_token(const char **p, uint16_t *out)
{
    uint32_t val = 0u;
    bool has_digit = false;

    while (**p == ' ' || **p == '\t' || **p == ',')
    {
        (*p)++;
    }
    while (**p >= '0' && **p <= '9')
    {
        val = (val * 10u) + (uint32_t)(**p - '0');
        if (val > 65535u)
        {
            return false;
        }
        has_digit = true;
        (*p)++;
    }
    if (has_digit)
    {
        *out = (uint16_t)val;
    }
    return has_digit;
}

static void handle_uart_command(const char *cmd)
{
    char c = cmd[0];
    if (c == '\0')
    {
        return;
    }

    if (c >= 'a' && c <= 'z')
    {
        c = (char)(c - 'a' + 'A');
    }

    switch (c)
    {
        case 'S':
            print_statistics();
            break;

        case 'R':
            reset_statistics("UART");
            break;

        case 'D':
            g_diag_mode = !g_diag_mode;
            if (g_diag_mode)
            {
                uart_puts("[MODE] Diagnostic stream ON\r\n");
            }
            else
            {
                uart_puts("[MODE] Diagnostic stream OFF\r\n");
            }
            break;

        case 'P':
            run_i2c_scan();
            break;

        case 'H':
        case '?':
            print_help();
            break;

        case 'T':
        {
            const char *p = &cmd[1];
            uint16_t new_enter = 0u;
            uint16_t new_exit  = 0u;
            char buf[72];

            if (parse_uint16_token(&p, &new_enter) &&
                parse_uint16_token(&p, &new_exit) &&
                (new_enter >= MIN_THRESH_MM) &&
                (new_exit <= MAX_THRESH_MM) &&
                (new_exit >= (uint16_t)(new_enter + MIN_HYSTERESIS_MM)))
            {
                g_thresh_enter_mm = new_enter;
                g_thresh_exit_mm  = new_exit;
                snprintf(buf, sizeof(buf), "[OK] Thresholds updated: enter<=%u mm, exit>=%u mm\r\n",
                         g_thresh_enter_mm, g_thresh_exit_mm);
                uart_puts(buf);
            }
            else
            {
                uart_puts("[ERR] Usage: T <enter> <exit> (30..1200 mm, exit >= enter + 10)\r\n");
            }
            break;
        }

        default:
            uart_puts("[ERR] Unknown command. Send 'H' for help.\r\n");
            break;
    }
}

static void process_uart_rx(void)
{
    uint32_t ch = UART_UartGetChar();
    while (ch != 0u)
    {
        char c = (char)ch;
        if (c == '\r' || c == '\n')
        {
            if (g_cmd_len > 0u)
            {
                g_cmd_buf[g_cmd_len] = '\0';
                handle_uart_command(g_cmd_buf);
                g_cmd_len = 0u;
            }
        }
        else if (g_cmd_len < (sizeof(g_cmd_buf) - 1u))
        {
            g_cmd_buf[g_cmd_len++] = c;
        }
        ch = UART_UartGetChar();
    }
}

/* ============================================================================
 * ОСНОВНИЙ АЛГОРИТМ ПІДРАХУНКУ ОБ'ЄКТІВ З ГІСТЕРЕЗИСОМ (FSM)
 * ============================================================================
 */
static void process_measurement(const vl53l0x_measurement_t *meas, uint32_t now_ms)
{
    char buf[96];

    if (g_state == FSM_IDLE)
    {
        /* Вхід у зону: достовірний вимір <= порогу входу */
        if (meas->is_valid && (meas->distance_mm <= g_thresh_enter_mm))
        {
            g_state = FSM_PRESENT;
            dwell_counter_start_zero();
            Pin_LED_Write(LED_ON);

            g_obj_min_dist_mm = meas->distance_mm;
            g_invalid_streak  = 0u;
            g_stuck_warned    = false;

            if (g_stats.has_prev_exit)
            {
                g_stats.last_gap_ms = now_ms - g_stats.last_exit_ms;
                if ((g_stats.min_gap_ms == 0u) || (g_stats.last_gap_ms < g_stats.min_gap_ms))
                {
                    g_stats.min_gap_ms = g_stats.last_gap_ms;
                }
            }
            else
            {
                g_stats.last_gap_ms = 0u;
            }
        }
    }
    else if (g_state == FSM_PRESENT)
    {
        bool exit_detected = false;
        uint32_t dwell_now = Counter_Dwell_ReadCounter();

        if (meas->is_valid)
        {
            g_invalid_streak = 0u;
            if (meas->distance_mm < g_obj_min_dist_mm)
            {
                g_obj_min_dist_mm = meas->distance_mm;
            }
            if (meas->distance_mm >= g_thresh_exit_mm)
            {
                exit_detected = true;
            }
        }
        else
        {
            /* Об'єкт міг вийти в порожній простір поза дальністю VL53L0X:
             * фіксуємо вихід лише після INVALID_EXIT_SAMPLES кадрів підряд */
            g_invalid_streak++;
            if (g_invalid_streak >= INVALID_EXIT_SAMPLES)
            {
                exit_detected = true;
            }
        }

        /* Попередження про тривале перекриття зони ("затор") */
        if ((!g_stuck_warned) && (dwell_now >= STUCK_WARN_MS))
        {
            g_stuck_warned = true;
            g_last_blink_ms = now_ms;
            snprintf(buf, sizeof(buf), "[WARN] Object stuck in zone (>= %u ms)\r\n",
                     STUCK_WARN_MS);
            uart_puts(buf);
        }

        if (exit_detected)
        {
            uint32_t dwell_ms = dwell_counter_stop_read();
            Pin_LED_Write(LED_OFF);
            g_state = FSM_IDLE;

            g_stats.obj_count++;
            g_stats.last_dwell_ms = dwell_ms;
            g_stats.sum_dwell_ms += dwell_ms;

            if ((g_stats.obj_count == 1u) || (dwell_ms < g_stats.min_dwell_ms))
            {
                g_stats.min_dwell_ms = dwell_ms;
            }
            if (dwell_ms > g_stats.max_dwell_ms)
            {
                g_stats.max_dwell_ms = dwell_ms;
            }

            g_stats.last_exit_ms  = now_ms;
            g_stats.has_prev_exit = true;

            if (g_stats.obj_count == 1u)
            {
                snprintf(buf, sizeof(buf),
                         "[OBJ #%lu] dwell=%lu ms | gap=--- | min_dist=%u mm\r\n",
                         (unsigned long)g_stats.obj_count,
                         (unsigned long)dwell_ms,
                         g_obj_min_dist_mm);
            }
            else
            {
                snprintf(buf, sizeof(buf),
                         "[OBJ #%lu] dwell=%lu ms | gap=%lu ms | min_dist=%u mm\r\n",
                         (unsigned long)g_stats.obj_count,
                         (unsigned long)dwell_ms,
                         (unsigned long)g_stats.last_gap_ms,
                         g_obj_min_dist_mm);
            }
            uart_puts(buf);
        }
    }

    /* Діагностичний живий вивід (якщо увімкнений командою 'D' або довгим натисканням) */
    if (g_diag_mode && ((now_ms - g_last_diag_ms) >= DIAG_PRINT_PERIOD_MS))
    {
        const char *st_str;
        unsigned int valid_flag = 0u;

        if (g_state == FSM_PRESENT)
        {
            st_str = "PRESENT";
        }
        else
        {
            st_str = "IDLE";
        }

        if (meas->is_valid)
        {
            valid_flag = 1u;
        }

        g_last_diag_ms = now_ms;
        snprintf(buf, sizeof(buf),
                 "[DIAG] t=%lu ms | dist=%u mm | raw_st=%u | valid=%u | fsm=%s | cnt=%lu\r\n",
                 (unsigned long)now_ms,
                 meas->distance_mm,
                 meas->range_status,
                 valid_flag,
                 st_str,
                 (unsigned long)g_stats.obj_count);
        uart_puts(buf);
    }
}
#endif /* APP_PERIPH_TEST_MODE == 0u */

/* ============================================================================
 * ЕТАП 2: ОКРЕМИЙ РЕЖИМ ТЕСТУВАННЯ ПЕРИФЕРІЇ (коли APP_PERIPH_TEST_MODE == 1u)
 * ============================================================================
 */
#if (APP_PERIPH_TEST_MODE == 1u)
static void run_periphery_test_loop(void)
{
    char buf[96];
    uint32_t last_tick_ms = 0u;
    bool prev_btn = true;

    uart_puts("\r\n========================================\r\n");
    uart_puts("   STAGE 2: PERIPHERY TEST MODE\r\n");
    uart_puts("========================================\r\n");
    uart_puts("1) Press KY-004 button -> LED toggles\r\n");
    uart_puts("2) Timer_1ms vs Counter_Dwell checked every 1000 ms\r\n");
    uart_puts("3) I2C bus scan & VL53L0X ID check below:\r\n");

    vl53l0x_hardware_reset();
    run_i2c_scan();

    dwell_counter_start_zero();
    last_tick_ms = g_ms;

    for (;;)
    {
        uint32_t now = g_ms;
        bool btn_released = (Pin_Btn_Read() != 0u);

        /* Тест GPIO: кнопка + світлодіод */
        if (btn_released != prev_btn)
        {
            CyDelay(25u);
            btn_released = (Pin_Btn_Read() != 0u);
            if (btn_released != prev_btn)
            {
                prev_btn = btn_released;
                if (!btn_released)
                {
                    Pin_LED_Write(Pin_LED_ReadDataReg() ^ 1u);
                    uart_puts("[TEST] Button PRESSED -> LED toggled\r\n");
                }
            }
        }

        /* Тест Timer_1ms, Counter_Dwell та UART раз на секунду */
        if ((now - last_tick_ms) >= 1000u)
        {
            uint32_t hw_cnt = Counter_Dwell_ReadCounter();
            unsigned int led_state = 0u;

            if (Pin_LED_ReadDataReg() == LED_ON)
            {
                led_state = 1u;
            }

            last_tick_ms = now;
            snprintf(buf, sizeof(buf),
                     "[TEST] Timer_1ms=%lu ms | Counter_Dwell=%lu ms | LED=%u\r\n",
                     (unsigned long)now,
                     (unsigned long)hw_cnt,
                     led_state);
            uart_puts(buf);
        }
    }
}
#endif /* APP_PERIPH_TEST_MODE == 1u */

/* ============================================================================
 * ТОЧКА ВХОДУ MAIN
 * ============================================================================
 */
int main(void)
{
    CyGlobalIntEnable;

    /* 1. Запуск базової периферії */
    UART_Start();
    I2C_Start();

    isr_Timer_1ms_StartEx(timer_1ms_isr);
    Timer_1ms_Start();

    /* Ініціалізація Counter_Dwell (одразу зупиняємо до появи першого об'єкта) */
    Counter_Dwell_Start();
    Counter_Dwell_Stop();

    Pin_LED_Write(LED_OFF);
    Pin_XSHUT_Write(1u);

#if (APP_PERIPH_TEST_MODE == 1u)
    run_periphery_test_loop();
#else
    uart_puts("\r\n========================================\r\n");
    uart_puts(" Project 29: VL53L0X Object Counter\r\n");
    uart_puts(" PSoC 4200 (CY8C4245AXI-483)\r\n");
    uart_puts("========================================\r\n");
    print_help();

    /* 2. Запуск сенсора VL53L0X */
    if (sensor_start_pipeline())
    {
        uart_puts("[OK] VL53L0X initialized (budget=20 ms, continuous mode)\r\n");
        print_statistics();
    }
    else
    {
        enter_error_state("init failed");
    }

    /* 3. Головний неблокуючий цикл */
    for (;;)
    {
        uint32_t now = g_ms;

        /* Обробка кнопки KY-004 та команд UART */
        process_button(now);
        process_uart_rx();

        /* Аварійний стан: швидке блимання LED (5 Гц) + авто-відновлення раз на 1 с */
        if (g_state == FSM_ERROR)
        {
            if ((now - g_last_blink_ms) >= 100u)
            {
                g_last_blink_ms = now;
                Pin_LED_Write(Pin_LED_ReadDataReg() ^ 1u);
            }

            if ((now - g_last_retry_ms) >= SENSOR_RETRY_MS)
            {
                g_last_retry_ms = now;
                if (sensor_start_pipeline())
                {
                    g_state = FSM_IDLE;
                    Pin_LED_Write(LED_OFF);
                    uart_puts("[OK] VL53L0X recovered and resumed!\r\n");
                }
            }
            continue;
        }

        /* Повільне мигання LED (2 Гц) при "заторі" в зоні */
        if ((g_state == FSM_PRESENT) && g_stuck_warned)
        {
            if ((now - g_last_blink_ms) >= 250u)
            {
                g_last_blink_ms = now;
                Pin_LED_Write(Pin_LED_ReadDataReg() ^ 1u);
            }
        }

        /* Періодичне опитування VL53L0X за таймером (кожні SAMPLE_PERIOD_MS = 25 мс) */
        if (g_sample_due)
        {
            bool ready = false;
            vl53l0x_status_t st;

            g_sample_due = false;

            st = vl53l0x_data_ready(&g_sensor, &ready);
            if (st != VL53L0X_OK)
            {
                g_i2c_err_streak++;
                if (g_i2c_err_streak >= MAX_CONSEC_I2C_ERRORS)
                {
                    enter_error_state("I2C read status error");
                }
                continue;
            }

            if (ready)
            {
                vl53l0x_measurement_t meas;
                st = vl53l0x_read_continuous(&g_sensor, &meas);
                if (st != VL53L0X_OK)
                {
                    g_i2c_err_streak++;
                    if (g_i2c_err_streak >= MAX_CONSEC_I2C_ERRORS)
                    {
                        enter_error_state("I2C read range error");
                    }
                    continue;
                }

                g_i2c_err_streak = 0u;
                process_measurement(&meas, now);
            }
            else
            {
                /* Якщо дані не з'являються занадто довго — фіксуємо збій */
                g_i2c_err_streak++;
                if (g_i2c_err_streak >= 10u)
                {
                    enter_error_state("sensor data timeout");
                }
            }
        }
    }
#endif /* APP_PERIPH_TEST_MODE */
}

/* [] END OF FILE */
