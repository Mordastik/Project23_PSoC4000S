#include "project.h"
#include <stdio.h>
#include <string.h>

/* ===================== Конфігурація та межі ===================== */
#define PWM_CLK_HZ              (4000000UL)  /* Частота Clock_PWM = 4 МГц */
#define FREQ_MIN_HZ             (1UL)
#define FREQ_MAX_HZ             (50000UL)
#define DUTY_MIN_PCT            (1UL)
#define DUTY_MAX_PCT            (99UL)
#define PULSE_MIN_MS            (1UL)
#define PULSE_MAX_MS            (2000UL)

#define CMD_BUF_SIZE            (64u)
#define UART_CMD_TIMEOUT_MS     (10000UL)    /* Таймаут незавершеної команди (10 с) */
#define LED_ON                  (0u)         /* LED1 на CY8CKIT-145-40XX active-low */
#define LED_OFF                 (1u)

/* ===================== Типи режимів генератора ===================== */
typedef enum {
    MODE_OFF = 0,
    MODE_SQ,
    MODE_PWM,
    MODE_PULSE
} GenMode_t;

typedef struct {
    GenMode_t mode;
    uint32    freqHz;
    uint32    dutyPct;
    uint32    pulseMs;
    uint32    okCount;
    uint32    errCount;
} GenState_t;

/* ===================== Глобальні змінні ===================== */
static GenState_t g_state = { MODE_OFF, 0u, 0u, 0u, 0u, 0u };

static volatile char   g_rxBuf[CMD_BUF_SIZE];
static volatile uint32 g_rxIdx          = 0u;
static volatile uint32 g_rxLastMs       = 0u;
static volatile uint8  g_cmdReady       = 0u;
static volatile uint8  g_rxOverflowFlag = 0u;
static volatile uint8  g_rxTimeoutFlag  = 0u;
static char            g_cmdWorkBuf[CMD_BUF_SIZE];

static volatile uint32 g_msTicks        = 0u;
static volatile uint8  g_pulseActive    = 0u;
static volatile uint8  g_pulseDoneFlag  = 0u;
static volatile uint32 g_errLedUntilMs  = 0u;

static const uint32 kPrescaleDivs[8] = {
    1u, 2u, 4u, 8u, 16u, 32u, 64u, 128u
};

static const uint32 kPrescaleRegs[8] = {
    PWM_PRESCALE_DIVBY1,
    PWM_PRESCALE_DIVBY2,
    PWM_PRESCALE_DIVBY4,
    PWM_PRESCALE_DIVBY8,
    PWM_PRESCALE_DIVBY16,
    PWM_PRESCALE_DIVBY32,
    PWM_PRESCALE_DIVBY64,
    PWM_PRESCALE_DIVBY128
};

/* ===================== Прототипи ISR ===================== */
CY_ISR_PROTO(UartRxIsr);
CY_ISR_PROTO(TimerTickIsr);
CY_ISR_PROTO(PwmTcIsr);

/* ===================== Обробники переривань ===================== */

/* Переривання UART: прийом символів у буфер без блокування main() */
CY_ISR(UartRxIsr)
{
    while (UART_SpiUartGetRxBufferSize() > 0u)
    {
        uint8 ch = (uint8)(UART_SpiUartReadRxData() & 0xFFu);

        if ((ch == '\r') || (ch == '\n'))
        {
            if (g_rxIdx > 0u)
            {
                if (g_cmdReady == 0u)
                {
                    uint32 i;
                    for (i = 0u; i < g_rxIdx; i++)
                    {
                        g_cmdWorkBuf[i] = g_rxBuf[i];
                    }
                    g_cmdWorkBuf[g_rxIdx] = '\0';
                    g_cmdReady = 1u;
                }
                g_rxIdx = 0u;
            }
        }
        else if ((ch == '\b') || (ch == 127u))
        {
            if (g_rxIdx > 0u)
            {
                g_rxIdx--;
                g_rxLastMs = g_msTicks;
                if (UART_SpiUartGetTxBufferSize() <= 5u)
                {
                    UART_UartPutChar('\b');
                    UART_UartPutChar(' ');
                    UART_UartPutChar('\b');
                }
            }
        }
        else if ((ch >= 32u) && (ch <= 126u))
        {
            if (g_rxIdx < (CMD_BUF_SIZE - 1u))
            {
                g_rxBuf[g_rxIdx++] = (char)ch;
                g_rxLastMs = g_msTicks;
                if (UART_SpiUartGetTxBufferSize() < 8u)
                {
                    UART_UartPutChar(ch);
                }
            }
            else
            {
                g_rxIdx = 0u;
                g_rxOverflowFlag = 1u;
            }
        }
    }

    UART_ClearRxInterruptSource(UART_INTR_RX_NOT_EMPTY);
}

/* Переривання Timer (кожну 1 мс): системний час + захист таймауту UART */
CY_ISR(TimerTickIsr)
{
    Timer_ClearInterrupt(Timer_INTR_MASK_TC);
    g_msTicks++;

    if ((g_rxIdx > 0u) && ((g_msTicks - g_rxLastMs) >= UART_CMD_TIMEOUT_MS))
    {
        g_rxIdx = 0u;
        g_rxTimeoutFlag = 1u;
    }
}

/* Переривання PWM (Terminal Count): завершення одиночного імпульсу */
CY_ISR(PwmTcIsr)
{
    PWM_ClearInterrupt(PWM_INTR_MASK_TC);
    if (g_pulseActive != 0u)
    {
        g_pulseActive = 0u;
        g_pulseDoneFlag = 1u;
    }
}

/* ===================== Допоміжні функції ===================== */

static void uart_send(const char *str)
{
    UART_UartPutString(str);
}

static void uart_send_err(const char *reason)
{
    char buf[48];
    g_state.errCount++;
    g_errLedUntilMs = g_msTicks + 150u;
    snprintf(buf, sizeof(buf), "ERR:%s\r\n", reason);
    uart_send(buf);
}

static void str_to_upper_and_trim(char *s)
{
    char *src = s;
    char *dst = s;

    /* Прибрати пробіли на початку */
    while (*src == ' ' || *src == '\t')
    {
        src++;
    }

    while (*src != '\0')
    {
        char c = *src++;
        if ((c >= 'a') && (c <= 'z'))
        {
            c = (char)(c - ('a' - 'A'));
        }
        *dst++ = c;
    }
    *dst = '\0';

    /* Прибрати пробіли в кінці */
    while ((dst > s) && ((*(dst - 1) == ' ') || (*(dst - 1) == '\t')))
    {
        dst--;
        *dst = '\0';
    }
}

/* Строгий парсер невід'ємного цілого числа (відхиляє сміття, мінус, переповнення) */
static uint8 parse_uint32(const char *str, uint32 *outVal)
{
    uint32 val = 0u;

    if ((str == NULL) || (*str == '\0'))
    {
        return 0u;
    }

    while (*str != '\0')
    {
        if ((*str < '0') || (*str > '9'))
        {
            return 0u;
        }
        if (val > ((0xFFFFFFFFUL - (uint32)(*str - '0')) / 10u))
        {
            return 0u;
        }
        val = (val * 10u) + (uint32)(*str - '0');
        str++;
    }

    *outVal = val;
    return 1u;
}

/* ===================== Керування генератором (PWM) ===================== */

static void gen_stop_output(void)
{
    PWM_Stop();
    PWM_SetInterruptMode(0u);
    PWM_ClearInterrupt(PWM_INTR_MASK_TC);
    g_pulseActive = 0u;
    g_pulseDoneFlag = 0u;
    g_state.mode = MODE_OFF;
}

static uint8 gen_start_continuous(GenMode_t mode, uint32 freqHz, uint32 dutyPct)
{
    uint32 idx;
    uint32 ticks = 0u;
    uint8  found = 0u;

    for (idx = 0u; idx < 8u; idx++)
    {
        uint32 clk = PWM_CLK_HZ / kPrescaleDivs[idx];
        uint32 t   = (clk + (freqHz / 2u)) / freqHz;
        if ((t >= 2u) && (t <= 65536u))
        {
            ticks = t;
            found = 1u;
            break;
        }
    }

    if (found == 0u)
    {
        return 0u;
    }

    {
        uint32 period  = ticks - 1u;
        uint32 compare = ((ticks * dutyPct) + 50u) / 100u;

        if (compare < 1u)
        {
            compare = 1u;
        }
        if (compare > period)
        {
            compare = period;
        }

        PWM_Stop();
        g_pulseActive = 0u;
        g_pulseDoneFlag = 0u;

        PWM_SetInterruptMode(0u); /* У безперервному режимі ISR не навантажує CPU */
        PWM_SetOneShot(0u);
        PWM_SetCounterMode(PWM_COUNT_UP);
        PWM_SetPWMMode(PWM_PWM_MODE_LEFT);
        PWM_SetPrescaler(kPrescaleRegs[idx]);
        PWM_WritePeriod(period);
        PWM_WriteCompare(compare);
        PWM_WriteCounter(0u);
        PWM_ClearInterrupt(PWM_INTR_MASK_TC);

        PWM_Enable();
        PWM_TriggerCommand(PWM_MASK, PWM_CMD_START);

        g_state.mode    = mode;
        g_state.freqHz  = freqHz;
        g_state.dutyPct = dutyPct;
        g_state.pulseMs = 0u;
    }

    return 1u;
}

/*
 * Одиночний імпульс заданої тривалості (у мс):
 * Right-Aligned + Count Down + One-Shot:
 *  - старт із Period = ticks + 4 (вихід LOW)
 *  - на Compare = ticks вихід стає HIGH
 *  - на 0 (TC/Underflow) вихід стає LOW, апаратний One-Shot зупиняє лічильник без глітчу
 */
static uint8 gen_start_pulse_ms(uint32 widthMs)
{
    uint32 idx;
    uint32 ticks = 0u;
    uint8  found = 0u;

    for (idx = 0u; idx < 8u; idx++)
    {
        uint32 t = ((widthMs * (PWM_CLK_HZ / 1000u)) + (kPrescaleDivs[idx] / 2u)) / kPrescaleDivs[idx];
        if ((t >= 10u) && (t <= 65000u))
        {
            ticks = t;
            found = 1u;
            break;
        }
    }

    if (found == 0u)
    {
        return 0u;
    }

    PWM_Stop();
    g_pulseActive   = 1u;
    g_pulseDoneFlag = 0u;

    PWM_SetOneShot(1u);
    PWM_SetCounterMode(PWM_COUNT_DOWN);
    PWM_SetPWMMode(PWM_PWM_MODE_RIGHT);
    PWM_SetPrescaler(kPrescaleRegs[idx]);
    PWM_WritePeriod(ticks + 4u);
    PWM_WriteCompare(ticks);
    PWM_WriteCounter(ticks + 4u);
    PWM_ClearInterrupt(PWM_INTR_MASK_TC);
    PWM_SetInterruptMode(PWM_INTR_MASK_TC);

    PWM_Enable();
    PWM_TriggerCommand(PWM_MASK, PWM_CMD_START);

    g_state.mode    = MODE_PULSE;
    g_state.freqHz  = 0u;
    g_state.dutyPct = 0u;
    g_state.pulseMs = widthMs;

    return 1u;
}

/* ===================== Діагностика та довідка ===================== */

static const char *mode_to_str(GenMode_t m)
{
    switch (m)
    {
        case MODE_SQ:    return "SQ";
        case MODE_PWM:   return "PWM";
        case MODE_PULSE: return "PULSE";
        default:         return "OFF";
    }
}

static void send_status(void)
{
    char buf[128];
    snprintf(buf, sizeof(buf),
             "MODE=%s FREQ=%luHz DUTY=%lu%% PULSE=%lums OK=%lu ERR=%lu UP=%lus\r\n",
             mode_to_str(g_state.mode),
             (unsigned long)g_state.freqHz,
             (unsigned long)g_state.dutyPct,
             (unsigned long)g_state.pulseMs,
             (unsigned long)g_state.okCount,
             (unsigned long)g_state.errCount,
             (unsigned long)(g_msTicks / 1000u));
    uart_send(buf);
}

static void send_help(void)
{
    uart_send("Commands (format: TYPE,PARAM1,PARAM2):\r\n");
    uart_send("  PWM,<1..50000>,<1..99>   - PWM signal (Hz, duty %)\r\n");
    uart_send("  SQ,<1..50000>,50         - Square wave 50% (also SQ,<f>)\r\n");
    uart_send("  PULSE,<1..2000>,0        - Single pulse in ms (also PULSE,<ms>)\r\n");
    uart_send("  OFF                      - Disable output (also OFF,0,0)\r\n");
    uart_send("  STATUS / ?               - Print current parameters\r\n");
}

/* ===================== Парсер команд ===================== */

static void process_command(char *line)
{
    char *tokens[4];
    uint32 nTok = 0u;
    char *p = line;

    str_to_upper_and_trim(line);
    if (line[0] == '\0')
    {
        return;
    }

    /* Розбиття по комі (не використовуємо strtok, щоб виявляти порожні поля "PWM,,25") */
    tokens[nTok++] = p;
    while (*p != '\0')
    {
        if (*p == ',')
        {
            *p = '\0';
            if (nTok >= 4u)
            {
                uart_send_err("SYNTAX");
                return;
            }
            tokens[nTok++] = p + 1;
        }
        p++;
    }

    {
        uint32 i;
        for (i = 0u; i < nTok; i++)
        {
            str_to_upper_and_trim(tokens[i]);
        }
    }

    /* Діагностика та довідка */
    if ((strcmp(tokens[0], "STATUS") == 0) || (strcmp(tokens[0], "?") == 0))
    {
        if (nTok != 1u)
        {
            uart_send_err("SYNTAX");
            return;
        }
        send_status();
        return;
    }

    if (strcmp(tokens[0], "HELP") == 0)
    {
        send_help();
        return;
    }

    /* Вимкнення виходу: OFF або OFF,0,0 */
    if (strcmp(tokens[0], "OFF") == 0)
    {
        if (nTok == 3u)
        {
            uint32 p1 = 0u, p2 = 0u;
            if ((parse_uint32(tokens[1], &p1) == 0u) || (parse_uint32(tokens[2], &p2) == 0u) ||
                (p1 != 0u) || (p2 != 0u))
            {
                uart_send_err("SYNTAX");
                return;
            }
        }
        else if (nTok != 1u)
        {
            uart_send_err("SYNTAX");
            return;
        }

        gen_stop_output();
        g_state.freqHz  = 0u;
        g_state.dutyPct = 0u;
        g_state.pulseMs = 0u;
        g_state.okCount++;
        uart_send("OK\r\n");
        return;
    }

    /* ШІМ: PWM,<freq>,<duty> */
    if (strcmp(tokens[0], "PWM") == 0)
    {
        uint32 freq = 0u;
        uint32 duty = 0u;

        if (nTok != 3u)
        {
            uart_send_err("SYNTAX");
            return;
        }
        if ((parse_uint32(tokens[1], &freq) == 0u) || (parse_uint32(tokens[2], &duty) == 0u))
        {
            uart_send_err("NUM");
            return;
        }
        if ((freq < FREQ_MIN_HZ) || (freq > FREQ_MAX_HZ))
        {
            uart_send_err("FREQ");
            return;
        }
        if ((duty < DUTY_MIN_PCT) || (duty > DUTY_MAX_PCT))
        {
            uart_send_err("DUTY");
            return;
        }

        if (gen_start_continuous(MODE_PWM, freq, duty) != 0u)
        {
            g_state.okCount++;
            uart_send("OK\r\n");
        }
        else
        {
            uart_send_err("HW");
        }
        return;
    }

    /* Меандр (50%): SQ,<freq>,50 або SQ,<freq> (також MEANDER,...) */
    if ((strcmp(tokens[0], "SQ") == 0) || (strcmp(tokens[0], "MEANDER") == 0))
    {
        uint32 freq = 0u;
        uint32 duty = 50u;

        if ((nTok != 2u) && (nTok != 3u))
        {
            uart_send_err("SYNTAX");
            return;
        }
        if (parse_uint32(tokens[1], &freq) == 0u)
        {
            uart_send_err("NUM");
            return;
        }
        if (nTok == 3u)
        {
            if (parse_uint32(tokens[2], &duty) == 0u)
            {
                uart_send_err("NUM");
                return;
            }
            if (duty != 50u)
            {
                uart_send_err("DUTY");
                return;
            }
        }
        if ((freq < FREQ_MIN_HZ) || (freq > FREQ_MAX_HZ))
        {
            uart_send_err("FREQ");
            return;
        }

        if (gen_start_continuous(MODE_SQ, freq, 50u) != 0u)
        {
            g_state.okCount++;
            uart_send("OK\r\n");
        }
        else
        {
            uart_send_err("HW");
        }
        return;
    }

    /* Одиночний імпульс: PULSE,<width_ms>,0 або PULSE,<width_ms> */
    if (strcmp(tokens[0], "PULSE") == 0)
    {
        uint32 widthMs = 0u;
        uint32 extra   = 0u;

        if ((nTok != 2u) && (nTok != 3u))
        {
            uart_send_err("SYNTAX");
            return;
        }
        if (parse_uint32(tokens[1], &widthMs) == 0u)
        {
            uart_send_err("NUM");
            return;
        }
        if (nTok == 3u)
        {
            if ((parse_uint32(tokens[2], &extra) == 0u) || (extra != 0u))
            {
                uart_send_err("SYNTAX");
                return;
            }
        }
        if ((widthMs < PULSE_MIN_MS) || (widthMs > PULSE_MAX_MS))
        {
            uart_send_err("WIDTH");
            return;
        }

        if (gen_start_pulse_ms(widthMs) != 0u)
        {
            g_state.okCount++;
            uart_send("OK\r\n");
        }
        else
        {
            uart_send_err("HW");
        }
        return;
    }

    uart_send_err("MODE");
}

/* ===================== Індикація LED_STATUS ===================== */

static void update_status_led(void)
{
    if (g_msTicks < g_errLedUntilMs)
    {
        LED_STATUS_Write(LED_ON);
        return;
    }

    switch (g_state.mode)
    {
        case MODE_OFF:
            LED_STATUS_Write(LED_OFF);
            break;

        case MODE_PULSE:
            LED_STATUS_Write(LED_ON);
            break;

        case MODE_SQ:
        case MODE_PWM:
            /* Повільне мигання (1 Гц) показує, що генератор активний */
            LED_STATUS_Write(((g_msTicks / 500u) & 1u) ? LED_ON : LED_OFF);
            break;
    }
}

/* ===================== main() ===================== */

int main(void)
{
    CyGlobalIntEnable;

    LED_STATUS_Write(LED_OFF);

    /* Ініціалізація PWM у безпечному вимкненому стані */
    PWM_Start();
    gen_stop_output();
    ISR_PWM_StartEx(PwmTcIsr);

    /* Системний таймер 1 мс */
    Timer_Start();
    ISR_Timer_StartEx(TimerTickIsr);

    /* UART + переривання прийому */
    UART_Start();
    UART_SpiUartClearRxBuffer();
    ISR_UART_StartEx(UartRxIsr);

    uart_send("\r\nPSoC 4000S Pulse Generator Ready. Type HELP.\r\n> ");

    for (;;)
    {
        /* 1. Завершення одиночного імпульсу */
        if (g_pulseDoneFlag != 0u)
        {
            g_pulseDoneFlag = 0u;
            gen_stop_output();
        }

        /* 2. Помилки прийому UART (захист буфера та таймаут) */
        if (g_rxOverflowFlag != 0u)
        {
            g_rxOverflowFlag = 0u;
            uart_send("\r\n");
            uart_send_err("OVERFLOW");
            uart_send("> ");
        }

        if (g_rxTimeoutFlag != 0u)
        {
            g_rxTimeoutFlag = 0u;
            uart_send("\r\n");
            uart_send_err("TIMEOUT");
            uart_send("> ");
        }

        /* 3. Обробка прийнятої команди */
        if (g_cmdReady != 0u)
        {
            char localCmd[CMD_BUF_SIZE];
            uint8 intrState = CyEnterCriticalSection();
            strncpy(localCmd, g_cmdWorkBuf, sizeof(localCmd) - 1u);
            localCmd[sizeof(localCmd) - 1u] = '\0';
            g_cmdReady = 0u;
            CyExitCriticalSection(intrState);

            uart_send("\r\n");
            process_command(localCmd);
            uart_send("> ");
        }

        /* 4. Оновлення статусного світлодіода */
        update_status_led();
    }
}