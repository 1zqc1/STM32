#include "motor_bench.h"
#include "motor_bench_control.h"
#include "mx_system.h"
#include "stm32c5xx_hal.h"
#include "stm32c5xx_hal_rcc.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_dbgmcu.h"
#include "stm32c5xx_ll_gpio.h"
#include "stm32c5xx_ll_tim.h"
#include "stm32c5xx_ll_usart.h"

#include <stdio.h>
#include <string.h>

enum
{
    PWM_HZ = 20000,
    PWM_DUTY_PERCENT = 12,
    PWM_CYCLES_PER_JOG = PWM_HZ * BENCH_JOG_MS / 1000
};

#define PWM_PIN     LL_GPIO_PIN_8
#define DIR_A_PIN   LL_GPIO_PIN_0
#define DIR_B_PIN   LL_GPIO_PIN_1
#define DIR_PINS    (DIR_A_PIN | DIR_B_PIN)
#define UART_ERRORS (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)

_Static_assert(PWM_CYCLES_PER_JOG > 0 && PWM_CYCLES_PER_JOG <= 65536,
               "Jog duration must fit the TIM1 repetition counter.");

static const char commands[] =
    "M1 bench, 20 kHz. arm then f/r or run f/run r within 5 s; s stop; ! immediate stop;\r\n"
    "status or Enter: state; e encoder; m monitor; ? help.\r\n";

static void set_direction(uint32_t pins_high)
{
    /* One BSRR write avoids a transient opposite-direction command. */
    GPIOB->BSRR = pins_high | ((DIR_PINS & ~pins_high) << 16U);
}

system_status_t pre_system_init_hook(void)
{
    /* Hold PWM low before driving either direction pin. */
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB);
    LL_GPIO_ResetOutputPin(GPIOA, PWM_PIN);
    LL_GPIO_SetPinOutputType(GPIOA, PWM_PIN, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinMode(GPIOA, PWM_PIN, LL_GPIO_MODE_OUTPUT);
    set_direction(0U);
    LL_GPIO_SetPinOutputType(GPIOB, DIR_PINS, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinMode(GPIOB, DIR_A_PIN, LL_GPIO_MODE_OUTPUT);
    LL_GPIO_SetPinMode(GPIOB, DIR_B_PIN, LL_GPIO_MODE_OUTPUT);
    return SYSTEM_OK;
}

static bool prepare_timers(void)
{
    const uint32_t period_ticks = LL_TIM_GetAutoReload(TIM1) + 1U;
    const uint32_t timer_clock = HAL_RCC_TIM_GetKernelClkFreq(TIM1);
    const uint32_t expected_compare = period_ticks
                                    - period_ticks * PWM_DUTY_PERCENT / 100U;

    /* Refuse to arm if the generated settings would change the burst.
       PWM2 holds PA8 low when the final update resets CNT and clears CEN. */
    if (period_ticks < 100U || period_ticks > 65536U
        || timer_clock != PWM_HZ * period_ticks || LL_TIM_GetPrescaler(TIM1) != 0U
        || !LL_TIM_IsEnabledOnePulseMode(TIM1)
        || LL_TIM_GetRepetitionCounter(TIM1) != PWM_CYCLES_PER_JOG - 1U
        || LL_TIM_OC_GetMode(TIM1, LL_TIM_CHANNEL_CH1) != LL_TIM_OCMODE_PWM2
        || LL_TIM_OC_GetCompareCH1(TIM1) != expected_compare
        || LL_TIM_OC_GetPolarity(TIM1, LL_TIM_CHANNEL_CH1) != LL_TIM_OCPOLARITY_HIGH
        || LL_TIM_GetClockSource(TIM2) != LL_TIM_CLK_ENCODER_X4_TI12)
    {
        return false;
    }

    LL_DBGMCU_APB2_GRP1_UnFreezePeriph(LL_DBGMCU_TIM1_STOP);
    LL_TIM_GenerateEvent_UPDATE(TIM1);
    LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH1);
    LL_TIM_EnableAllOutputs(TIM1);

    LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
    LL_TIM_EnableCounter(TIM2);
    return true;
}

/* Scheduled from the main loop so sending a report never waits for TXE.
   The cursors wrap at 256; an empty slot distinguishes full from empty. */
static uint8_t uart_tx[UINT8_MAX + 1U];
static uint8_t uart_tx_read;
static uint8_t uart_tx_write;
static bool uart_reply_dropped;
static const char rx_error_stop[] = "STOP RX ERROR\r\n";

static bool uart_enqueue(const char *text, size_t reserve)
{
    const uint8_t free_bytes = (uint8_t)(uart_tx_read - uart_tx_write - 1U);
    if (strlen(text) + reserve > free_bytes)
    {
        return false;
    }

    while (*text != '\0')
    {
        uart_tx[uart_tx_write++] = (uint8_t)*text++;
    }
    return true;
}

static void uart_write(const char *text)
{
    if (!uart_enqueue(text, sizeof(rx_error_stop) - 1U))
    {
        uart_reply_dropped = true;
    }
}

static void uart_write_stop(const char *text)
{
    if (!uart_enqueue(text, 0U))
    {
        /* Repeated stops filled the reserve. Start a fresh line for the latest stop. */
        uart_tx_read = uart_tx_write;
        (void)uart_enqueue("\r\n", 0U);
        (void)uart_enqueue(text, 0U);
        uart_reply_dropped = true;
    }
}

static void uart_service_tx(void)
{
    if (uart_reply_dropped && uart_tx_read == uart_tx_write)
    {
        uart_reply_dropped = false;
        uart_write("BUSY: serial output full; check status\r\n");
    }
    if (uart_tx_read != uart_tx_write && LL_USART_IsActiveFlag_TXE_TXFNF(USART2))
    {
        LL_USART_TransmitData8(USART2, uart_tx[uart_tx_read++]);
    }
}

static uint8_t read_encoder_inputs(void)
{
    /* PA0 is A (bit 0), PA1 is B (bit 1), read after the level shifter. */
    return (uint8_t)(LL_GPIO_ReadInputPort(GPIOA) & (LL_GPIO_PIN_0 | LL_GPIO_PIN_1));
}

static void service_encoder_monitor(bench_control_t *bench, uint32_t now)
{
    bench_monitor_observe(bench, read_encoder_inputs());

    bench_encoder_sample_t sample;
    if (!uart_reply_dropped && uart_tx_read == uart_tx_write && bench_monitor_take(bench, now, &sample))
    {
        char line[96];
        (void)snprintf(line, sizeof(line), "MON cnt=%ld d=%ld A=%lu B=%lu ab=%u%u\r\n",
                       (long)sample.count, (long)sample.delta, (unsigned long)sample.a_edges,
                       (unsigned long)sample.b_edges, (unsigned)(sample.ab & 1U),
                       (unsigned)((sample.ab >> 1U) & 1U));
        uart_write(line);
    }
}

static void stop_pwm(void)
{
    LL_TIM_DisableCounter(TIM1);
    LL_TIM_EnableOnePulseMode(TIM1);
    LL_TIM_GenerateEvent_UPDATE(TIM1);
    set_direction(0U);
}

static void start_pwm(bool forward, bool continuous)
{
    stop_pwm();
    if (continuous)
    {
        LL_TIM_DisableOnePulseMode(TIM1);
    }
    set_direction(forward ? DIR_B_PIN : DIR_A_PIN);
    LL_TIM_EnableCounter(TIM1);
}

static void apply_event(bench_control_t *bench, bench_event_t event, uint32_t now)
{
    switch (event)
    {
        case BENCH_FORWARD:
        case BENCH_REVERSE:
            start_pwm(event == BENCH_FORWARD, false);
            uart_write(event == BENCH_FORWARD ? "JOG F\r\n" : "JOG R\r\n");
            break;
        case BENCH_RUN_FORWARD:
        case BENCH_RUN_REVERSE:
            start_pwm(event == BENCH_RUN_FORWARD, true);
            uart_write(event == BENCH_RUN_FORWARD ? "RUN F\r\n" : "RUN R\r\n");
            break;
        case BENCH_BRAKE:
        case BENCH_UART_ERROR:
            stop_pwm();
            uart_write_stop(event == BENCH_UART_ERROR ? rx_error_stop : "STOP\r\n");
            break;
        case BENCH_ARMED:
            uart_write("ARMED, send f/r or run f/run r within 5 s\r\n");
            break;
        case BENCH_ENCODER:
        {
            char line[34];
            const int32_t count = (int32_t)LL_TIM_GetCounter(TIM2);
            (void)snprintf(line, sizeof(line), "ENC %ld\r\n", (long)count);
            uart_write(line);
            break;
        }
        case BENCH_MONITOR_TOGGLE:
            stop_pwm();
            uart_write(bench_monitor_toggle(bench, now, read_encoder_inputs())
                       ? "MON ON (10 Hz, motion disabled)\r\n" : "MON OFF\r\n");
            break;
        case BENCH_HELP:
            uart_write(commands);
            break;
        case BENCH_STATUS:
        case BENCH_WAIT:
        {
            static const char *const states[] = {
                [BENCH_DISARMED] = "IDLE", [BENCH_READY] = "ARMED",
                [BENCH_JOGGING] = "JOG", [BENCH_RUNNING] = "RUN"
            };
            const bench_arm_wait_t wait = bench_arm_wait(bench, now);
            char line[96];
            if (event == BENCH_WAIT)
            {
                (void)snprintf(line, sizeof(line), "WAIT stop_ms=%lu encoder_ms=%lu; retry arm\r\n",
                               (unsigned long)wait.stop_ms, (unsigned long)wait.encoder_ms);
            }
            else
            {
                (void)snprintf(line, sizeof(line), "STATUS state=%s monitor=%u stop_ms=%lu encoder_ms=%lu\r\n",
                               states[bench->state], (unsigned)bench->monitor.enabled,
                               (unsigned long)wait.stop_ms, (unsigned long)wait.encoder_ms);
            }
            uart_write(line);
            break;
        }
        case BENCH_BUSY:
            uart_write("BUSY: motor active; send s or ! to stop\r\n");
            break;
        case BENCH_ARM_REQUIRED:
            uart_write("REJECTED: send arm first\r\n");
            break;
        case BENCH_MONITOR_ACTIVE:
            uart_write("REJECTED: exit monitor with m\r\n");
            break;
        case BENCH_REJECTED:
            uart_write("REJECTED: invalid command; ? help\r\n");
            break;
        case BENCH_NO_EVENT:
            break;
    }
}

_Noreturn void motor_bench_run(void)
{
    if (!prepare_timers())
    {
        stop_pwm();
        uart_write("STOP: CubeMX2 timer configuration does not match the bench firmware\r\n");
        for (;;)
        {
            uart_service_tx();
        }
    }

    bench_control_t bench;
    bench_reset(&bench, HAL_GetTick(), LL_TIM_GetCounter(TIM2));
    uart_write(commands);

    for (;;)
    {
        const uint32_t now = HAL_GetTick();
        const bench_event_t due = bench_poll(&bench, now, LL_TIM_GetCounter(TIM2),
                                             LL_TIM_IsEnabledCounter(TIM1) != 0U);
        apply_event(&bench, due, now);

        const uint32_t status = USART2->ISR;
        if ((status & UART_ERRORS) != 0U)
        {
            LL_USART_RequestRxDataFlush(USART2);
            USART2->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
            apply_event(&bench, bench_uart_error(&bench, now), now);
        }
        else if (LL_USART_IsActiveFlag_RXNE_RXFNE(USART2))
        {
            const bench_event_t received = bench_receive(&bench, LL_USART_ReceiveData8(USART2), now);
            apply_event(&bench, received, now);
        }
        if (bench.monitor.enabled)
        {
            service_encoder_monitor(&bench, now);
        }
        uart_service_tx();
    }
}
