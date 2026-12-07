#include "motor_bench_control.h"

#include <assert.h>
#include <stdio.h>

static bench_event_t send_line(bench_control_t *bench, const char *line, uint32_t now)
{
    for (; *line != '\0'; ++line)
    {
        assert(bench_receive(bench, (uint8_t)*line, now) == BENCH_NO_EVENT);
    }
    return bench_receive(bench, '\r', now);
}


static void test_encoder_monitor(void)
{
    bench_control_t bench;
    bench_encoder_sample_t sample;
    const uint32_t start = UINT32_MAX - 50U;
    const uint32_t initial_count = UINT32_MAX - 1U;

    bench_reset(&bench, start - 1000U, initial_count);
    assert(!bench_monitor_take(&bench, start, &sample));
    assert(send_line(&bench, "arm", start) == BENCH_ARMED);
    assert(send_line(&bench, "m", start) == BENCH_MONITOR_TOGGLE);
    assert(bench_monitor_toggle(&bench, start, 0U));
    assert(bench.state == BENCH_DISARMED);
    assert(send_line(&bench, "arm", start) == BENCH_MONITOR_ACTIVE);
    assert(send_line(&bench, "f", start) == BENCH_MONITOR_ACTIVE);
    assert(send_line(&bench, "e", start) == BENCH_ENCODER);
    assert(send_line(&bench, "s", start) == BENCH_BRAKE);

    /* A full quadrature cycle crosses both the counter and tick wrap. */
    bench_monitor_observe(&bench, 1U);
    bench_monitor_observe(&bench, 3U);
    bench_monitor_observe(&bench, 2U);
    bench_monitor_observe(&bench, 0U);
    assert(bench_poll(&bench, start + 99U, 2U, false) == BENCH_NO_EVENT);
    assert(!bench_monitor_take(&bench, start + 99U, &sample));
    assert(bench_monitor_take(&bench, start + 100U, &sample));
    assert(sample.count == 2 && sample.delta == 4);
    assert(sample.a_edges == 2U && sample.b_edges == 2U && sample.ab == 0U);

    /* Repeat reads at the same logic level do not create new edges. */
    bench_monitor_observe(&bench, 0U);
    assert(bench_monitor_take(&bench, start + 200U, &sample));
    assert(sample.delta == 0 && sample.a_edges == 0U && sample.b_edges == 0U);

    bench_monitor_observe(&bench, 2U);
    bench_monitor_observe(&bench, 3U);
    bench_monitor_observe(&bench, 1U);
    bench_monitor_observe(&bench, 0U);
    assert(bench_poll(&bench, start + 300U, UINT32_MAX - 1U, false) == BENCH_NO_EVENT);
    assert(bench_monitor_take(&bench, start + 300U, &sample));
    assert(sample.count == -2 && sample.delta == -4);
    assert(sample.a_edges == 2U && sample.b_edges == 2U);
    assert(!bench_monitor_toggle(&bench, start + 300U, sample.ab));
    assert(!bench_monitor_take(&bench, start + 400U, &sample));

    bench_reset(&bench, 0U, 0U);
    assert(send_line(&bench, "arm", 1000U) == BENCH_ARMED);
    assert(send_line(&bench, "f", 1001U) == BENCH_FORWARD);
    assert(send_line(&bench, "m", 1002U) == BENCH_BUSY);
    assert(send_line(&bench, "s", 1003U) == BENCH_BRAKE);
}

static void test_continuous_motion(void)
{
    bench_control_t bench;
    const uint32_t start = 1000U;
    const uint32_t stop = start + 60000U;

    bench_reset(&bench, 0U, 0U);
    assert(send_line(&bench, "run f", start) == BENCH_ARM_REQUIRED);
    assert(send_line(&bench, "arm", start) == BENCH_ARMED);
    assert(send_line(&bench, "run f", start + 1U) == BENCH_RUN_FORWARD);
    assert(bench.state == BENCH_RUNNING);
    assert(bench_poll(&bench, stop, 7U, true) == BENCH_NO_EVENT);
    assert(send_line(&bench, "run r", stop) == BENCH_BUSY);
    assert(send_line(&bench, "s", stop) == BENCH_BRAKE);
    assert(bench.state == BENCH_DISARMED);
    assert(send_line(&bench, "arm", stop + 999U) == BENCH_WAIT);

    assert(send_line(&bench, "arm", stop + 1000U) == BENCH_ARMED);
    assert(send_line(&bench, "run r", stop + 1001U) == BENCH_RUN_REVERSE);
    assert(bench_uart_error(&bench, stop + 1010U) == BENCH_UART_ERROR);
    assert(bench.state == BENCH_DISARMED);
    assert(bench_receive(&bench, '\r', stop + 1010U) == BENCH_NO_EVENT);
    assert(send_line(&bench, "run f", stop + 1010U) == BENCH_WAIT);

    assert(send_line(&bench, "arm", stop + 2010U) == BENCH_ARMED);
    assert(send_line(&bench, "run r", stop + 2011U) == BENCH_RUN_REVERSE);
    assert(bench_poll(&bench, stop + 2012U, 7U, false) == BENCH_BRAKE);
    assert(bench.state == BENCH_DISARMED);

    assert(send_line(&bench, "arm", stop + 3012U) == BENCH_ARMED);
    assert(send_line(&bench, "run f", stop + 3013U) == BENCH_RUN_FORWARD);
    assert(bench_receive(&bench, 0x03U, stop + 3014U) == BENCH_BRAKE);
    assert(bench.state == BENCH_DISARMED);
}

static void test_serial_responsiveness(void)
{
    bench_control_t bench;
    const uint32_t boot = UINT32_MAX - 200U;
    bench_reset(&bench, boot, 0U);
    assert(send_line(&bench, "arm", boot + 250U) == BENCH_WAIT);
    const bench_arm_wait_t first = bench_arm_wait(&bench, boot + 250U);
    assert(first.stop_ms == 750U && first.encoder_ms == 50U);
    assert(bench_poll(&bench, boot + 990U, 1U, false) == BENCH_NO_EVENT);
    const bench_arm_wait_t moving = bench_arm_wait(&bench, boot + 1010U);
    assert(moving.stop_ms == 0U && moving.encoder_ms == 280U);
    assert(send_line(&bench, "status", boot + 1010U) == BENCH_STATUS);
    assert(bench_receive(&bench, '\n', boot + 1010U) == BENCH_NO_EVENT);
    assert(bench_receive(&bench, '\r', boot + 1011U) == BENCH_STATUS);
    assert(bench_receive(&bench, '\n', boot + 1011U) == BENCH_NO_EVENT);
    assert(bench_receive(&bench, '\n', boot + 1012U) == BENCH_STATUS);
    assert(send_line(&bench, "arm", boot + 1289U) == BENCH_WAIT);
    assert(send_line(&bench, "arm", boot + 1290U) == BENCH_ARMED);
    assert(send_line(&bench, "run f", boot + 1291U) == BENCH_RUN_FORWARD);
    assert(send_line(&bench, "?", boot + 1292U) == BENCH_HELP);
    assert(send_line(&bench, "e", boot + 1293U) == BENCH_ENCODER);
    assert(send_line(&bench, "status", boot + 1294U) == BENCH_STATUS);
    assert(send_line(&bench, "arm", boot + 1295U) == BENCH_BUSY);
    assert(bench.state == BENCH_RUNNING);
    assert(bench_receive(&bench, 'r', boot + 1296U) == BENCH_NO_EVENT);
    assert(bench_receive(&bench, '!', boot + 1296U) == BENCH_BRAKE);
    assert(bench.state == BENCH_DISARMED);
    assert(send_line(&bench, "status", boot + 1296U) == BENCH_STATUS);
    assert(send_line(&bench, "arm", boot + 1297U) == BENCH_WAIT);
    assert(bench_uart_error(&bench, boot + 1300U) == BENCH_UART_ERROR);
    assert(bench_receive(&bench, '!', boot + 1300U) == BENCH_BRAKE);
    assert(send_line(&bench, "e", boot + 1301U) == BENCH_ENCODER);
}

static void test_motor_target_selection(void)
{
    bench_control_t bench;
    bench_reset(&bench, 0U, 0U);
    assert(bench.target == BENCH_TARGET_M1);
    assert(send_line(&bench, "arm", 1000U) == BENCH_ARMED);
    assert(send_line(&bench, "m2", 1001U) == BENCH_TARGET_SELECTED);
    assert(bench.target == BENCH_TARGET_M2);
    assert(send_line(&bench, "f", 1002U) == BENCH_ARM_REQUIRED);
    assert(send_line(&bench, "arm", 1003U) == BENCH_ARMED);
    assert(send_line(&bench, "f", 1004U) == BENCH_FORWARD);
    assert(send_line(&bench, "both", 1005U) == BENCH_BUSY);
    assert(bench.target == BENCH_TARGET_M2);
    assert(bench_poll(&bench, 1204U, 0U, false) == BENCH_BRAKE);

    assert(send_line(&bench, "both", 1205U) == BENCH_TARGET_SELECTED);
    assert(bench.target == BENCH_TARGET_BOTH);
    assert(send_line(&bench, "arm", 2203U) == BENCH_WAIT);
    assert(send_line(&bench, "arm", 2204U) == BENCH_ARMED);
    assert(send_line(&bench, "run r", 2205U) == BENCH_RUN_REVERSE);
    assert(send_line(&bench, "m1", 2206U) == BENCH_BUSY);
    assert(bench.target == BENCH_TARGET_BOTH);
    assert(bench_receive(&bench, '!', 2207U) == BENCH_BRAKE);
    assert(bench.state == BENCH_DISARMED);
    assert(bench.target == BENCH_TARGET_BOTH);
    assert(send_line(&bench, "m1", 2208U) == BENCH_TARGET_SELECTED);
    assert(bench.target == BENCH_TARGET_M1);
}

int main(void)
{
    bench_control_t bench;

    bench_reset(&bench, 0U, 0U);
    assert(bench_poll(&bench, 0U, 0U, false) == BENCH_NO_EVENT);
    assert(send_line(&bench, "f", 0U) == BENCH_WAIT);
    assert(send_line(&bench, "arm", 999U) == BENCH_WAIT);
    assert(send_line(&bench, "arm", 1000U) == BENCH_ARMED);
    assert(bench_receive(&bench, '\n', 1000U) == BENCH_NO_EVENT);
    assert(send_line(&bench, "armf", 1000U) == BENCH_REJECTED);
    assert(send_line(&bench, "f", 1000U) == BENCH_ARM_REQUIRED);

    assert(send_line(&bench, "arm", 1000U) == BENCH_ARMED);
    assert(send_line(&bench, "f", 1001U) == BENCH_FORWARD);
    assert(send_line(&bench, "r", 1002U) == BENCH_BUSY);
    assert(bench_poll(&bench, 1001U + BENCH_JOG_MS - 1U, 0U, true) == BENCH_NO_EVENT);
    assert(bench_poll(&bench, 1001U + BENCH_JOG_MS, 0U, true) == BENCH_BRAKE);
    assert(send_line(&bench, "f", 2500U) == BENCH_ARM_REQUIRED);

    assert(send_line(&bench, "arm", 2500U) == BENCH_ARMED);
    assert(bench_poll(&bench, 2510U, 1U, false) == BENCH_NO_EVENT);
    assert(send_line(&bench, "r", 2511U) == BENCH_WAIT);
    assert(send_line(&bench, "arm", 3000U) == BENCH_ARMED);
    assert(send_line(&bench, "r", 3000U + BENCH_ARM_MS) == BENCH_ARM_REQUIRED);

    assert(send_line(&bench, "arm", 9000U) == BENCH_ARMED);
    assert(send_line(&bench, "r", 9001U) == BENCH_REVERSE);
    assert(bench_poll(&bench, 9050U, 2U, false) == BENCH_BRAKE);
    assert(send_line(&bench, "arm", 10100U) == BENCH_ARMED);
    assert(send_line(&bench, "f", 10100U) == BENCH_FORWARD);
    assert(send_line(&bench, "s", 10101U) == BENCH_BRAKE);

    assert(send_line(&bench, "arm", 12000U) == BENCH_ARMED);
    assert(bench_receive(&bench, 'f', 12000U) == BENCH_NO_EVENT);
    assert(bench_uart_error(&bench, 12001U) == BENCH_UART_ERROR);
    assert(bench_receive(&bench, '\n', 12002U) == BENCH_NO_EVENT);
    assert(send_line(&bench, "f", 12003U) == BENCH_ARM_REQUIRED);
    assert(send_line(&bench, "e", 12004U) == BENCH_ENCODER);

    assert(send_line(&bench, "arm", 12005U) == BENCH_ARMED);
    for (unsigned i = 0; i < 7; ++i)
    {
        assert(bench_receive(&bench, 'x', 12005U) == BENCH_NO_EVENT);
    }
    assert(bench_receive(&bench, 'x', 12005U) == BENCH_REJECTED);
    assert(bench_receive(&bench, 'f', 12005U) == BENCH_NO_EVENT);
    assert(bench_receive(&bench, '\r', 12005U) == BENCH_NO_EVENT);
    assert(send_line(&bench, "f", 12005U) == BENCH_ARM_REQUIRED);

    bench_reset(&bench, UINT32_MAX - 2000U, 0U);
    assert(send_line(&bench, "arm", UINT32_MAX - 10U) == BENCH_ARMED);
    assert(send_line(&bench, "f", UINT32_MAX - 5U) == BENCH_FORWARD);
    assert(bench_poll(&bench, 50U, 0U, true) == BENCH_NO_EVENT);
    assert(bench_poll(&bench, BENCH_JOG_MS - 6U, 0U, true) == BENCH_BRAKE);

    test_encoder_monitor();
    test_continuous_motion();
    test_serial_responsiveness();
    test_motor_target_selection();
    puts("Motor bench control and encoder monitor tests passed");
    return 0;
}
