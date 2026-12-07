#include "motor_bench_control.h"

#include <string.h>

enum { REARM_MS = 1000, ENCODER_QUIET_MS = 300, MONITOR_PERIOD_MS = 100 };

static bool motor_is_active(const bench_control_t *bench)
{
    return bench->state == BENCH_JOGGING || bench->state == BENCH_RUNNING;
}

static void disarm(bench_control_t *bench, uint32_t now)
{
    if (motor_is_active(bench))
    {
        bench->stopped_at = now;
    }
    bench->state = BENCH_DISARMED;
}

bench_arm_wait_t bench_arm_wait(const bench_control_t *bench, uint32_t now)
{
    const uint32_t stopped_ms = now - bench->stopped_at;
    const uint32_t quiet_ms = now - bench->encoder_changed_at;
    return (bench_arm_wait_t){
        .stop_ms = stopped_ms < REARM_MS ? REARM_MS - stopped_ms : 0U,
        .encoder_ms = quiet_ms < ENCODER_QUIET_MS ? ENCODER_QUIET_MS - quiet_ms : 0U
    };
}

static bool can_arm(const bench_control_t *bench, uint32_t now)
{
    const bench_arm_wait_t wait = bench_arm_wait(bench, now);
    return wait.stop_ms == 0U && wait.encoder_ms == 0U;
}

void bench_reset(bench_control_t *bench, uint32_t now, uint32_t encoder_count)
{
    *bench = (bench_control_t){
        .state = BENCH_DISARMED,
        .target = BENCH_TARGET_M1,
        .stopped_at = now,
        .encoder_changed_at = now,
        .encoder_count = encoder_count
    };
}

bench_event_t bench_poll(bench_control_t *bench, uint32_t now, uint32_t encoder_count,
                         bool pwm_running)
{
    if (encoder_count != bench->encoder_count)
    {
        bench->encoder_count = encoder_count;
        bench->encoder_changed_at = now;
    }

    const bool jog_timed_out = bench->state == BENCH_JOGGING
                            && now - bench->started_at >= BENCH_JOG_MS;
    if (motor_is_active(bench) && (!pwm_running || jog_timed_out))
    {
        disarm(bench, now);
        bench->line_length = 0U;
        return BENCH_BRAKE;
    }
    if (bench->state == BENCH_READY
        && (!can_arm(bench, now) || now - bench->armed_at >= BENCH_ARM_MS))
    {
        disarm(bench, now);
    }
    return BENCH_NO_EVENT;
}

static bench_event_t handle_line(bench_control_t *bench, uint32_t now)
{
    const char *command = bench->line;
    if (strcmp(command, "s") == 0)
    {
        disarm(bench, now);
        return BENCH_BRAKE;
    }
    if (strcmp(command, "e") == 0)
    {
        return BENCH_ENCODER;
    }
    if (strcmp(command, "?") == 0)
    {
        return BENCH_HELP;
    }
    if (strcmp(command, "status") == 0)
    {
        return BENCH_STATUS;
    }
    if (motor_is_active(bench))
    {
        return BENCH_BUSY;
    }
    if (strcmp(command, "m") == 0)
    {
        return BENCH_MONITOR_TOGGLE;
    }

    static const char *const targets[] = {
        [BENCH_TARGET_M1] = "m1",
        [BENCH_TARGET_M2] = "m2",
        [BENCH_TARGET_BOTH] = "both"
    };
    for (unsigned i = 0; i < sizeof(targets) / sizeof(targets[0]); ++i)
    {
        if (strcmp(command, targets[i]) == 0)
        {
            disarm(bench, now);
            bench->target = (bench_target_t)i;
            return BENCH_TARGET_SELECTED;
        }
    }

    const bool arm = strcmp(command, "arm") == 0;
    const bool continuous = strncmp(command, "run ", 4U) == 0;
    const char *direction = continuous ? command + 4U : command;
    const bool forward = strcmp(direction, "f") == 0;
    const bool reverse = strcmp(direction, "r") == 0;
    if (!arm && !forward && !reverse)
    {
        disarm(bench, now);
        return BENCH_REJECTED;
    }
    if (bench->monitor.enabled)
    {
        return BENCH_MONITOR_ACTIVE;
    }
    if (!can_arm(bench, now))
    {
        disarm(bench, now);
        return BENCH_WAIT;
    }
    if (arm)
    {
        bench->state = BENCH_READY;
        bench->armed_at = now;
        return BENCH_ARMED;
    }
    if (bench->state != BENCH_READY || now - bench->armed_at >= BENCH_ARM_MS)
    {
        disarm(bench, now);
        return BENCH_ARM_REQUIRED;
    }
    if (continuous)
    {
        bench->state = BENCH_RUNNING;
        return forward ? BENCH_RUN_FORWARD : BENCH_RUN_REVERSE;
    }

    bench->state = BENCH_JOGGING;
    bench->started_at = now;
    return forward ? BENCH_FORWARD : BENCH_REVERSE;
}

bench_event_t bench_receive(bench_control_t *bench, uint8_t byte, uint32_t now)
{
    if (byte == '!')
    {
        /* Stop even if a partial or invalid line is pending. */
        disarm(bench, now);
        bench->stopped_at = now;
        bench->line_length = 0U;
        bench->discard_line = false;
        bench->previous_cr = false;
        return BENCH_BRAKE;
    }
    const bool follows_cr = bench->previous_cr;
    bench->previous_cr = byte == '\r';
    if (byte == '\n' && follows_cr)
    {
        return BENCH_NO_EVENT;
    }
    if (byte == '\r' || byte == '\n')
    {
        if (bench->discard_line)
        {
            bench->discard_line = false;
            return BENCH_NO_EVENT;
        }
        if (bench->line_length == 0U)
        {
            return BENCH_STATUS;
        }
        bench->line[bench->line_length] = '\0';
        bench->line_length = 0U;
        return handle_line(bench, now);
    }
    if (bench->discard_line)
    {
        return BENCH_NO_EVENT;
    }
    if (byte < 0x20U || byte > 0x7EU || bench->line_length == sizeof(bench->line) - 1U)
    {
        const bool moving = motor_is_active(bench);
        disarm(bench, now);
        bench->line_length = 0U;
        bench->discard_line = true;
        return moving ? BENCH_BRAKE : BENCH_REJECTED;
    }
    bench->line[bench->line_length++] = (char)byte;
    return BENCH_NO_EVENT;
}

bench_event_t bench_uart_error(bench_control_t *bench, uint32_t now)
{
    disarm(bench, now);
    bench->line_length = 0U;
    bench->discard_line = true;
    bench->previous_cr = false;
    return BENCH_UART_ERROR;
}


bool bench_monitor_toggle(bench_control_t *bench, uint32_t now, uint8_t ab)
{
    const bool enabled = !bench->monitor.enabled;
    disarm(bench, now);
    bench->monitor = (bench_monitor_t){
        .report_at = now,
        .previous_count = bench->encoder_count,
        .ab = ab,
        .enabled = enabled
    };
    return enabled;
}

void bench_monitor_observe(bench_control_t *bench, uint8_t ab)
{
    bench_monitor_t *monitor = &bench->monitor;
    if (monitor->enabled)
    {
        const uint8_t changed = monitor->ab ^ ab;
        monitor->a_edges += (changed & 1U) != 0U;
        monitor->b_edges += (changed & 2U) != 0U;
        monitor->ab = ab;
    }
}

static int32_t signed_count(uint32_t count)
{
    return count <= INT32_MAX ? (int32_t)count : -1 - (int32_t)(UINT32_MAX - count);
}

bool bench_monitor_take(bench_control_t *bench, uint32_t now, bench_encoder_sample_t *sample)
{
    bench_monitor_t *monitor = &bench->monitor;
    if (!monitor->enabled || now - monitor->report_at < MONITOR_PERIOD_MS)
    {
        return false;
    }
    *sample = (bench_encoder_sample_t){
        .count = signed_count(bench->encoder_count),
        .delta = signed_count(bench->encoder_count - monitor->previous_count),
        .a_edges = monitor->a_edges,
        .b_edges = monitor->b_edges,
        .ab = monitor->ab
    };
    monitor->report_at = now;
    monitor->previous_count = bench->encoder_count;
    monitor->a_edges = 0U;
    monitor->b_edges = 0U;
    return true;
}
