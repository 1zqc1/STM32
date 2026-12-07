#ifndef MOTOR_BENCH_CONTROL_H
#define MOTOR_BENCH_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

enum { BENCH_JOG_MS = 200, BENCH_ARM_MS = 5000 };

typedef enum
{
    BENCH_NO_EVENT,
    BENCH_ARMED,
    BENCH_FORWARD,
    BENCH_REVERSE,
    BENCH_RUN_FORWARD,
    BENCH_RUN_REVERSE,
    BENCH_BRAKE,
    BENCH_ENCODER,
    BENCH_MONITOR_TOGGLE,
    BENCH_HELP,
    BENCH_STATUS,
    BENCH_TARGET_SELECTED,
    BENCH_BUSY,
    BENCH_WAIT,
    BENCH_ARM_REQUIRED,
    BENCH_MONITOR_ACTIVE,
    BENCH_REJECTED,
    BENCH_UART_ERROR
} bench_event_t;

typedef enum
{
    BENCH_DISARMED,
    BENCH_READY,
    BENCH_JOGGING,
    BENCH_RUNNING
} bench_state_t;

typedef enum
{
    BENCH_TARGET_M1,
    BENCH_TARGET_M2,
    BENCH_TARGET_BOTH
} bench_target_t;

typedef struct
{
    uint32_t report_at;
    uint32_t previous_count;
    uint32_t a_edges;
    uint32_t b_edges;
    uint8_t ab;
    bool enabled;
} bench_monitor_t;

typedef struct
{
    int32_t count;
    int32_t delta;
    uint32_t a_edges;
    uint32_t b_edges;
    uint8_t ab;
} bench_encoder_sample_t;

typedef struct
{
    uint32_t stop_ms;
    uint32_t encoder_ms;
} bench_arm_wait_t;

typedef struct
{
    bench_state_t state;
    bench_target_t target;
    bench_monitor_t monitor;
    uint32_t armed_at;
    uint32_t started_at;
    uint32_t stopped_at;
    uint32_t encoder_changed_at;
    uint32_t encoder_count;
    char line[8];
    uint8_t line_length;
    bool discard_line;
    bool previous_cr;
} bench_control_t;

void bench_reset(bench_control_t *bench, uint32_t now, uint32_t encoder_count);
bench_arm_wait_t bench_arm_wait(const bench_control_t *bench, uint32_t now);
bench_event_t bench_poll(bench_control_t *bench, uint32_t now, uint32_t encoder_count,
                         bool pwm_running);
bench_event_t bench_receive(bench_control_t *bench, uint8_t byte, uint32_t now);
bench_event_t bench_uart_error(bench_control_t *bench, uint32_t now);
bool bench_monitor_toggle(bench_control_t *bench, uint32_t now, uint8_t ab);
void bench_monitor_observe(bench_control_t *bench, uint8_t ab);
bool bench_monitor_take(bench_control_t *bench, uint32_t now, bench_encoder_sample_t *sample);

#endif
