#ifndef ENCODER_POWER_TEST_POLICY_H
#define ENCODER_POWER_TEST_POLICY_H
#include <stdint.h>

#define ENCODER_POWER_TEST_DUTY 16
#define ENCODER_POWER_TEST_HIGH_RIGHT_DUTY 20
#define ENCODER_POWER_TEST_PHASES 4u
#define ENCODER_POWER_TEST_DURATION_MS 3000u
#define ENCODER_POWER_TEST_POLL_MS 5u
#define ENCODER_POWER_TEST_MAX_GAP_MS 30u
#define ENCODER_POWER_TEST_PROGRESS_MS 1000u

/* Pure stop policy. No navigation or encoder direction assumptions: swapping
 * signal pairs can invert the software-normalised sign. */
typedef enum {
    EPT_RUNNING, EPT_RELEASED, EPT_COMPLETE, EPT_INVALID,
    EPT_LOOP_LATE, EPT_NO_PROGRESS, EPT_COMMAND_FAILED
} EncoderPowerTestResult;

/* Phase 0=left, 1=right, 2=both 16/16, 3=both 16/20.
 * Bits select encoder inputs. Duties are nominal; driver gain still applies. */
static inline unsigned encoder_power_test_inputs(unsigned phase, unsigned swapped)
{
    return phase >= 2u ? 3u : 1u << (phase ^ swapped);
}

static inline unsigned encoder_power_test_left_duty(unsigned phase)
{
    return phase == 1u ? 0u : ENCODER_POWER_TEST_DUTY;
}

static inline unsigned encoder_power_test_right_duty(unsigned phase)
{
    return phase == 0u ? 0u : phase == 3u ?
        ENCODER_POWER_TEST_HIGH_RIGHT_DUTY : ENCODER_POWER_TEST_DUTY;
}

/* A moving wheel must not conceal a stalled/miswired second wheel. */
static inline uint32_t encoder_power_test_progress_age(
    unsigned mask, uint32_t now, const uint32_t progress_at[2])
{
    uint32_t age = 0;
    for (unsigned wheel = 0; wheel < 2; ++wheel) {
        uint32_t elapsed = now - progress_at[wheel];
        if ((mask & (1u << wheel)) && elapsed > age) age = elapsed;
    }
    return age;
}

static inline EncoderPowerTestResult encoder_power_test_check(
    unsigned held, unsigned valid, uint32_t elapsed, uint32_t gap,
    uint32_t since_progress)
{
    if (!valid) return EPT_INVALID;
    if (!held) return EPT_RELEASED;
    if (gap > ENCODER_POWER_TEST_MAX_GAP_MS) return EPT_LOOP_LATE;
    if (since_progress >= ENCODER_POWER_TEST_PROGRESS_MS) return EPT_NO_PROGRESS;
    if (elapsed >= ENCODER_POWER_TEST_DURATION_MS) return EPT_COMPLETE;
    return EPT_RUNNING;
}
#endif
