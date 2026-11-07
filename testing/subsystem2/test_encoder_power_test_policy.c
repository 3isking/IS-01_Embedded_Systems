#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem2/encoder_power_test_policy.h"

int main(void)
{
    assert(encoder_power_test_check(1, 1, 0, 0, 0) == EPT_RUNNING);
    assert(encoder_power_test_check(0, 1, 50, 5, 0) == EPT_RELEASED);
    assert(encoder_power_test_check(1, 0, 50, 5, 0) == EPT_INVALID);
    assert(encoder_power_test_check(1, 1, 50, 31, 0) == EPT_LOOP_LATE);
    assert(encoder_power_test_check(1, 1, 1000, 5, 1000) == EPT_NO_PROGRESS);
    assert(encoder_power_test_check(1, 1, 2999, 5, 999) == EPT_RUNNING);
    assert(encoder_power_test_check(1, 1, 3000, 5, 0) == EPT_COMPLETE);
    assert(encoder_power_test_check(1, 0, 3000, 5, 0) == EPT_INVALID);
    assert(encoder_power_test_check(0, 1, 3000, 5, 0) == EPT_RELEASED);
    assert(encoder_power_test_inputs(0, 0) == 1);
    assert(encoder_power_test_inputs(1, 0) == 2);
    assert(encoder_power_test_inputs(0, 1) == 2);
    assert(encoder_power_test_inputs(1, 1) == 1);
    assert(encoder_power_test_inputs(2, 0) == 3);
    assert(encoder_power_test_inputs(2, 1) == 3);
    assert(encoder_power_test_inputs(3, 0) == 3);
    assert(encoder_power_test_inputs(3, 1) == 3);
    const unsigned left_duty[] = {16, 0, 16, 16};
    const unsigned right_duty[] = {0, 16, 16, 20};
    assert(ENCODER_POWER_TEST_PHASES == 4);
    for (unsigned phase = 0; phase < ENCODER_POWER_TEST_PHASES; ++phase) {
        assert(encoder_power_test_left_duty(phase) == left_duty[phase]);
        assert(encoder_power_test_right_duty(phase) == right_duty[phase]);
    }
    uint32_t progress[2] = {1000, 0};
    assert(encoder_power_test_progress_age(1, 1000, progress) == 0);
    assert(encoder_power_test_check(1, 1, 1000, 5,
        encoder_power_test_progress_age(3, 1000, progress)) == EPT_NO_PROGRESS);
    progress[0] = 0; progress[1] = 1000;
    assert(encoder_power_test_check(1, 1, 1000, 5,
        encoder_power_test_progress_age(3, 1000, progress)) == EPT_NO_PROGRESS);
    progress[0] = 995;
    assert(encoder_power_test_check(1, 1, 1000, 5,
        encoder_power_test_progress_age(3, 1000, progress)) == EPT_RUNNING);
    progress[0] = UINT32_MAX - 4u; progress[1] = 3;
    assert(encoder_power_test_progress_age(3, 5, progress) == 10);
    puts("Encoder power test stop policy passed (single/both, independent progress, wrap).");
    return 0;
}
