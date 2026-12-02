#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../application/chassis/chassis_drawback.h"

static ChassisDrawBackInput_t MakeInput(
    float length_l, float length_r, float angle_l, float angle_r)
{
    ChassisDrawBackInput_t input;
    memset(&input, 0, sizeof(input));

    input.leg_length_m[0] = length_l;
    input.leg_length_m[1] = length_r;
    input.leg_angle_rad[0] = angle_l;
    input.leg_angle_rad[1] = angle_r;

    return input;
}

static void TestRetractRateAndDirection(void)
{
    const ChassisDrawBackConfig_t *config = ChassisDrawBack_Config();
    ChassisDrawBack_t draw_back;
    ChassisDrawBackInput_t input = MakeInput(0.30f, 0.30f, -1.2f, -1.2f);
    ChassisDrawBackOutput_t output;

    ChassisDrawBack_Reset(&draw_back);
    ChassisDrawBack_Start(&draw_back, &input, 1000U);
    assert(draw_back.state == CHASSIS_DRAWBACK_RETRACT);
    assert(fabsf(draw_back.length_reference_m[0] - 0.30f) < 1e-6f);
    assert(fabsf(draw_back.angle_reference_rad[0] + 1.2f) < 1e-6f);

    ChassisDrawBackState_e state =
        ChassisDrawBack_Update(&draw_back, &input, 1001U, 0.001f, &output);

    assert(state == CHASSIS_DRAWBACK_RETRACT);
    assert(fabsf(draw_back.length_reference_m[0] -
                 (0.30f - config->length_rate_mps * 0.001f)) < 1e-6f);
    assert(fabsf(draw_back.angle_reference_rad[0] -
                 (-1.2f + config->angle_rate_radps * 0.001f)) < 1e-6f);
    assert(output.leg_force_n[0] < 0.0f);
    assert(output.hip_torque_nm[0] < 0.0f);
}

static void StartAtTarget(ChassisDrawBack_t *draw_back)
{
    ChassisDrawBackInput_t input = MakeInput(0.185f, 0.185f, 0.0f, 0.0f);
    ChassisDrawBack_Start(draw_back, &input, 1000U);
    assert(draw_back->state == CHASSIS_DRAWBACK_RETRACT);
}

static void TestExitHoldAndGates(void)
{
    const ChassisDrawBackConfig_t *config = ChassisDrawBack_Config();
    ChassisDrawBack_t draw_back;
    ChassisDrawBackInput_t input = MakeInput(0.185f, 0.185f, 0.0f, 0.0f);
    ChassisDrawBackOutput_t output;

    StartAtTarget(&draw_back);
    ChassisDrawBackState_e state =
        ChassisDrawBack_Update(&draw_back, &input, 1001U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_SETTLE);

    state = ChassisDrawBack_Update(
        &draw_back, &input, 1001U + config->settle_hold_ms - 1U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_SETTLE);

    state = ChassisDrawBack_Update(
        &draw_back, &input, 1001U + config->settle_hold_ms, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_DONE);

    StartAtTarget(&draw_back);
    input = MakeInput(0.250f, 0.185f, 0.0f, 0.0f);
    state = ChassisDrawBack_Update(&draw_back, &input, 1001U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_RETRACT);

    StartAtTarget(&draw_back);
    input = MakeInput(0.230f, 0.185f, 0.0f, 0.0f);
    state = ChassisDrawBack_Update(&draw_back, &input, 1001U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_RETRACT);

    StartAtTarget(&draw_back);
    input = MakeInput(0.185f, 0.185f, 0.30f, 0.0f);
    state = ChassisDrawBack_Update(&draw_back, &input, 1001U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_RETRACT);

    StartAtTarget(&draw_back);
    input = MakeInput(0.185f, 0.185f, 0.0f, 0.0f);
    input.body_pitch_rad = 0.50f;
    state = ChassisDrawBack_Update(&draw_back, &input, 1001U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_RETRACT);

    StartAtTarget(&draw_back);
    input = MakeInput(0.185f, 0.185f, 0.0f, 0.0f);
    input.body_roll_error_rad = 0.40f;
    state = ChassisDrawBack_Update(&draw_back, &input, 1001U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_RETRACT);
}

static void TestTimeoutAndInvalidInput(void)
{
    const ChassisDrawBackConfig_t *config = ChassisDrawBack_Config();
    ChassisDrawBack_t draw_back;
    ChassisDrawBackInput_t input = MakeInput(0.30f, 0.30f, -1.2f, -1.2f);
    ChassisDrawBackOutput_t output;

    ChassisDrawBack_Reset(&draw_back);
    ChassisDrawBack_Start(&draw_back, &input, 1000U);
    ChassisDrawBackState_e state = ChassisDrawBack_Update(
        &draw_back, &input, 1000U + config->timeout_ms - 1U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_RETRACT);

    state = ChassisDrawBack_Update(
        &draw_back, &input, 1000U + config->timeout_ms, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_FAULT);

    draw_back.state = CHASSIS_DRAWBACK_RETRACT;
    input.leg_length_m[0] = 0.05f;
    state = ChassisDrawBack_Update(&draw_back, &input, 2000U, 0.001f, &output);
    assert(state == CHASSIS_DRAWBACK_FAULT);

    input = MakeInput(0.30f, 0.30f, NAN, -1.2f);
    ChassisDrawBack_Reset(&draw_back);
    ChassisDrawBack_Start(&draw_back, &input, 3000U);
    assert(draw_back.state == CHASSIS_DRAWBACK_FAULT);

    ChassisDrawBack_Reset(&draw_back);
    assert(draw_back.state == CHASSIS_DRAWBACK_IDLE);
}

int main(void)
{
    assert(fabsf(ChassisDrawBack_Config()->target_length_m - 0.185f) < 1e-6f);

    TestRetractRateAndDirection();
    TestExitHoldAndGates();
    TestTimeoutAndInvalidInput();

    puts("CHASSIS_DRAWBACK: rate limit, exit gates, timeout and validity passed");
    return 0;
}
