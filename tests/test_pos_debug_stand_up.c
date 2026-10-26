#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "../application/chassis/pos_debug_stand_up.h"

static const PosDebugStandUpConfig_s config = {
    .target_length = 0.18f,
    .takeover_length = 0.20f,
    .takeover_theta = 0.20f,
    .hold_ms = 100U,
    .min_length = 0.10f,
    .max_length = 0.40f,
    .length_kp = 250.0f,
    .length_kd = 20.0f,
    .max_force = 20.0f,
    .theta_kp = 2.0f,
    .theta_kd = 0.15f,
    .max_tp = 2.0f,
};

static void TestBothLegsAndContinuousHold(void)
{
    PosDebugStandUp_s state = {0};
    PosDebugStandUpLeg_s legs[2] = {
        {.length = 0.24f, .theta = -1.2f},
        {.length = 0.18f, .theta = 0.0f},
    };

    assert(!PosDebugStandUpUpdate(&state, true, 1000U, legs, &config));
    assert(state.state == POS_DEBUG_STAND_UP_PREPARE);

    /* An acceptable average must never hide one long leg or opposing angles. */
    legs[0].length = 0.24f;
    legs[1].length = 0.15f;
    legs[0].theta = legs[1].theta = 0.0f;
    assert(!PosDebugStandUpUpdate(&state, true, 2000U, legs, &config));
    legs[0].length = legs[1].length = 0.20f;
    legs[0].theta = -0.30f;
    legs[1].theta = 0.30f;
    assert(!PosDebugStandUpUpdate(&state, true, 3000U, legs, &config));

    /* Exactly 0.20 m / +/-0.20 rad qualifies, but not before a full 100 ms. */
    legs[0].theta = -0.20f;
    legs[1].theta = 0.20f;
    assert(!PosDebugStandUpUpdate(&state, true, 4000U, legs, &config));
    assert(!PosDebugStandUpUpdate(&state, true, 4099U, legs, &config));

    /* Leaving the window restarts the hold; elapsed time cannot accumulate. */
    legs[1].theta = 0.201f;
    assert(!PosDebugStandUpUpdate(&state, true, 4100U, legs, &config));
    legs[1].theta = 0.20f;
    assert(!PosDebugStandUpUpdate(&state, true, 4200U, legs, &config));
    assert(!PosDebugStandUpUpdate(&state, true, 4299U, legs, &config));
    assert(PosDebugStandUpUpdate(&state, true, 4300U, legs, &config));
    assert(state.state == POS_DEBUG_STAND_UP_LQR);

    /* Normal LQR extension to the upper switch's 0.35 m must stay in LQR. */
    legs[0].length = legs[1].length = 0.35f;
    assert(!PosDebugStandUpUpdate(&state, true, 4400U, legs, &config));
    assert(state.state == POS_DEBUG_STAND_UP_LQR);

    /* SAFE, an exception or another mode resets the entire entry sequence. */
    assert(!PosDebugStandUpUpdate(&state, false, 4500U, legs, &config));
    assert(state.state == POS_DEBUG_STAND_UP_IDLE);
    legs[0].length = legs[1].length = 0.18f;
    assert(!PosDebugStandUpUpdate(&state, true, 4600U, legs, &config));
    assert(state.state == POS_DEBUG_STAND_UP_PREPARE);
    assert(!PosDebugStandUpUpdate(&state, true, 4699U, legs, &config));
    assert(PosDebugStandUpUpdate(&state, true, 4700U, legs, &config));
}

static void TestInvalidFeedbackAndClockWrap(void)
{
    PosDebugStandUp_s state = {0};
    PosDebugStandUpLeg_s legs[2] = {
        {.length = 0.18f}, {.length = 0.18f},
    };

    /* Tick zero is a valid start time, not an uninitialized timer sentinel. */
    assert(!PosDebugStandUpUpdate(&state, true, 0U, legs, &config));
    assert(!PosDebugStandUpUpdate(&state, true, 99U, legs, &config));
    assert(PosDebugStandUpUpdate(&state, true, 100U, legs, &config));
    PosDebugStandUpUpdate(&state, false, 101U, legs, &config);

    assert(!PosDebugStandUpUpdate(&state, true, UINT32_MAX - 49U, legs, &config));
    assert(!PosDebugStandUpUpdate(&state, true, 49U, legs, &config));
    assert(PosDebugStandUpUpdate(&state, true, 50U, legs, &config));
    PosDebugStandUpUpdate(&state, false, 51U, legs, &config);

    assert(!PosDebugStandUpUpdate(&state, true, 1000U, legs, &config));
    legs[1].theta = NAN;
    assert(!PosDebugStandUpUpdate(&state, true, 1100U, legs, &config));
    legs[1].theta = 0.0f;
    assert(!PosDebugStandUpUpdate(&state, true, 1200U, legs, &config));
    legs[1].length = 0.0f;
    assert(!PosDebugStandUpUpdate(&state, true, 1300U, legs, &config));
    legs[1].length = 0.18f;
    legs[1].theta_rate = INFINITY;
    assert(!PosDebugStandUpUpdate(&state, true, 1400U, legs, &config));
    legs[1].theta_rate = 0.0f;
    assert(!PosDebugStandUpUpdate(&state, true, 1500U, legs, &config));
    assert(PosDebugStandUpUpdate(&state, true, 1600U, legs, &config));
}

static void TestVirtualForceDirectionAndLimits(void)
{
    PosDebugStandUpLeg_s leg = {.length = 0.30f, .theta = -1.2f};
    PosDebugStandUpCommand_s command = PosDebugStandUpLegCommand(&leg, &config, -1.0f);
    assert(fabsf(command.force - (-20.0f)) < 1e-5f);
    /* Theta increases when Phi0 decreases: this is a negative VMC Tp. */
    assert(fabsf(command.tp - (-2.0f)) < 1e-5f);

    leg.length = 0.16f;
    leg.theta = 0.10f;
    command = PosDebugStandUpLegCommand(&leg, &config, -1.0f);
    assert(fabsf(command.force - 5.0f) < 1e-5f);
    assert(fabsf(command.tp - 0.20f) < 1e-5f);
    command = PosDebugStandUpLegCommand(&leg, &config, 1.0f);
    assert(fabsf(command.tp - (-0.20f)) < 1e-5f);

    /* At the setpoint only physical velocity damping remains. */
    leg.length = 0.18f;
    leg.theta = 0.0f;
    leg.length_rate = 0.10f;
    leg.theta_rate = 1.0f;
    command = PosDebugStandUpLegCommand(&leg, &config, -1.0f);
    assert(fabsf(command.force - (-2.0f)) < 1e-5f);
    assert(fabsf(command.tp - 0.15f) < 1e-5f);

    leg.theta = NAN;
    command = PosDebugStandUpLegCommand(&leg, &config, -1.0f);
    assert(command.force == 0.0f && command.tp == 0.0f);
}

int main(void)
{
    TestBothLegsAndContinuousHold();
    TestInvalidFeedbackAndClockWrap();
    TestVirtualForceDirectionAndLimits();
    puts("POS_DEBUG stand-up: joint state transitions and virtual forces passed");
    return 0;
}
