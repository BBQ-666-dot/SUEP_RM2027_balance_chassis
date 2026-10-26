#ifndef POS_DEBUG_STAND_UP_H
#define POS_DEBUG_STAND_UP_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    POS_DEBUG_STAND_UP_IDLE = 0,
    POS_DEBUG_STAND_UP_PREPARE,
    POS_DEBUG_STAND_UP_LQR,
} PosDebugStandUpState_e;

typedef struct {
    PosDebugStandUpState_e state;
    uint32_t ready_since_ms;
    bool ready_timing;
} PosDebugStandUp_s;

typedef struct {
    float length;
    float length_rate;
    float theta;       /* rod.Theta, not the opposite LQR theta. */
    float theta_rate;
} PosDebugStandUpLeg_s;

typedef struct {
    float target_length;
    float takeover_length;
    float takeover_theta;
    uint32_t hold_ms;
    float min_length;
    float max_length;
    float length_kp;
    float length_kd;
    float max_force;
    float theta_kp;
    float theta_kd;
    float max_tp;
} PosDebugStandUpConfig_s;

typedef struct {
    float force;  /* N along L0, positive extends the leg. */
    float tp;     /* N*m passed to CalcVmc's Phi0 coordinate. */
} PosDebugStandUpCommand_s;

static inline bool PosDebugStandUpLegValid(
    const PosDebugStandUpLeg_s *leg, const PosDebugStandUpConfig_s *config)
{
    return isfinite(leg->length) && isfinite(leg->length_rate) &&
           isfinite(leg->theta) && isfinite(leg->theta_rate) &&
           leg->length >= config->min_length && leg->length <= config->max_length;
}

/* Gates the four joint motors only; wheels use LQR throughout POS_DEBUG.
 * Returns true only on PREPARE -> LQR so references can be reset once.
 * The completed state stays latched until POS_DEBUG is actually exited.
 */
static inline bool PosDebugStandUpUpdate(
    PosDebugStandUp_s *state, bool enabled, uint32_t now_ms,
    const PosDebugStandUpLeg_s legs[2], const PosDebugStandUpConfig_s *config)
{
    if (!enabled) {
        *state = (PosDebugStandUp_s){0};
        return false;
    }
    if (state->state == POS_DEBUG_STAND_UP_LQR) return false;

    state->state = POS_DEBUG_STAND_UP_PREPARE;
    const bool ready =
        PosDebugStandUpLegValid(&legs[0], config) &&
        PosDebugStandUpLegValid(&legs[1], config) &&
        legs[0].length <= config->takeover_length &&
        legs[1].length <= config->takeover_length &&
        fabsf(legs[0].theta) <= config->takeover_theta &&
        fabsf(legs[1].theta) <= config->takeover_theta;
    if (!ready) {
        state->ready_timing = false;
        return false;
    }

    if (!state->ready_timing) {
        state->ready_since_ms = now_ms;
        state->ready_timing = true;
    }
    if ((uint32_t)(now_ms - state->ready_since_ms) >= config->hold_ms) {
        state->state = POS_DEBUG_STAND_UP_LQR;
        state->ready_timing = false;
        return true;
    }
    return false;
}

static inline float PosDebugStandUpClamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static inline PosDebugStandUpCommand_s PosDebugStandUpLegCommand(
    const PosDebugStandUpLeg_s *leg, const PosDebugStandUpConfig_s *config,
    float tp_direction)
{
    PosDebugStandUpCommand_s command = {0};
    if (!PosDebugStandUpLegValid(leg, config) || !isfinite(tp_direction)) return command;

    command.force = PosDebugStandUpClamp(
        config->length_kp * (config->target_length - leg->length) -
            config->length_kd * leg->length_rate,
        config->max_force);
    /* The PD effort is in rod.Theta coordinates. With the current VMC/motor
     * mapping tp_direction=-1 converts it to Phi0 torque: a negative Theta
     * requests negative Tp, decreasing Phi0 and increasing Theta toward zero.
     */
    command.tp = PosDebugStandUpClamp(
        tp_direction * (-config->theta_kp * leg->theta -
                        config->theta_kd * leg->theta_rate),
        config->max_tp);
    return command;
}

#endif
