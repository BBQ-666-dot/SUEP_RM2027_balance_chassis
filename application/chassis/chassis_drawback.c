#include "chassis_drawback.h"

#include <math.h>
#include <string.h>

#include "robot_param.h"

static const ChassisDrawBackConfig_t kDrawBackConfig = {
    .target_length_m = CHASSIS_DRAWBACK_TARGET_LENGTH_M,
    .length_rate_mps = CHASSIS_DRAWBACK_LENGTH_RATE_MPS,
    .angle_rate_radps = CHASSIS_DRAWBACK_ANGLE_RATE_RADPS,

    .length_tolerance_m = CHASSIS_DRAWBACK_LENGTH_TOLERANCE_M,
    .length_difference_tolerance_m = CHASSIS_DRAWBACK_LENGTH_DIFFERENCE_TOLERANCE_M,
    .angle_tolerance_rad = CHASSIS_DRAWBACK_ANGLE_TOLERANCE_RAD,
    .pitch_tolerance_rad = CHASSIS_DRAWBACK_PITCH_TOLERANCE_RAD,
    .roll_tolerance_rad = CHASSIS_DRAWBACK_ROLL_TOLERANCE_RAD,

    .settle_hold_ms = CHASSIS_DRAWBACK_SETTLE_HOLD_MS,
    .timeout_ms = CHASSIS_DRAWBACK_TIMEOUT_MS,
    .max_dt_s = CHASSIS_DRAWBACK_MAX_DT_S,

    .min_length_m = MIN_LEG_LENGTH,
    .max_length_m = MAX_LEG_LENGTH,

    .length_kp_n_per_m = CHASSIS_DRAWBACK_LENGTH_KP,
    .length_kd_n_per_mps = CHASSIS_DRAWBACK_LENGTH_KD,
    .max_leg_force_n = CHASSIS_DRAWBACK_MAX_LEG_FORCE_N,

    .angle_kp_nm_per_rad = CHASSIS_DRAWBACK_ANGLE_KP,
    .angle_kd_nm_per_radps = CHASSIS_DRAWBACK_ANGLE_KD,
    .max_hip_torque_nm = CHASSIS_DRAWBACK_MAX_HIP_TORQUE_NM,
    .hip_torque_direction = {
        CHASSIS_DRAWBACK_LEFT_HIP_TORQUE_DIRECTION,
        CHASSIS_DRAWBACK_RIGHT_HIP_TORQUE_DIRECTION,
    },
};

const ChassisDrawBackConfig_t *ChassisDrawBack_Config(void)
{
    return &kDrawBackConfig;
}

static float ClampSymmetric(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

static float MoveTowards(float current, float target, float max_delta)
{
    if (target - current > max_delta) {
        return current + max_delta;
    }
    if (target - current < -max_delta) {
        return current - max_delta;
    }
    return target;
}

static uint32_t ElapsedMs(uint32_t now_ms, uint32_t since_ms)
{
    return now_ms - since_ms;
}

static bool InputIsValid(
    const ChassisDrawBackInput_t *input,
    const ChassisDrawBackConfig_t *config)
{
    for (uint8_t i = 0; i < 2; i++) {
        if (!isfinite(input->leg_length_m[i]) ||
            !isfinite(input->leg_length_rate_mps[i]) ||
            !isfinite(input->leg_angle_rad[i]) ||
            !isfinite(input->leg_angle_rate_radps[i])) {
            return false;
        }
        if (input->leg_length_m[i] < config->min_length_m ||
            input->leg_length_m[i] > config->max_length_m) {
            return false;
        }
    }

    return isfinite(input->body_pitch_rad) &&
           isfinite(input->body_roll_error_rad);
}

static bool ExitConditionsMet(
    const ChassisDrawBackInput_t *input,
    const ChassisDrawBackConfig_t *config)
{
    const bool lengths_ok =
        fabsf(input->leg_length_m[0] - config->target_length_m) <
            config->length_tolerance_m &&
        fabsf(input->leg_length_m[1] - config->target_length_m) <
            config->length_tolerance_m;

    const bool lengths_equal =
        fabsf(input->leg_length_m[0] - input->leg_length_m[1]) <
        config->length_difference_tolerance_m;

    const bool angles_ok =
        fabsf(input->leg_angle_rad[0]) < config->angle_tolerance_rad &&
        fabsf(input->leg_angle_rad[1]) < config->angle_tolerance_rad;

    const bool pitch_ok =
        fabsf(input->body_pitch_rad) < config->pitch_tolerance_rad;

    const bool roll_ok =
        fabsf(input->body_roll_error_rad) < config->roll_tolerance_rad;

    return lengths_ok && lengths_equal && angles_ok && pitch_ok && roll_ok;
}

static void UpdateReferences(
    ChassisDrawBack_t *self,
    const ChassisDrawBackConfig_t *config,
    float dt_s)
{
    for (uint8_t i = 0; i < 2; i++) {
        const float old_length = self->length_reference_m[i];
        const float new_length = MoveTowards(
            old_length,
            config->target_length_m,
            config->length_rate_mps * dt_s);

        self->length_rate_reference_mps[i] =
            (dt_s > 0.0f) ? (new_length - old_length) / dt_s : 0.0f;
        self->length_reference_m[i] = new_length;

        const float old_angle = self->angle_reference_rad[i];
        const float new_angle = MoveTowards(
            old_angle,
            0.0f,
            config->angle_rate_radps * dt_s);

        self->angle_rate_reference_radps[i] =
            (dt_s > 0.0f) ? (new_angle - old_angle) / dt_s : 0.0f;
        self->angle_reference_rad[i] = new_angle;
    }
}

static void ComputeLegCommands(
    const ChassisDrawBack_t *self,
    const ChassisDrawBackConfig_t *config,
    const ChassisDrawBackInput_t *input,
    ChassisDrawBackOutput_t *output)
{
    for (uint8_t i = 0; i < 2; i++) {
        const float length_error =
            self->length_reference_m[i] - input->leg_length_m[i];
        const float length_rate_error =
            self->length_rate_reference_mps[i] - input->leg_length_rate_mps[i];

        output->leg_force_n[i] = ClampSymmetric(
            config->length_kp_n_per_m * length_error +
                config->length_kd_n_per_mps * length_rate_error,
            config->max_leg_force_n);

        const float angle_error =
            self->angle_reference_rad[i] - input->leg_angle_rad[i];
        const float angle_rate_error =
            self->angle_rate_reference_radps[i] - input->leg_angle_rate_radps[i];

        output->hip_torque_nm[i] = ClampSymmetric(
            config->hip_torque_direction[i] *
                (config->angle_kp_nm_per_rad * angle_error +
                 config->angle_kd_nm_per_radps * angle_rate_error),
            config->max_hip_torque_nm);
    }
}

void ChassisDrawBack_Reset(ChassisDrawBack_t *self)
{
    if (self == NULL) {
        return;
    }

    memset(self, 0, sizeof(*self));
    self->state = CHASSIS_DRAWBACK_IDLE;
}

void ChassisDrawBack_Start(
    ChassisDrawBack_t *self,
    const ChassisDrawBackInput_t *input,
    uint32_t now_ms)
{
    if (self == NULL) {
        return;
    }

    ChassisDrawBack_Reset(self);

    if (input == NULL || !InputIsValid(input, &kDrawBackConfig)) {
        self->state = CHASSIS_DRAWBACK_FAULT;
        return;
    }

    for (uint8_t i = 0; i < 2; i++) {
        self->length_reference_m[i] = input->leg_length_m[i];
        self->length_rate_reference_mps[i] = 0.0f;
        self->angle_reference_rad[i] = input->leg_angle_rad[i];
        self->angle_rate_reference_radps[i] = 0.0f;
    }

    self->start_time_ms = now_ms;
    self->state = CHASSIS_DRAWBACK_RETRACT;
}

ChassisDrawBackState_e ChassisDrawBack_Update(
    ChassisDrawBack_t *self,
    const ChassisDrawBackInput_t *input,
    uint32_t now_ms,
    float dt_s,
    ChassisDrawBackOutput_t *output)
{
    if (self == NULL || input == NULL || output == NULL) {
        return CHASSIS_DRAWBACK_FAULT;
    }

    memset(output, 0, sizeof(*output));

    if (self->state != CHASSIS_DRAWBACK_RETRACT &&
        self->state != CHASSIS_DRAWBACK_SETTLE) {
        return self->state;
    }

    if (!InputIsValid(input, &kDrawBackConfig)) {
        self->state = CHASSIS_DRAWBACK_FAULT;
        return self->state;
    }

    float dt = dt_s;
    if (dt < 0.0f) {
        dt = 0.0f;
    }
    if (dt > kDrawBackConfig.max_dt_s) {
        dt = kDrawBackConfig.max_dt_s;
    }

    UpdateReferences(self, &kDrawBackConfig, dt);
    ComputeLegCommands(self, &kDrawBackConfig, input, output);

    const bool ready = ExitConditionsMet(input, &kDrawBackConfig);

    if (self->state == CHASSIS_DRAWBACK_RETRACT) {
        if (ready) {
            self->state = CHASSIS_DRAWBACK_SETTLE;
            self->settle_start_time_ms = now_ms;
        }
    } else {
        if (!ready) {
            self->state = CHASSIS_DRAWBACK_RETRACT;
            self->settle_start_time_ms = 0U;
        } else if (ElapsedMs(now_ms, self->settle_start_time_ms) >=
                   kDrawBackConfig.settle_hold_ms) {
            self->state = CHASSIS_DRAWBACK_DONE;
        }
    }

    if (self->state != CHASSIS_DRAWBACK_DONE &&
        kDrawBackConfig.timeout_ms > 0U &&
        ElapsedMs(now_ms, self->start_time_ms) >= kDrawBackConfig.timeout_ms) {
        self->state = CHASSIS_DRAWBACK_FAULT;
    }

    if (self->state == CHASSIS_DRAWBACK_DONE ||
        self->state == CHASSIS_DRAWBACK_FAULT) {
        memset(output, 0, sizeof(*output));
    }

    return self->state;
}
