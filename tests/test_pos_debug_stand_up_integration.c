#include <assert.h>
#include <math.h>
#include <stdio.h>

/* Exercise the actual reference, controllers and CAN output selection. Only
 * hardware I/O, the clock and the unrelated gimbal/buzzer are replaced.
 */
#include "../application/chassis/chassis_balance.c"

static uint32_t test_tick;
static int16_t wheel_can_current[2];
static RC_ctrl_t test_rc;
static float test_gimbal_delta;
static bool test_gimbal_ready = true;

uint32_t HAL_GetTick(void) { return test_tick; }
float GetGimbalDeltaYawMid(void) { return test_gimbal_delta; }
bool GetGimbalInitJudgeReturn(void) { return test_gimbal_ready; }
void MusicSetCaliBuzzerState(CaliBuzzerState_e state) { (void)state; }
void delay_us(uint16_t us) { (void)us; }
void DmEnable(Motor_s *motor) { (void)motor; }
void DmMitStop(Motor_s *motor) { (void)motor; }
void DmSavePosZero(Motor_s *motor) { (void)motor; }
void DmMitCtrlTorque(Motor_s *motor) { (void)motor; }
void DmMitCtrlVelocity(Motor_s *motor, float kd) { (void)motor; (void)kd; }

void CanCmdDjiMotor(uint8_t can, uint16_t id, int16_t left, int16_t right,
                    int16_t third, int16_t fourth)
{
    (void)can; (void)id; (void)third; (void)fourth;
    wheel_can_current[0] = left;
    wheel_can_current[1] = right;
}

static void SetLegFeedback(float length, float theta)
{
    for (uint8_t i = 0; i < 2; i++) {
        CHASSIS.fdb.leg[i].rod.L0 = length;
        CHASSIS.fdb.leg[i].rod.Theta = theta;
        CHASSIS.fdb.leg_state[i].theta = -theta;
        CHASSIS.fdb.leg_state[i].x = -1.5f;
        CHASSIS.fdb.leg[i].J[0][0] = 0.10f;
        CHASSIS.fdb.leg[i].J[0][1] = 0.20f;
        CHASSIS.fdb.leg[i].J[1][0] = 0.50f;
        CHASSIS.fdb.leg[i].J[1][1] = -0.50f;
    }
}

static void RunControl(uint32_t now)
{
    test_tick = now;
    ChassisSetMode();
    ChassisReference();
    ChassisConsole();
    ChassisSendCmd();
}

int main(void)
{
    CHASSIS.rc = &test_rc;
    CHASSIS.duration = 1U;
    CHASSIS.fdb.body.pitch = 0.0f;
    CHASSIS.fdb.body.roll = M_PI;
    CHASSIS.fdb.body.yaw = 0.7f;
    for (uint8_t i = 0; i < 4; i++) {
        CHASSIS.joint_motor[i].offline = false;
        CHASSIS.joint_motor[i].fdb.state = DM_STATE_ENABLE;
    }

    const float length_pid[3] = {160.0f, 0.5f, 1500.0f};
    for (uint8_t i = 0; i < 2; i++) {
        PID_init(&CHASSIS.pid.pos_debug_leg_length_force[i], PID_POSITION,
                 length_pid, 40.0f, 10.0f);
        CHASSIS.pid.pos_debug_leg_length_force[i].N = 0.1f;
    }

    const float yaw_angle_pid[3] = {
        KP_CHASSIS_YAW_ANGLE, KI_CHASSIS_YAW_ANGLE, KD_CHASSIS_YAW_ANGLE};
    const float yaw_velocity_pid[3] = {
        KP_CHASSIS_YAW_VELOCITY, KI_CHASSIS_YAW_VELOCITY, KD_CHASSIS_YAW_VELOCITY};
    PID_init(&CHASSIS.pid.yaw_angle, PID_POSITION, yaw_angle_pid,
             MAX_OUT_CHASSIS_YAW_ANGLE, MAX_IOUT_CHASSIS_YAW_ANGLE);
    PID_init(&CHASSIS.pid.yaw_velocity, PID_POSITION, yaw_velocity_pid,
             MAX_OUT_CHASSIS_YAW_VELOCITY, MAX_IOUT_CHASSIS_YAW_VELOCITY);

    test_rc.rc.s[0] = RC_SW_MID;
    SetLegFeedback(0.30f, -1.2f);
    RunControl(1000U);

    assert(CHASSIS.mode == CHASSIS_POS_DEBUG);
    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_RETRACT);
    /* DrawBack default wheel mode is zero torque. */
    assert(wheel_can_current[0] == 0 && wheel_can_current[1] == 0);
    assert(CHASSIS.ref.speed_vector.vx == 0.0f);
    assert(CHASSIS.cmd.leg[0].rod.F < 0.0f);
    assert(CHASSIS.cmd.leg[0].rod.Tp < 0.0f);
    assert(fabsf(CHASSIS.cmd.leg[0].rod.F) <= CHASSIS_DRAWBACK_MAX_LEG_FORCE_N);
    assert(fabsf(CHASSIS.cmd.leg[0].rod.Tp) <= CHASSIS_DRAWBACK_MAX_HIP_TORQUE_NM);

    /* Held forward/turn requests must not build a target while retracting. */
    test_rc.rc.ch[1] = 660;
    test_rc.rc.ch[2] = 660;
    RunControl(1100U);
    assert(CHASSIS.ref.speed_vector.vx == 0.0f);
    assert(CHASSIS.ref.speed_vector.wz == 0.0f);
    assert(fabsf(CHASSIS.ref.leg_state[0].x - (-1.5f)) < 1e-5f);
    assert(fabsf(CHASSIS.ref.body.yaw - 0.7f) < 1e-5f);
    test_rc.rc.ch[1] = test_rc.rc.ch[2] = 0;

    /* Reach the DrawBack exit conditions and hold them for the settle time. */
    SetLegFeedback(CHASSIS_DRAWBACK_TARGET_LENGTH_M, 0.0f);
    const uint32_t settle_at = 1200U;
    RunControl(settle_at);
    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_SETTLE);
    RunControl(settle_at + CHASSIS_DRAWBACK_SETTLE_HOLD_MS - 1U);
    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_SETTLE);

    CHASSIS.pid.pos_debug_leg_length_force[0].Iout = 9.0f;
    CHASSIS.pid.yaw_angle.Iout = 8.0f;
    RunControl(settle_at + CHASSIS_DRAWBACK_SETTLE_HOLD_MS);

    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_DONE);
    assert(fabsf(CHASSIS.ref.leg_state[0].x - (-1.5f)) < 1e-5f);
    assert(CHASSIS.ref.leg_state[0].x_dot == 0.0f);
    assert(CHASSIS.pid.yaw_angle.Iout == 0.0f);
    assert(fabsf(CHASSIS.pid.pos_debug_leg_length_force[0].Iout) < 0.01f);
    assert(wheel_can_current[0] != 0 && wheel_can_current[1] != 0);

    /* DrawBack handoff starts from the measured leg angle, not the LQR bias. */
    const float theta_target = GetPosDebugThetaReference(
        CHASSIS_DRAWBACK_TARGET_LENGTH_M);
    assert(theta_target > 0.0f);
    assert(CHASSIS.ref.leg_state[0].theta > 0.0f);
    assert(CHASSIS.ref.leg_state[0].theta < theta_target);

    for (uint32_t now = settle_at + CHASSIS_DRAWBACK_SETTLE_HOLD_MS + 1U;
         now <= settle_at + CHASSIS_DRAWBACK_SETTLE_HOLD_MS + 30U;
         now++) {
        RunControl(now);
    }
    assert(fabsf(CHASSIS.ref.leg_state[0].theta - theta_target) < 1e-3f);
    assert(CHASSIS.ref.rod_L0[0] >= CHASSIS_DRAWBACK_TARGET_LENGTH_M);
    assert(CHASSIS.ref.rod_L0[0] <= POS_DEBUG_LEG_LENGTH_MID_REF + 1e-4f);

    /* Chassis-follow-gimbal: the serial joint angle is the chassis yaw error. */
    const uint32_t follow_at = settle_at + CHASSIS_DRAWBACK_SETTLE_HOLD_MS + 100U;
    const float follow_delta = 0.30f;
    test_gimbal_delta = follow_delta;
    test_rc.rc.ch[2] = 660;
    RunControl(follow_at);
    const float follow_error =
        POS_DEBUG_YAW_FOLLOW_DIRECTION * (follow_delta - POS_DEBUG_YAW_FOLLOW_OFFSET);
    assert(fabsf(follow_error) > POS_DEBUG_YAW_FOLLOW_DEADBAND);
    assert(CHASSIS.ref.speed_vector.wz == 0.0f);
    assert(fabsf(remainderf(CHASSIS.ref.body.yaw - CHASSIS.fdb.body.yaw, 6.28318530718f) -
                 follow_error) < 1e-4f);
    assert(CHASSIS.pid.yaw_velocity.set * follow_error > 0.0f);
    assert(CHASSIS.pid.yaw_velocity.out * follow_error > 0.0f);
    test_rc.rc.ch[2] = 0;

    /* Uninitialized gimbal: hold the heading instead of following a stale angle. */
    test_gimbal_ready = false;
    test_gimbal_delta = 0.40f;
    RunControl(follow_at + 100U);
    assert(fabsf(remainderf(CHASSIS.ref.body.yaw - CHASSIS.fdb.body.yaw, 6.28318530718f)) < 1e-5f);
    test_gimbal_ready = true;

    /* Inside the deadband the chassis must hold the heading. */
    test_gimbal_delta = POS_DEBUG_YAW_FOLLOW_DEADBAND * 0.5f;
    RunControl(follow_at + 200U);
    assert(fabsf(remainderf(CHASSIS.ref.body.yaw - CHASSIS.fdb.body.yaw, 6.28318530718f)) < 1e-5f);
    test_gimbal_delta = 0.0f;

    /* Switch changes do not restart DrawBack once it is done. */
    test_rc.rc.s[0] = RC_SW_UP;
    RunControl(follow_at + 300U);
    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_DONE);
    assert(CHASSIS.ref.rod_L0[0] <= POS_DEBUG_LEG_LENGTH_UP_REF + 1e-4f);

    CHASSIS.error_code = DBUS_ERROR_OFFSET;
    RunControl(follow_at + 400U);
    assert(CHASSIS.mode == CHASSIS_SAFE);
    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_IDLE);
    assert(wheel_can_current[0] == 0 && wheel_can_current[1] == 0);

    CHASSIS.error_code = 0;
    SetLegFeedback(0.30f, -1.2f);
    RunControl(follow_at + 500U);
    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_RETRACT);
    assert(wheel_can_current[0] == 0 && wheel_can_current[1] == 0);

    CHASSIS.error_code = JOINT_ERROR_OFFSET;
    RunControl(follow_at + 600U);
    assert(CHASSIS.mode == CHASSIS_SAFE);
    assert(CHASSIS.draw_back.state == CHASSIS_DRAWBACK_IDLE);
    assert(wheel_can_current[0] == 0 && wheel_can_current[1] == 0);

    puts("POS_DEBUG integration: DrawBack retract, settle, handoff and reentry passed");
    return 0;
}
