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
    /* ChassisInit() cannot run without hardware; initialise the yaw cascade with the
     * production gains so the follow loop exercises the real angle -> rate law. */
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
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_PREPARE);
    /* Wheels use LQR from the first cycle, while joints still use stand-up PD. */
    assert(CHASSIS.cmd.leg[0].wheel.T < 0.0f);
    assert(CHASSIS.cmd.leg[1].wheel.T < 0.0f);
    assert(wheel_can_current[0] < 0 && wheel_can_current[1] > 0);
    for (uint8_t i = 0; i < 2; i++) {
        assert(CHASSIS.cmd.leg[i].rod.F < 0.0f);
        assert(CHASSIS.cmd.leg[i].rod.F >= -MAX_OUT_POS_DEBUG_STAND_UP_FORCE);
        assert(CHASSIS.cmd.leg[i].rod.Tp < 0.0f);
        assert(CHASSIS.cmd.leg[i].rod.Tp >= -MAX_OUT_POS_DEBUG_STAND_UP_TP);
    }
    assert(fabsf(CHASSIS.joint_motor[0].set.tor - (-3.0f)) < 1e-5f);
    assert(fabsf(CHASSIS.joint_motor[2].set.tor - 3.0f) < 1e-5f);

    /* Held forward/turn requests must not build a target while joints prepare. */
    test_rc.rc.ch[1] = 660;
    test_rc.rc.ch[2] = 660;
    RunControl(1100U);
    assert(CHASSIS.ref.speed_vector.vx == 0.0f);
    assert(CHASSIS.ref.speed_vector.wz == 0.0f);
    assert(fabsf(CHASSIS.ref.leg_state[0].x - (-1.5f)) < 1e-5f);
    assert(fabsf(CHASSIS.ref.body.yaw - 0.7f) < 1e-5f);
    test_rc.rc.ch[1] = test_rc.rc.ch[2] = 0;

    SetLegFeedback(0.18f, -0.10f);
    const uint32_t ready_at = 2000U;
    RunControl(ready_at);
    RunControl(ready_at + POS_DEBUG_STAND_UP_HOLD_MS - 1U);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_PREPARE);
    for (uint8_t i = 0; i < 2; i++) {
        assert(CHASSIS.cmd.leg[i].rod.F == 0.0f); /* at the stand-up PD target */
    }
    CHASSIS.pid.pos_debug_leg_length_force[0].Iout = 9.0f;
    CHASSIS.pid.yaw_angle.Iout = 8.0f;
    RunControl(ready_at + POS_DEBUG_STAND_UP_HOLD_MS);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_LQR);
    assert(fabsf(CHASSIS.ref.leg_state[0].x - (-1.5f)) < 1e-5f);
    assert(CHASSIS.ref.leg_state[0].x_dot == 0.0f);
    assert(CHASSIS.pid.yaw_angle.Iout == 0.0f);
    assert(fabsf(CHASSIS.pid.pos_debug_leg_length_force[0].Iout) < 0.01f);
    for (uint8_t i = 0; i < 2; i++) {
        assert(CHASSIS.cmd.leg[i].rod.F == -MAX_OUT_POS_DEBUG_LEG_LENGTH_FORCE);
    }
    assert(wheel_can_current[0] != 0 && wheel_can_current[1] != 0);

    /* Shorten each leg by a different amount so both motor forces are inside
     * the clamp. Motor force plus passive extension must recover the demand. */
    CHASSIS.fdb.leg[0].rod.L0 = 0.15f;
    CHASSIS.fdb.leg[1].rod.L0 = 0.16f;
    RunControl(ready_at + POS_DEBUG_STAND_UP_HOLD_MS + 1U);
    const float spring_force_n[2] = {73.040377f, 73.358406f};
    for (uint8_t i = 0; i < 2; i++) {
        const float motor_force = CHASSIS.cmd.leg[i].rod.F;
        const float demand = POS_DEBUG_GRAVITY_FF_RATIO *
            LegFeedForward(CHASSIS.fdb.leg_state[i].theta) +
            POS_DEBUG_LEG_FORCE_DIRECTION * CHASSIS.pid.pos_debug_leg_length_force[i].out;
        assert(fabsf(motor_force) < MAX_OUT_POS_DEBUG_LEG_LENGTH_FORCE);
        assert(fabsf(motor_force + spring_force_n[i] - demand) < 1e-4f);
    }
    SetLegFeedback(0.18f, -0.10f);

    /* Chassis-follow-gimbal: the serial joint angle is the chassis yaw error and
     * the yaw stick must no longer command the chassis. */
    const float follow_delta = 0.30f;
    test_gimbal_delta = follow_delta;
    test_rc.rc.ch[2] = 660;
    RunControl(2200U);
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
    RunControl(2300U);
    assert(fabsf(remainderf(CHASSIS.ref.body.yaw - CHASSIS.fdb.body.yaw, 6.28318530718f)) < 1e-5f);
    test_gimbal_ready = true;

    /* Inside the deadband the chassis must hold the heading. */
    test_gimbal_delta = POS_DEBUG_YAW_FOLLOW_DEADBAND * 0.5f;
    RunControl(2400U);
    assert(fabsf(remainderf(CHASSIS.ref.body.yaw - CHASSIS.fdb.body.yaw, 6.28318530718f)) < 1e-5f);
    test_gimbal_delta = 0.0f;

    /* Upper/middle switch changes do not restart joint stand-up. */
    test_rc.rc.s[0] = RC_SW_UP;
    RunControl(2700U);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_LQR);
    assert(CHASSIS.ref.rod_L0[0] < 0.20f); /* length target ramps, no jump to 0.35 m */

    /* Switch UP: yaw stops following the gimbal and spins at a fixed rate.
     * The gimbal angle is deliberately non-zero to prove it is ignored. */
    test_gimbal_delta = 0.50f;
    RunControl(2740U);
    assert(CHASSIS.ref.speed_vector.wz == POS_DEBUG_YAW_SPIN_RATE);
    assert(fabsf(remainderf(CHASSIS.ref.body.yaw - CHASSIS.fdb.body.yaw, 6.28318530718f)) < 1e-5f);
    assert(fabsf(CHASSIS.pid.yaw_velocity.set - POS_DEBUG_YAW_SPIN_RATE) < 1e-5f);
    assert(CHASSIS.pid.yaw_velocity.out > 0.0f);
    assert(CHASSIS.pid.yaw_angle.Iout == 0.0f);

    /* Switch back to MID: gimbal following resumes with a cleared yaw PID. */
    test_rc.rc.s[0] = RC_SW_MID;
    test_gimbal_delta = 0.20f;
    RunControl(2760U);
    assert(CHASSIS.ref.speed_vector.wz == 0.0f);
    assert(fabsf(remainderf(CHASSIS.ref.body.yaw - CHASSIS.fdb.body.yaw, 6.28318530718f) -
                 POS_DEBUG_YAW_FOLLOW_DIRECTION * (0.20f - POS_DEBUG_YAW_FOLLOW_OFFSET)) < 1e-4f);
    /* The saturated spin integral must not survive into follow mode. */
    assert(fabsf(CHASSIS.pid.yaw_velocity.Iout) < 0.1f);
    assert(CHASSIS.pid.yaw_velocity.set < POS_DEBUG_YAW_SPIN_RATE * 0.5f);
    test_gimbal_delta = 0.0f;

    CHASSIS.error_code = DBUS_ERROR_OFFSET;
    RunControl(2800U);
    assert(CHASSIS.mode == CHASSIS_SAFE);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_IDLE);
    assert(wheel_can_current[0] == 0 && wheel_can_current[1] == 0);
    CHASSIS.error_code = 0;
    RunControl(2900U);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_PREPARE);
    assert(wheel_can_current[0] != 0 && wheel_can_current[1] != 0);

    CHASSIS.error_code = JOINT_ERROR_OFFSET;
    RunControl(3000U);
    assert(CHASSIS.mode == CHASSIS_SAFE);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_IDLE);
    assert(wheel_can_current[0] == 0 && wheel_can_current[1] == 0);

    puts("POS_DEBUG integration: immediate wheel LQR, joint preparation, takeover, "
         "yaw follow/spin switch and reentry passed");
    return 0;
}
