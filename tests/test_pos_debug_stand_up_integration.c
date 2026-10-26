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

uint32_t HAL_GetTick(void) { return test_tick; }
float GetGimbalDeltaYawMid(void) { return 0.0f; }
bool GetGimbalInitJudgeReturn(void) { return true; }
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
    RunControl(2000U);
    RunControl(2099U);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_PREPARE);
    CHASSIS.pid.pos_debug_leg_length_force[0].Iout = 9.0f;
    CHASSIS.pid.yaw_angle.Iout = 8.0f;
    RunControl(2100U);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_LQR);
    assert(fabsf(CHASSIS.ref.leg_state[0].x - (-1.5f)) < 1e-5f);
    assert(CHASSIS.ref.leg_state[0].x_dot == 0.0f);
    assert(CHASSIS.pid.yaw_angle.Iout == 0.0f);
    assert(fabsf(CHASSIS.pid.pos_debug_leg_length_force[0].Iout) < 0.01f);
    assert(CHASSIS.cmd.leg[0].rod.F > 0.0f); /* existing gravity/length loop resumes */
    assert(wheel_can_current[0] != 0 && wheel_can_current[1] != 0);

    /* Upper/middle switch changes do not restart joint stand-up. */
    test_rc.rc.s[0] = RC_SW_UP;
    RunControl(2700U);
    assert(CHASSIS.pos_debug_stand_up.state == POS_DEBUG_STAND_UP_LQR);
    assert(CHASSIS.ref.rod_L0[0] < 0.20f); /* length target ramps, no jump to 0.35 m */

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

    puts("POS_DEBUG integration: immediate wheel LQR, joint preparation, takeover and reentry passed");
    return 0;
}
