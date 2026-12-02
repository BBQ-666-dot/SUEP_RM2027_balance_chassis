/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       chassis_balance.c/h
  * @brief      平衡底盘控制器。
  * @note       包括初始化，目标量更新、状态量更新、控制量计算与直接控制量的发送
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Apr-1-2024      Penguin         1. done
  *  V1.0.1     Apr-16-2024     Penguin         1. 完成基本框架
  *  V1.0.2     Sep-16-2024     Penguin         1. 添加速度观测器并测试效果
  *  V1.0.3     Nov-20-2024     Penguin         1. 完善离地检测
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  
  @todo:
    2.添加状态清零，当运行过程中出现异常时可以手动将底盘状态清零
    3.在浮空时通过动量守恒维持底盘的平衡，并调整合适的触地姿态

  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  test
*/
#include "chassis_balance.h" 
#if (CHASSIS_TYPE == CHASSIS_BALANCE)
#include "CAN_cmd_dji.h"
#include "CAN_communication.h"
#include "IMU.h"
#include "bsp_delay.h"
#include "chassis.h"
#include "chassis_balance_extras.h"
#include "cmsis_os.h"
#include "data_exchange.h"
#include "detect_task.h"
#include "gimbal.h"
#include "kalman_filter.h"
#include "macro_typedef.h"
#include "pos_debug_reference.h"
#include "pos_debug_roll.h"
#include "music_task.h"
#include "signal_generator.h"
#include "stdbool.h"
#include "string.h"
#include "usb_debug.h"
#include "user_lib.h"

// 一些内部的配置
#define TAKE_OFF_DETECT 0  // 启用离地检测
#define CLOSE_LEG_LEFT 0   // 关闭左腿输出
#define CLOSE_LEG_RIGHT 0  // 关闭右腿输出
#define LIFTED_UP 0        // 被架起

/*============================================================================*/
/*  LQR 控制器选择                                                            */
/*----------------------------------------------------------------------------*/
/*  1 = 10 状态整车 LQR：一次算 4 个广义力矩                                  */
/*      u = [T_w_l, T_w_r, T_b_l, T_b_r]                                      */
/*  0 = 原 6 状态单腿 LQR：每条腿各算一遍                                     */
/*  两条路径都保留，上车不对就把这个宏改回 0。                                 */
/*============================================================================*/
#define USE_LQR10_CONTROLLER 1

/*  10 状态 LQR 的输入符号约定统一在 Lqr10StateUpdate() 里处理，              */
/*  这里不再保留逐状态的 ±1 宏，避免同一个符号在多个地方各翻一次。             */

// Parameters on ---------------------
#define MS_TO_S 0.001f

#define CALIBRATE_STOP_VELOCITY 0.05f  // rad/s
#define CALIBRATE_STOP_TIME 200        // ms
#define CALIBRATE_VELOCITY 2.0f        // rad/s

#define VEL_PROCESS_NOISE 25   // 速度过程噪声
#define VEL_MEASURE_NOISE 800  // 速度测量噪声
// 同时估计加速度和速度时对加速度的噪声
// 更好的方法是设置为动态,当有冲击时/加加速度大时更相信轮速
#define ACC_PROCESS_NOISE 2000  // 加速度过程噪声
#define ACC_MEASURE_NOISE 0.01  // 加速度测量噪声

#define VELOCITY_DEAD_ZONE 0.05f  // (m/s) 静止速度死区，抑制 IMU 偏置导致的 INS 漂移

#define RC_ZERO_CALIBRATE_THRESHOLD 650
#define ZERO_CALIBRATE_HOLD_TIME    2000U  // ms
#define ZERO_CALIBRATE_VERIFY_DELAY 20U    // ms
#define ZERO_CALIBRATE_VERIFY_TIME  300U   // ms
#define ZERO_CALIBRATE_POS_ERROR    0.02f  // rad

// 支持力阈值，当支持力小于这个值时认为离地
#define TAKE_OFF_FN_THRESHOLD (3.0f)
// 触地状态切换时间阈值，当时间接触或离地时间超过这个值时切换触地状态
#define TOUCH_TOGGLE_THRESHOLD (100)
// Parameters off ---------------------

// Step definitions on ---------------------
// clang-format off
#define NORMAL_STEP        0  // 正常状态
#define JUMP_STEP_SQUST    1  // 跳跃状态——蹲下
#define JUMP_STEP_JUMP     2  // 跳跃状态——跳跃
#define JUMP_STEP_RECOVERY 3  // 跳跃状态——收腿
// clang-format on
// Step definitions on ---------------------

// Step time definitions on ---------------------
// clang-format off
#define MAX_STEP_TIME           5000  // 最大步骤时间

#define NORMAL_STEP_TIME        0  // 正常状态
#define JUMP_STEP_TIME_SQUST    50  // 跳跃状态——蹲下
#define JUMP_STEP_TIME_JUMP     50  // 跳跃状态——跳跃
#define JUMP_STEP_TIME_RECOVERY 200  // 跳跃状态——收腿

// clang-format on
// Step time definitions on ---------------------

#define rc_deadband_limit(input, output, dealine)          \
    {                                                      \
        if ((input) > (dealine) || (input) < -(dealine)) { \
            (output) = (input);                            \
        } else {                                           \
            (output) = 0;                                  \
        }                                                  \
    }

static Calibrate_s CALIBRATE = {
    .cali_cnt = 0,
    .velocity = {0.0f, 0.0f, 0.0f, 0.0f},
    .stpo_time = {0, 0, 0, 0},
    .reached = {false, false, false, false},
    .calibrated = false,
};

static Observer_t OBSERVER;

typedef enum {
    ZERO_CALIBRATE_IDLE = 0,
    ZERO_CALIBRATE_HOLDING,
    ZERO_CALIBRATE_STOP_MOTOR,
    ZERO_CALIBRATE_WRITE_ZERO,
    ZERO_CALIBRATE_VERIFY,
    ZERO_CALIBRATE_WAIT_RELEASE,
} ZeroCalibrateState_e;

typedef struct {
    ZeroCalibrateState_e state;
    uint32_t hold_start_time;
    uint32_t verify_start_time;
} ZeroCalibrate_s;

static ZeroCalibrate_s ZERO_CALIBRATE = {
    .state = ZERO_CALIBRATE_IDLE,
};

static float pos_debug_leg_length_target = POS_DEBUG_LEG_LENGTH_MID_REF;
static PosDebugRollPid_s pos_debug_roll_pid = {0};

static ChassisDrawBackOutput_t draw_back_output;
static float draw_back_theta_handoff[2] = {0.0f, 0.0f};
static bool draw_back_theta_handoff_active = false;
static bool draw_back_handoff_done = false;

Chassis_s CHASSIS = {
    .mode = CHASSIS_OFF,
    .error_code = 0,
    .yaw_mid = 0,
    .dyaw = 0.0f,
};

int8_t TRANSITION_MATRIX[10] = {0};

static bool IsZeroCalibrateGesture(void);
static bool HandleZeroCalibration(void);
static void AbortZeroCalibration(void);
static bool IsZeroCalibrationSuccessful(void);
static ChassisDrawBackInput_t ChassisReadDrawBackInput(void);
static void ApplyDrawBackLegCommand(const ChassisDrawBackOutput_t *output);
static void ResetBodyVelocityObserver(void);
static void ResetPosDebugControllers(void);

/*-------------------- Publish --------------------*/

void ChassisPublish(void) { Publish(&CHASSIS.fdb.speed_vector, CHASSIS_FDB_SPEED_NAME); }

/******************************************************************/
/* Init                                                           */
/*----------------------------------------------------------------*/
/* main function:      ChassisInit                                */
/* auxiliary function: None                                       */
/******************************************************************/

/**
 * @brief          初始化
 * @param[in]      none
 * @retval         none
 */
void ChassisInit(void)
{
    CHASSIS.rc = get_remote_control_point();  // 获取遥控器指针
    CHASSIS.imu = Subscribe(IMU_NAME);        // 获取IMU数据指针
    /*-------------------- 初始化状态转移矩阵 --------------------*/
    TRANSITION_MATRIX[NORMAL_STEP] = NORMAL_STEP;
    TRANSITION_MATRIX[JUMP_STEP_SQUST] = JUMP_STEP_JUMP;
    TRANSITION_MATRIX[JUMP_STEP_JUMP] = JUMP_STEP_RECOVERY;
    TRANSITION_MATRIX[JUMP_STEP_RECOVERY] = NORMAL_STEP;
    /*-------------------- 初始化底盘电机 --------------------*/
    MotorInit(&CHASSIS.joint_motor[0], 1, JOINT_CAN, DM_8009, J0_DIRECTION, 1, DM_MODE_MIT);
    MotorInit(&CHASSIS.joint_motor[1], 2, JOINT_CAN, DM_8009, J1_DIRECTION, 1, DM_MODE_MIT);
    MotorInit(&CHASSIS.joint_motor[2], 3, JOINT_CAN, DM_8009, J2_DIRECTION, 1, DM_MODE_MIT);
    MotorInit(&CHASSIS.joint_motor[3], 4, JOINT_CAN, DM_8009, J3_DIRECTION, 1, DM_MODE_MIT);

    //MotorInit(&CHASSIS.wheel_motor[0], 1, WHEEL_CAN, MF_9025, W0_DIRECTION, 1, 0);
    //MotorInit(&CHASSIS.wheel_motor[1], 2, WHEEL_CAN, MF_9025, W1_DIRECTION, 1, 0);
    MotorInit(
        &CHASSIS.wheel_motor[0], 1, WHEEL_CAN, DJI_M3508, W0_DIRECTION, WHEEL_REDUCTION_RATIO, 0);
    MotorInit(
        &CHASSIS.wheel_motor[1], 2, WHEEL_CAN, DJI_M3508, W1_DIRECTION, WHEEL_REDUCTION_RATIO, 0);

    /*-------------------- 值归零 --------------------*/
    memset(&CHASSIS.fdb, 0, sizeof(CHASSIS.fdb));
    memset(&CHASSIS.ref, 0, sizeof(CHASSIS.ref));

    ChassisDrawBack_Reset(&CHASSIS.draw_back);
    draw_back_theta_handoff_active = false;
    draw_back_handoff_done = false;

    CHASSIS.fdb.leg[0].is_take_off = false;
    CHASSIS.fdb.leg[1].is_take_off = false;

    /*-------------------- 初始化底盘PID --------------------*/
    // yaw轴跟踪pid
    float yaw_angle_pid[3] = {KP_CHASSIS_YAW_ANGLE, KI_CHASSIS_YAW_ANGLE, KD_CHASSIS_YAW_ANGLE};
    float yaw_velocity_pid[3] = {
        KP_CHASSIS_YAW_VELOCITY, KI_CHASSIS_YAW_VELOCITY, KD_CHASSIS_YAW_VELOCITY};
    PID_init(
        &CHASSIS.pid.yaw_angle, PID_POSITION, yaw_angle_pid, MAX_OUT_CHASSIS_YAW_ANGLE,
        MAX_IOUT_CHASSIS_YAW_ANGLE);
    PID_init(
        &CHASSIS.pid.yaw_velocity, PID_POSITION, yaw_velocity_pid, MAX_OUT_CHASSIS_YAW_VELOCITY,
        MAX_IOUT_CHASSIS_YAW_VELOCITY);

    // 速度增量pid
    float vel_add_pid[3] = {KP_CHASSIS_VEL_ADD, KI_CHASSIS_VEL_ADD, KD_CHASSIS_VEL_ADD};
    PID_init(
        &CHASSIS.pid.vel_add, PID_POSITION, vel_add_pid, MAX_OUT_CHASSIS_VEL_ADD,
        MAX_IOUT_CHASSIS_VEL_ADD);

    /*========== Start of locomotion control pid ==========*/

    float roll_angle_pid[3] = {KP_CHASSIS_ROLL_ANGLE, KI_CHASSIS_ROLL_ANGLE, KD_CHASSIS_ROLL_ANGLE};
    // float roll_velocity_pid[3] = {
    //     KP_CHASSIS_ROLL_VELOCITY, KI_CHASSIS_ROLL_VELOCITY, KD_CHASSIS_ROLL_VELOCITY};

    float leg_length_length_pid[3] = {
        KP_CHASSIS_LEG_LENGTH_LENGTH, KI_CHASSIS_LEG_LENGTH_LENGTH, KD_CHASSIS_LEG_LENGTH_LENGTH};

    PID_init(
        &CHASSIS.pid.roll_angle, PID_POSITION, roll_angle_pid, MAX_OUT_CHASSIS_ROLL_ANGLE,
        MAX_IOUT_CHASSIS_ROLL_ANGLE);
    CHASSIS.pid.roll_angle.N = N_CHASSIS_ROLL_ANGLE;

    // PID_init(
    //     &CHASSIS.pid.roll_velocity, PID_POSITION, roll_velocity_pid, MAX_OUT_CHASSIS_ROLL_VELOCITY,
    //     MAX_IOUT_CHASSIS_ROLL_VELOCITY);

    PID_init(
        &CHASSIS.pid.leg_length_length[0], PID_POSITION, leg_length_length_pid,
        MAX_OUT_CHASSIS_LEG_LENGTH_LENGTH, MAX_IOUT_CHASSIS_LEG_LENGTH_LENGTH);
    CHASSIS.pid.leg_length_length[0].N = N_LEG_LENGTH_LENGTH;

    PID_init(
        &CHASSIS.pid.leg_length_length[1], PID_POSITION, leg_length_length_pid,
        MAX_OUT_CHASSIS_LEG_LENGTH_LENGTH, MAX_IOUT_CHASSIS_LEG_LENGTH_LENGTH);
    CHASSIS.pid.leg_length_length[1].N = N_LEG_LENGTH_LENGTH;

    // POS_DEBUG 专用腿长力环。PID 输出沿杆方向补偿力，最终再叠加重力前馈。
    float pos_debug_leg_length_force_pid[3] = {
        KP_POS_DEBUG_LEG_LENGTH_FORCE, KI_POS_DEBUG_LEG_LENGTH_FORCE,
        KD_POS_DEBUG_LEG_LENGTH_FORCE};
    for (uint8_t i = 0; i < 2; i++) {
        PID_init(
            &CHASSIS.pid.pos_debug_leg_length_force[i], PID_POSITION,
            pos_debug_leg_length_force_pid, MAX_OUT_POS_DEBUG_LEG_LENGTH_FORCE,
            MAX_IOUT_POS_DEBUG_LEG_LENGTH_FORCE);
        CHASSIS.pid.pos_debug_leg_length_force[i].N = N_POS_DEBUG_LEG_LENGTH_FORCE;
    }

    /*========== End of locomotion control pid ==========*/

    float stand_up_pid[3] = {KP_CHASSIS_STAND_UP, KI_CHASSIS_STAND_UP, KD_CHASSIS_STAND_UP};
    PID_init(
        &CHASSIS.pid.stand_up, PID_POSITION, stand_up_pid, MAX_OUT_CHASSIS_STAND_UP,
        MAX_IOUT_CHASSIS_STAND_UP);

    float wheel_stop_pid[3] = {KP_CHASSIS_WHEEL_STOP, KI_CHASSIS_WHEEL_STOP, KD_CHASSIS_WHEEL_STOP};
    PID_init(
        &CHASSIS.pid.wheel_stop[0], PID_POSITION, wheel_stop_pid, MAX_OUT_CHASSIS_WHEEL_STOP,
        MAX_IOUT_CHASSIS_WHEEL_STOP);
    PID_init(
        &CHASSIS.pid.wheel_stop[1], PID_POSITION, wheel_stop_pid, MAX_OUT_CHASSIS_WHEEL_STOP,
        MAX_IOUT_CHASSIS_WHEEL_STOP);

    float chassis_follow_gimbal_pid[3] = {
        KP_CHASSIS_FOLLOW_GIMBAL, KI_CHASSIS_FOLLOW_GIMBAL, KD_CHASSIS_FOLLOW_GIMBAL};
    PID_init(
        &CHASSIS.pid.chassis_follow_gimbal, PID_POSITION, chassis_follow_gimbal_pid,
        MAX_OUT_CHASSIS_FOLLOW_GIMBAL, MAX_IOUT_CHASSIS_FOLLOW_GIMBAL);

    // 初始化低通滤波器
    LowPassFilterInit(&CHASSIS.lpf.leg_l0_accel_filter[0], LEG_DDL0_LPF_ALPHA);
    LowPassFilterInit(&CHASSIS.lpf.leg_l0_accel_filter[1], LEG_DDL0_LPF_ALPHA);

    LowPassFilterInit(&CHASSIS.lpf.leg_phi0_accel_filter[0], LEG_DDPHI0_LPF_ALPHA);
    LowPassFilterInit(&CHASSIS.lpf.leg_phi0_accel_filter[1], LEG_DDPHI0_LPF_ALPHA);

    LowPassFilterInit(&CHASSIS.lpf.leg_theta_accel_filter[0], LEG_DDTHETA_LPF_ALPHA);
    LowPassFilterInit(&CHASSIS.lpf.leg_theta_accel_filter[1], LEG_DDTHETA_LPF_ALPHA);

    LowPassFilterInit(&CHASSIS.lpf.support_force_filter[0], LEG_SUPPORT_FORCE_LPF_ALPHA);
    LowPassFilterInit(&CHASSIS.lpf.support_force_filter[1], LEG_SUPPORT_FORCE_LPF_ALPHA);

    LowPassFilterInit(&CHASSIS.lpf.roll, CHASSIS_ROLL_ALPHA);

    // 初始化机体速度观测器
    // 使用kf同时估计速度和加速度
    Kalman_Filter_Init(&OBSERVER.body.v_kf, 2, 0, 2);
    float F[4] = {1, 0.005, 0, 1};
    float Q[4] = {VEL_PROCESS_NOISE, 0, 0, ACC_PROCESS_NOISE};
    float R[4] = {VEL_MEASURE_NOISE, 0, 0, ACC_MEASURE_NOISE};
    float P[4] = {100000, 0, 0, 100000};
    float H[4] = {1, 0, 0, 1};
    memcpy(OBSERVER.body.v_kf.F_data, F, sizeof(F));
    memcpy(OBSERVER.body.v_kf.P_data, P, sizeof(P));
    memcpy(OBSERVER.body.v_kf.Q_data, Q, sizeof(Q));
    memcpy(OBSERVER.body.v_kf.R_data, R, sizeof(R));
    memcpy(OBSERVER.body.v_kf.H_data, H, sizeof(H));
}

/******************************************************************/
/* Handle exception                                               */
/*----------------------------------------------------------------*/
/* main function:      ChassisHandleException                     */
/* auxiliary function:                                            */
/******************************************************************/

/**
 * @brief          异常处理
 * @param[in]      none
 * @retval         none
 */
void ChassisHandleException(void)
{
    if (GetRcOffline()) {
        CHASSIS.error_code |= DBUS_ERROR_OFFSET;
    } else {
        CHASSIS.error_code &= ~DBUS_ERROR_OFFSET;
    }

    if (CHASSIS.imu == NULL) {
        CHASSIS.error_code |= IMU_ERROR_OFFSET;
    } else {
        CHASSIS.error_code &= ~IMU_ERROR_OFFSET;
    }

    for (uint8_t i = 0; i < 4; i++) {
        if (fabs(CHASSIS.joint_motor[i].fdb.tor) > MAX_TORQUE_PROTECT) {
            CHASSIS.error_code |= JOINT_ERROR_OFFSET;
            break;
        }
    }

    if ((CHASSIS.mode == CHASSIS_OFF || CHASSIS.mode == CHASSIS_SAFE) &&
        fabs(CHASSIS.pid.stand_up.max_out) != 0.0f) {
        PID_clear(&CHASSIS.pid.stand_up);
    }
}

/**
 * @brief 判断是否为关节电机零位校准手势：模式开关下档，四个通道均打到负向端点
 */
static bool IsZeroCalibrateGesture(void)
{
    if (!switch_is_down(CHASSIS.rc->rc.s[CHASSIS_MODE_CHANNEL])) return false;

    for (uint8_t i = 0; i < 4; i++) {
        if (CHASSIS.rc->rc.ch[i] >= -RC_ZERO_CALIBRATE_THRESHOLD) return false;
    }

    return true;
}

/**
 * @brief 异常发生时中止零位校准
 */
static void AbortZeroCalibration(void)
{
    if (ZERO_CALIBRATE.state == ZERO_CALIBRATE_IDLE) return;

    if (ZERO_CALIBRATE.state >= ZERO_CALIBRATE_STOP_MOTOR &&
        ZERO_CALIBRATE.state <= ZERO_CALIBRATE_VERIFY) {
        MusicSetCaliBuzzerState(CALI_BUZZER_FAILURE);
    } else {
        MusicSetCaliBuzzerState(CALI_BUZZER_OFF);
    }
    // 异常恢复后仍要求操作者先释放校准手势，防止使用陈旧遥控器数据重新触发写零。
    ZERO_CALIBRATE.state = ZERO_CALIBRATE_WAIT_RELEASE;
}

/**
 * @brief 检查四个关节电机的位置反馈是否已经归零
 */
static bool IsZeroCalibrationSuccessful(void)
{
    for (uint8_t i = 0; i < 4; i++) {
        if (CHASSIS.joint_motor[i].offline) return false;
        if (fabsf(CHASSIS.joint_motor[i].fdb.pos) >= ZERO_CALIBRATE_POS_ERROR) return false;
    }

    return true;
}

/**
 * @brief 更新关节电机零位校准状态
 * @return true 当前模式由零位校准流程接管，false 继续执行普通模式选择
 */
static bool HandleZeroCalibration(void)
{
    uint32_t now = HAL_GetTick();
    bool gesture = IsZeroCalibrateGesture();

    switch (ZERO_CALIBRATE.state) {
        case ZERO_CALIBRATE_IDLE: {
            if (!gesture) return false;

            ZERO_CALIBRATE.hold_start_time = now;
            ZERO_CALIBRATE.state = ZERO_CALIBRATE_HOLDING;
            MusicSetCaliBuzzerState(CALI_BUZZER_BEGIN);
            CHASSIS.mode = CHASSIS_SAFE;
            return true;
        }

        case ZERO_CALIBRATE_HOLDING: {
            if (!gesture) {
                ZERO_CALIBRATE.state = ZERO_CALIBRATE_IDLE;
                MusicSetCaliBuzzerState(CALI_BUZZER_OFF);
                return false;
            }

            CHASSIS.mode = CHASSIS_SAFE;
            if ((uint32_t)(now - ZERO_CALIBRATE.hold_start_time) >=
                ZERO_CALIBRATE_HOLD_TIME) {
                ZERO_CALIBRATE.state = ZERO_CALIBRATE_STOP_MOTOR;
                CHASSIS.mode = CHASSIS_ZERO_CALIBRATE;
                MusicSetCaliBuzzerState(CALI_BUZZER_CHASSIS);
            }
            return true;
        }

        case ZERO_CALIBRATE_STOP_MOTOR:
        case ZERO_CALIBRATE_WRITE_ZERO: {
            // 写零流程一旦开始便执行完毕，不受操作者此时松杆影响。
            CHASSIS.mode = CHASSIS_ZERO_CALIBRATE;
            return true;
        }

        case ZERO_CALIBRATE_VERIFY: {
            uint32_t elapsed = now - ZERO_CALIBRATE.verify_start_time;
            CHASSIS.mode = CHASSIS_ZERO_CALIBRATE;

            if (elapsed >= ZERO_CALIBRATE_VERIFY_DELAY && IsZeroCalibrationSuccessful()) {
                ZERO_CALIBRATE.state = ZERO_CALIBRATE_WAIT_RELEASE;
                CHASSIS.mode = CHASSIS_SAFE;
                MusicSetCaliBuzzerState(CALI_BUZZER_SUCCESS);
            } else if (elapsed >= ZERO_CALIBRATE_VERIFY_TIME) {
                ZERO_CALIBRATE.state = ZERO_CALIBRATE_WAIT_RELEASE;
                CHASSIS.mode = CHASSIS_SAFE;
                MusicSetCaliBuzzerState(CALI_BUZZER_FAILURE);
            }
            return true;
        }

        case ZERO_CALIBRATE_WAIT_RELEASE: {
            if (!gesture) {
                ZERO_CALIBRATE.state = ZERO_CALIBRATE_IDLE;
                return false;
            }

            CHASSIS.mode = CHASSIS_SAFE;
            return true;
        }

        default:
            ZERO_CALIBRATE.state = ZERO_CALIBRATE_IDLE;
            MusicSetCaliBuzzerState(CALI_BUZZER_OFF);
            return false;
    }
}

/******************************************************************/
/* Set mode                                                       */
/*----------------------------------------------------------------*/
/* main function:      ChassisSetMode                             */
/* auxiliary function: None                                       */
/******************************************************************/

/**
 * @brief          设置模式
 * @param[in]      none
 * @retval         none
 */
void ChassisSetMode(void)
{
    if (CHASSIS.error_code & DBUS_ERROR_OFFSET) {  // 遥控器出错时的状态处理
        AbortZeroCalibration();
        CHASSIS.mode = CHASSIS_SAFE;
        return;
    }

    // if (CHASSIS.error_code & IMU_ERROR_OFFSET) {  // IMU出错时的状态处理
    //     CHASSIS.mode = CHASSIS_SAFE;
    //     return;
    // }

    if (CHASSIS.error_code & JOINT_ERROR_OFFSET) {  // 关节电机出错时的状态处理
        AbortZeroCalibration();
        CHASSIS.mode = CHASSIS_SAFE;
        return;
    }

    if (switch_is_down(CHASSIS.rc->rc.s[CHASSIS_MODE_CHANNEL])) {
        CHASSIS.error_code &= ~STAND_UP_TIMEOUT_OFFSET;
    }

    if (CHASSIS.error_code & STAND_UP_TIMEOUT_OFFSET) {  // 收腿超时后必须下档复位
        AbortZeroCalibration();
        CHASSIS.mode = CHASSIS_SAFE;
        return;
    }

    if (CHASSIS.mode == CHASSIS_CALIBRATE && (!CALIBRATE.calibrated)) {  //校准完成后才退出校准
        return;
    }

    if (CALIBRATE.toggle) {  // 切入底盘校准
        CALIBRATE.toggle = false;
        CHASSIS.mode = CHASSIS_CALIBRATE;
        CALIBRATE.calibrated = false;

        uint32_t now = HAL_GetTick();
        for (uint8_t i = 0; i < 4; i++) {
            CALIBRATE.reached[i] = false;
            CALIBRATE.stpo_time[i] = now;
        }

        return;
    }

    if (HandleZeroCalibration()) return;

#if TAKE_OFF_DETECT
    // 离地状态切换
    for (uint8_t i = 0; i < 2; i++) {
        if (CHASSIS.fdb.leg[i].is_take_off &&
            CHASSIS.fdb.leg[i].touch_time > TOUCH_TOGGLE_THRESHOLD) {
            CHASSIS.fdb.leg[i].is_take_off = false;
        } else if (
            !CHASSIS.fdb.leg[i].is_take_off &&
            CHASSIS.fdb.leg[i].take_off_time > TOUCH_TOGGLE_THRESHOLD) {
            CHASSIS.fdb.leg[i].is_take_off = true;
        }
    }
#endif

    static uint8_t state_flag = 0;
    PosDebugSwitchCommand_s switch_command = PosDebugSelectSwitchCommand(
        switch_is_up(CHASSIS.rc->rc.s[CHASSIS_MODE_CHANNEL]),
        switch_is_mid(CHASSIS.rc->rc.s[CHASSIS_MODE_CHANNEL]),
        POS_DEBUG_LEG_LENGTH_MID_REF, POS_DEBUG_LEG_LENGTH_UP_REF);

    if (switch_command.powered) {
        pos_debug_leg_length_target = switch_command.leg_length_target;

        if(state_flag == 1)
        {
            /* 必须清零来源的车体本体位置估计，否则会被观测器覆盖回去 */
            CHASSIS.fdb.body.x = 0;
            CHASSIS.fdb.body.x_dot_obv = 0; // 可选，如果需要同时清零速度

            for(uint8_t i = 0; i < 2; i++) 
            {
            CHASSIS.fdb.leg_state[i].x = 0;
            CHASSIS.fdb.leg_state[i].x_dot = 0;
            state_flag = 0;
             } 
        }   
 
        CHASSIS.mode = CHASSIS_POS_DEBUG;
        //CHASSIS.mode = CHASSIS_CUSTOM;
    } else {
        state_flag =1;
        CHASSIS.mode = CHASSIS_SAFE;
    }
}

/******************************************************************/
/* Observe                                                        */
/*----------------------------------------------------------------*/
/* main function:      ChassisObserver                            */
/* auxiliary function: UpdateBodyStatus                           */
/*                     UpdateLegStatus                            */
/*                     UpdateMotorStatus                          */
/*                     UpdateCalibrateStatus                      */
/*                     BodyMotionObserve                          */
/******************************************************************/

#define ZERO_POS_THRESHOLD 0.001f

static void UpdateBodyStatus(void);
static void UpdateLegStatus(void);
static void UpdateMotorStatus(void);
static void UpdateCalibrateStatus(void);
static void UpdateStepStatus(void);

static void BodyMotionObserve(void);

/**
 * @brief          更新状态量
 * @param[in]      none
 * @retval         none
 */
void ChassisObserver(void)
{
    CHASSIS.duration = xTaskGetTickCount() - CHASSIS.last_time;
    CHASSIS.last_time = xTaskGetTickCount();

    UpdateMotorStatus();
    UpdateLegStatus();
    UpdateBodyStatus();
    UpdateCalibrateStatus();
    UpdateStepStatus();

    BodyMotionObserve();

    // 传输数据
    float F0_Tp[2];
    GetLegForce(
        CHASSIS.fdb.leg[0].J, CHASSIS.fdb.leg[0].joint.T1, CHASSIS.fdb.leg[0].joint.T2, F0_Tp);
}

/**
 * @brief  更新底盘电机数据
 * @param  none
 */
static void UpdateMotorStatus(void)
{
    for (uint8_t i = 0; i < 4; i++) {
        GetMotorMeasure(&CHASSIS.joint_motor[i]);
    }

    for (uint8_t i = 0; i < 2; i++) {
        GetMotorMeasure(&CHASSIS.wheel_motor[i]);
    }
}

static void UpdateBodyStatus(void)
{
    // 更新陀螺仪反馈数据
    // 欧拉角数组为 [yaw,pitch,roll]；近直立时 Roll 角速度对应陀螺仪 X 轴。
    CHASSIS.fdb.body.roll = GetImuAngle(INS_ROLL_ADDRESS_OFFSET);
    CHASSIS.fdb.body.roll_dot = GetImuVelocity(AX_X);

    CHASSIS.fdb.body.pitch = GetImuAngle(AX_PITCH);
    CHASSIS.fdb.body.pitch_dot = GetImuVelocity(AX_PITCH);

    // 欧拉角数组为 [yaw,pitch,roll]，陀螺仪数组为 [x,y,z]，不能共用下标。
    CHASSIS.fdb.body.yaw = GetImuAngle(INS_YAW_ADDRESS_OFFSET);
    // 水平转动实测：当前 Yaw 角度变化率与 Z 轴陀螺仪反号，近直立时 yaw_dot = -gyro_z。
    CHASSIS.fdb.body.yaw_dot = -GetImuVelocity(AX_Z);

    LowPassFilterCalc(&CHASSIS.lpf.roll, CHASSIS.fdb.body.roll);

    // 更新加速度反馈数据，记录下来方便使用
    float ax = GetImuAccel(AX_X);
    float ay = GetImuAccel(AX_Y);
    float az = GetImuAccel(AX_Z);
    // 计算几个常用的三角函数值，减少重复计算
    float cos_roll = cosf(CHASSIS.fdb.body.roll);
    float sin_roll = sinf(CHASSIS.fdb.body.roll);
    float cos_pitch = cosf(CHASSIS.fdb.body.pitch);
    float sin_pitch = sinf(CHASSIS.fdb.body.pitch);
    float cos_yaw = cosf(CHASSIS.fdb.body.yaw);
    float sin_yaw = sinf(CHASSIS.fdb.body.yaw);

    // 计算重力加速度在各个轴上的分量相反值
    CHASSIS.fdb.body.gx = GRAVITY * sin_pitch;
    CHASSIS.fdb.body.gy = -GRAVITY * sin_roll * cos_pitch;
    CHASSIS.fdb.body.gz = -GRAVITY * cos_roll * cos_pitch;

    // 消除重力加速度的影响，获取机体坐标系下的加速度
    CHASSIS.fdb.body.x_accel = ax + CHASSIS.fdb.body.gx;
    CHASSIS.fdb.body.y_accel = ay + CHASSIS.fdb.body.gy;
    CHASSIS.fdb.body.z_accel = az + CHASSIS.fdb.body.gz;

    // 计算从机体坐标系到大地坐标系的旋转矩阵
    // clang-format off
    float R[3][3] = {
        {cos_pitch * cos_yaw, sin_roll * sin_pitch * cos_yaw - cos_roll * sin_yaw, cos_roll * sin_pitch * cos_yaw + sin_roll * sin_yaw},
        {cos_pitch * sin_yaw, sin_roll * sin_pitch * sin_yaw + cos_roll * cos_yaw, cos_roll * sin_pitch * sin_yaw - sin_roll * cos_yaw},
        {-sin_pitch         , sin_roll * cos_pitch                               , cos_roll * cos_pitch                               }
    };
    // clang-format on

    // 更新大地坐标系下的加速度
    CHASSIS.fdb.world.x_accel = R[0][0] * ax + R[0][1] * ay + R[0][2] * az;
    CHASSIS.fdb.world.y_accel = R[1][0] * ax + R[1][1] * ay + R[1][2] * az;
    CHASSIS.fdb.world.z_accel = R[2][0] * ax + R[2][1] * ay + R[2][2] * az - GRAVITY;

    // 更新...
    CHASSIS.fdb.body.phi = -CHASSIS.fdb.body.pitch;
    CHASSIS.fdb.body.phi_dot = -CHASSIS.fdb.body.pitch_dot;

    CHASSIS.fdb.body.x_acc = CHASSIS.fdb.body.x_accel;
}

/**
 * @brief  更新腿部状态
 * @param  none
 */
static void UpdateLegStatus(void)
{
    uint8_t i = 0;
    // =====更新关节姿态=====
    // CHASSIS.fdb.leg[0].joint.Phi1 =
    //     theta_transform(CHASSIS.joint_motor[0].fdb.pos, J0_ANGLE_OFFSET, J0_DIRECTION, 1);
    // CHASSIS.fdb.leg[0].joint.Phi4 =
    //     theta_transform(CHASSIS.joint_motor[1].fdb.pos, J1_ANGLE_OFFSET, J1_DIRECTION, 1);
    // CHASSIS.fdb.leg[1].joint.Phi1 =
    //     theta_transform(CHASSIS.joint_motor[2].fdb.pos, J2_ANGLE_OFFSET, J2_DIRECTION, 1);
    // CHASSIS.fdb.leg[1].joint.Phi4 =
    //     theta_transform(CHASSIS.joint_motor[3].fdb.pos, J3_ANGLE_OFFSET, J3_DIRECTION, 1);

    CHASSIS.fdb.leg[0].joint.Phi1 =
        theta_transform(CHASSIS.joint_motor[0].fdb.pos, J0_ANGLE_OFFSET, J0_DIRECTION, 1);
    CHASSIS.fdb.leg[0].joint.Phi4 =
        theta_transform(CHASSIS.joint_motor[1].fdb.pos, J1_ANGLE_OFFSET, J1_DIRECTION, 1);
    CHASSIS.fdb.leg[1].joint.Phi1 =
        theta_transform(CHASSIS.joint_motor[2].fdb.pos, J2_ANGLE_OFFSET, J2_DIRECTION, 1);
    CHASSIS.fdb.leg[1].joint.Phi4 =
        theta_transform(CHASSIS.joint_motor[3].fdb.pos, J3_ANGLE_OFFSET, J3_DIRECTION, 1);
    CHASSIS.fdb.leg[0].joint.dPhi1 = CHASSIS.joint_motor[0].fdb.vel * (J0_DIRECTION);
    CHASSIS.fdb.leg[0].joint.dPhi4 = CHASSIS.joint_motor[1].fdb.vel * (J1_DIRECTION);
    CHASSIS.fdb.leg[1].joint.dPhi1 = CHASSIS.joint_motor[2].fdb.vel * (J2_DIRECTION);
    CHASSIS.fdb.leg[1].joint.dPhi4 = CHASSIS.joint_motor[3].fdb.vel * (J3_DIRECTION);

    CHASSIS.fdb.leg[0].joint.T1 = CHASSIS.joint_motor[0].fdb.tor * (J0_DIRECTION);
    CHASSIS.fdb.leg[0].joint.T2 = CHASSIS.joint_motor[1].fdb.tor * (J1_DIRECTION);
    CHASSIS.fdb.leg[1].joint.T1 = CHASSIS.joint_motor[2].fdb.tor * (J2_DIRECTION);
    CHASSIS.fdb.leg[1].joint.T2 = CHASSIS.joint_motor[3].fdb.tor * (J3_DIRECTION);

    // =====更新驱动轮姿态=====
    //CHASSIS.fdb.leg[0].wheel.Velocity = CHASSIS.wheel_motor[0].fdb.vel * (W0_DIRECTION);
    //CHASSIS.fdb.leg[1].wheel.Velocity = CHASSIS.wheel_motor[1].fdb.vel * (W1_DIRECTION);
    CHASSIS.fdb.leg[0].wheel.Velocity =
        CHASSIS.wheel_motor[0].fdb.vel / CHASSIS.wheel_motor[0].reduction_ratio * W0_DIRECTION;
    CHASSIS.fdb.leg[1].wheel.Velocity =
        CHASSIS.wheel_motor[1].fdb.vel / CHASSIS.wheel_motor[1].reduction_ratio * W1_DIRECTION;
    // =====更新摆杆姿态=====
    float L0_Phi0[2];
    float dL0_dPhi0[2];
    for (i = 0; i < 2; i++) {
        float last_dL0 = CHASSIS.fdb.leg[i].rod.dL0;
        float last_dPhi0 = CHASSIS.fdb.leg[i].rod.dPhi0;
        float last_dTheta = CHASSIS.fdb.leg[i].rod.dTheta;

        // 更新位置信息
        GetL0AndPhi0(CHASSIS.fdb.leg[i].joint.Phi1, CHASSIS.fdb.leg[i].joint.Phi4, L0_Phi0);

        CHASSIS.fdb.leg[i].rod.L0 = L0_Phi0[0];
        CHASSIS.fdb.leg[i].rod.Phi0 = L0_Phi0[1];
        CHASSIS.fdb.leg[i].rod.Theta = M_PI_2 - CHASSIS.fdb.leg[i].rod.Phi0 - CHASSIS.fdb.body.phi;

        // 计算雅可比矩阵
        CalcJacobian(
            CHASSIS.fdb.leg[i].joint.Phi1, CHASSIS.fdb.leg[i].joint.Phi4, CHASSIS.fdb.leg[i].J);

        // 更新速度信息
        GetdL0AnddPhi0(
            CHASSIS.fdb.leg[i].J, CHASSIS.fdb.leg[i].joint.dPhi1, CHASSIS.fdb.leg[i].joint.dPhi4,
            dL0_dPhi0);
        CHASSIS.fdb.leg[i].rod.dL0 = dL0_dPhi0[0];
        CHASSIS.fdb.leg[i].rod.dPhi0 = dL0_dPhi0[1];
        // rod.Theta = PI/2 - Phi0 + leg_state.phi；后者的正确角速度为 body.phi_dot。
        CHASSIS.fdb.leg[i].rod.dTheta = -CHASSIS.fdb.leg[i].rod.dPhi0 + CHASSIS.fdb.body.phi_dot;

        // 更新加速度信息
        float accel = (CHASSIS.fdb.leg[i].rod.dL0 - last_dL0) / (CHASSIS.duration * MS_TO_S);
        CHASSIS.fdb.leg[i].rod.ddL0 = accel;

        accel = (CHASSIS.fdb.leg[i].rod.dPhi0 - last_dPhi0) / (CHASSIS.duration * MS_TO_S);
        CHASSIS.fdb.leg[i].rod.ddPhi0 = accel;

        accel = (CHASSIS.fdb.leg[i].rod.dTheta - last_dTheta) / (CHASSIS.duration * MS_TO_S);
        CHASSIS.fdb.leg[i].rod.ddTheta = accel;

        // 差分计算腿长变化率和腿角速度
        float ddot_z_M = CHASSIS.fdb.world.z_accel;
        float l0 = CHASSIS.fdb.leg[i].rod.L0;
        float v_l0 = CHASSIS.fdb.leg[i].rod.dL0;
        float theta = CHASSIS.fdb.leg[i].rod.Theta;
        float w_theta = CHASSIS.fdb.leg[i].rod.dTheta;

        float dot_v_l0 = CHASSIS.fdb.leg[i].rod.ddL0;
        float dot_w_theta = CHASSIS.fdb.leg[i].rod.ddTheta;
        // clang-format off
        float ddot_z_w = ddot_z_M 
                    - dot_v_l0 * cosf(theta) 
                    + 2.0f * v_l0 * w_theta * sinf(theta) 
                    + l0 * dot_w_theta * sinf(theta) 
                    + l0 * w_theta * w_theta * cosf(theta);
        // clang-format on

        // 计算支撑力
        float F[2];
        GetLegForce(
            CHASSIS.fdb.leg[i].J, CHASSIS.fdb.leg[i].joint.T1, CHASSIS.fdb.leg[i].joint.T2, F);
        float F0 = F[0];
        float Tp = F[1];

        float P = F0 * cosf(theta) + Tp * sinf(theta) / l0;
        CHASSIS.fdb.leg[i].Fn = P + WHEEL_MASS * (9.8f + ddot_z_w);
        if (CHASSIS.fdb.leg[i].Fn < TAKE_OFF_FN_THRESHOLD) {
            CHASSIS.fdb.leg[i].touch_time = 0;
            CHASSIS.fdb.leg[i].take_off_time += CHASSIS.duration;
        } else {
            CHASSIS.fdb.leg[i].touch_time += CHASSIS.duration;
            CHASSIS.fdb.leg[i].take_off_time = 0;
        }
    }
}

static void UpdateCalibrateStatus(void)
{
    if ((CHASSIS.mode == CHASSIS_CALIBRATE) &&
        fabs(CHASSIS.joint_motor[0].fdb.pos) < ZERO_POS_THRESHOLD &&
        fabs(CHASSIS.joint_motor[1].fdb.pos) < ZERO_POS_THRESHOLD &&
        fabs(CHASSIS.joint_motor[2].fdb.pos) < ZERO_POS_THRESHOLD &&
        fabs(CHASSIS.joint_motor[3].fdb.pos) < ZERO_POS_THRESHOLD) {
        CALIBRATE.calibrated = true;
    }

    // 校准模式的相关反馈数据
    uint32_t now = HAL_GetTick();
    if (CHASSIS.mode == CHASSIS_CALIBRATE) {
        for (uint8_t i = 0; i < 4; i++) {
            CALIBRATE.velocity[i] = CHASSIS.joint_motor[i].fdb.vel;
            if (CALIBRATE.velocity[i] > CALIBRATE_STOP_VELOCITY) {  // 速度大于阈值时重置计时
                CALIBRATE.reached[i] = false;
                CALIBRATE.stpo_time[i] = now;
            } else {
                if (now - CALIBRATE.stpo_time[i] > CALIBRATE_STOP_TIME) {
                    CALIBRATE.reached[i] = true;
                }
            }
        }
    }
}

#define StateTransfer()    \
    CHASSIS.step_time = 0; \
    CHASSIS.step = TRANSITION_MATRIX[CHASSIS.step];

static void UpdateStepStatus(void)
{
    CHASSIS.step_time += CHASSIS.duration;

    if (CHASSIS.mode == CHASSIS_CUSTOM) {
        if (0 && (GetDt7RcCh(DT7_CH_RH) < -0.9f)) {  // 遥控器左侧水平摇杆打到左边切换至跳跃状态
            CHASSIS.step_time = 0;
            CHASSIS.step = JUMP_STEP_SQUST;
        } else if (CHASSIS.step == JUMP_STEP_SQUST) {  // 跳跃——蹲下蓄力状态
            if (CHASSIS.fdb.leg[0].rod.L0 < MIN_LEG_LENGTH + 0.02f &&
                CHASSIS.fdb.leg[1].rod.L0 < MIN_LEG_LENGTH + 0.02f) {
                StateTransfer();
            }
        } else if (CHASSIS.step == JUMP_STEP_JUMP) {  // 跳跃——起跳状态
            if (CHASSIS.fdb.leg[0].rod.L0 > MAX_LEG_LENGTH - 0.03f &&
                CHASSIS.fdb.leg[1].rod.L0 > MAX_LEG_LENGTH - 0.03f) {
                StateTransfer();
            }
        } else if (CHASSIS.step == JUMP_STEP_RECOVERY) {  // 跳跃——收腿状态
            if (CHASSIS.step_time > 1000) {               // 1000ms后切换状态
                StateTransfer();
            }
        } else if (CHASSIS.step != NORMAL_STEP && CHASSIS.step_time > MAX_STEP_TIME) {
            // 状态持续时间超过 MAX_STEP_TIME ，自动切换到NORMAL状态
            CHASSIS.step_time = 0;
            CHASSIS.step = NORMAL_STEP;
        }
    } else {
        CHASSIS.step_time = 0;
        CHASSIS.step = NORMAL_STEP;
    }
}
#undef StateTransfer

/**
 * @brief  机体运动状态观测器
 * @param  none
 */
static void BodyMotionObserve(void)
{
    // clang-format off
    float speed = WHEEL_RADIUS * (CHASSIS.fdb.leg[0].wheel.Velocity + CHASSIS.fdb.leg[1].wheel.Velocity) / 2;
    // clang-format on

    // 使用kf同时估计加速度和速度,滤波更新
    OBSERVER.body.v_kf.MeasuredVector[0] = speed;                   // 输入轮速
    OBSERVER.body.v_kf.MeasuredVector[1] = CHASSIS.fdb.body.x_acc;  // 输入加速度
    OBSERVER.body.v_kf.F_data[1] = CHASSIS.duration * MS_TO_S;      // 更新采样时间

    Kalman_Filter_Update(&OBSERVER.body.v_kf);
    CHASSIS.fdb.body.x_dot_obv = OBSERVER.body.v_kf.xhat_data[0];
    CHASSIS.fdb.body.x_acc_obv = OBSERVER.body.v_kf.xhat_data[1];

    // 全状态 LQR 需要连续的位置反馈。位置反馈与目标位置都不做固定距离钳位，
    // 否则连续行驶越过边界后，x 误差会失真并让速度指令提前失效。
    CHASSIS.fdb.body.x +=
        CHASSIS.fdb.body.x_dot_obv * CHASSIS.duration * MS_TO_S;

    // 更新2条腿的状态向量
    uint8_t i = 0;
    for (i = 0; i < 2; i++) {
        // clang-format off
        CHASSIS.fdb.leg_state[i].theta     = -(M_PI_2 - CHASSIS.fdb.leg[i].rod.Phi0 - CHASSIS.fdb.body.phi);
        // theta = Phi0 - leg_state.phi - PI/2，故 theta_dot = dPhi0 - phi_dot。
        CHASSIS.fdb.leg_state[i].theta_dot = CHASSIS.fdb.leg[i].rod.dPhi0 - CHASSIS.fdb.body.phi_dot;
        CHASSIS.fdb.leg_state[i].x         = -CHASSIS.fdb.body.x;
        CHASSIS.fdb.leg_state[i].x_dot     = -CHASSIS.fdb.body.x_dot_obv;
        CHASSIS.fdb.leg_state[i].phi       = -CHASSIS.fdb.body.phi;
        CHASSIS.fdb.leg_state[i].phi_dot   = CHASSIS.fdb.body.phi_dot;
        // clang-format on
    }
}

/******************************************************************/
/* Reference                                                      */
/*----------------------------------------------------------------*/
/* main function:      ChassisReference                           */
/* auxiliary function: None                                       */
/******************************************************************/

/**
 * @brief          更新目标量
 * @param[in]      none
 * @retval         none
 */
static ChassisDrawBackInput_t ChassisReadDrawBackInput(void)
{
    ChassisDrawBackInput_t input;

    for (uint8_t i = 0; i < 2; i++) {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        input.leg_length_m[i] = leg->rod.L0;
        input.leg_length_rate_mps[i] = leg->rod.dL0;
        input.leg_angle_rad[i] = leg->rod.Theta;
        // 对 Theta = PI/2 - Phi0 - body.phi 求导。
        input.leg_angle_rate_radps[i] = -leg->rod.dPhi0 - CHASSIS.fdb.body.phi_dot;
    }

    input.body_pitch_rad = CHASSIS.fdb.body.pitch;
    input.body_roll_error_rad = PosDebugRollFeedback(
        CHASSIS.fdb.body.roll,
        POS_DEBUG_ROLL_ZERO_RAD,
        POS_DEBUG_ROLL_ANGLE_DIRECTION);

    return input;
}

static void ApplyDrawBackLegCommand(const ChassisDrawBackOutput_t *output)
{
    for (uint8_t i = 0; i < 2; i++) {
        CHASSIS.cmd.leg[i].rod.F = output->leg_force_n[i];
        CHASSIS.cmd.leg[i].rod.Tp = output->hip_torque_nm[i];
        CalcVmc(
            output->leg_force_n[i],
            output->hip_torque_nm[i],
            CHASSIS.fdb.leg[i].J,
            CHASSIS.cmd.leg[i].joint.T);

        for (uint8_t j = 0; j < 2; j++) {
            if (!isfinite(CHASSIS.cmd.leg[i].joint.T[j])) {
                CHASSIS.cmd.leg[i].joint.T[j] = 0.0f;
            }
        }
    }
}

static void ResetBodyVelocityObserver(void)
{
    if (OBSERVER.body.v_kf.xhat_data == NULL ||
        OBSERVER.body.v_kf.xhatminus_data == NULL ||
        OBSERVER.body.v_kf.P_data == NULL ||
        OBSERVER.body.v_kf.Pminus_data == NULL) {
        return;
    }

    const float wheel_speed = WHEEL_RADIUS * 0.5f *
        (CHASSIS.fdb.leg[0].wheel.Velocity + CHASSIS.fdb.leg[1].wheel.Velocity);

    memset(OBSERVER.body.v_kf.xhat_data, 0,
           sizeof(float) * OBSERVER.body.v_kf.xhatSize);
    memset(OBSERVER.body.v_kf.xhatminus_data, 0,
           sizeof(float) * OBSERVER.body.v_kf.xhatSize);
    OBSERVER.body.v_kf.xhat_data[0] = wheel_speed;

    const float P[4] = {100000.0f, 0.0f, 0.0f, 100000.0f};
    memcpy(OBSERVER.body.v_kf.P_data, P, sizeof(P));
    memcpy(OBSERVER.body.v_kf.Pminus_data, P, sizeof(P));
}

static void ResetPosDebugControllers(void)
{
    PID_clear(&CHASSIS.pid.pos_debug_leg_length_force[0]);
    PID_clear(&CHASSIS.pid.pos_debug_leg_length_force[1]);
    PID_clear(&CHASSIS.pid.wheel_stop[0]);
    PID_clear(&CHASSIS.pid.wheel_stop[1]);
    PID_clear(&CHASSIS.pid.yaw_angle);
    PID_clear(&CHASSIS.pid.yaw_velocity);
    PID_clear(&CHASSIS.pid.roll_angle);
    PosDebugRollPidReset(&pos_debug_roll_pid);
}

#if POS_DEBUG_YAW_ENABLE && POS_DEBUG_YAW_SPIN_ENABLE
/**
 * @brief          模式开关上档时，POS_DEBUG 的 yaw 使用恒定角速度自转而不是跟随云台
 * @param[in]      none
 * @retval         true-上档自转，false-中档保持原有跟随云台逻辑
 */
static bool PosDebugYawSpinActive(void)
{
    return switch_is_up(CHASSIS.rc->rc.s[CHASSIS_MODE_CHANNEL]);
}
#endif

void ChassisReference(void)
{
    int16_t rc_x = 0, rc_wz = 0;
    int16_t rc_length = 0, rc_pos_debug_x = 0, rc_angle = 0;
    int16_t rc_roll = 0;
    rc_deadband_limit(CHASSIS.rc->rc.ch[CHASSIS_X_CHANNEL], rc_x, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(CHASSIS.rc->rc.ch[CHASSIS_WZ_CHANNEL], rc_wz, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(
        CHASSIS.rc->rc.ch[POS_DEBUG_X_CHANNEL], rc_pos_debug_x, CHASSIS_RC_DEADLINE);
    // ch[1] 在 POS_DEBUG 中用于前后速度；其他模式继续沿用原来的腿长输入。
    rc_length = rc_pos_debug_x;
    rc_deadband_limit(CHASSIS.rc->rc.ch[0], rc_angle, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(CHASSIS.rc->rc.ch[CHASSIS_ROLL_CHANNEL], rc_roll, CHASSIS_RC_DEADLINE);

    // 计算速度向量
    ChassisSpeedVector_t v_set = {0.0f, 0.0f, 0.0f};
    v_set.vx = rc_x * RC_TO_ONE * MAX_SPEED_VECTOR_VX;
    v_set.vy = 0;
    v_set.wz = -rc_wz * RC_TO_ONE * MAX_SPEED_VECTOR_WZ;
    switch (CHASSIS.mode) {
        case CHASSIS_FREE: {  // 底盘自由模式下，控制量为底盘坐标系下的速度
            CHASSIS.ref.speed_vector.vx = v_set.vx;
            CHASSIS.ref.speed_vector.vy = 0;
            CHASSIS.ref.speed_vector.wz = v_set.wz;
            break;
        }
        case CHASSIS_CUSTOM: {
            CHASSIS.ref.speed_vector.vx = v_set.vx;
            CHASSIS.ref.speed_vector.vy = 0;
            CHASSIS.ref.speed_vector.wz = v_set.wz;
            break;
        }
        case CHASSIS_FOLLOW_GIMBAL_YAW: {  // 云台跟随模式下，控制量为云台坐标系下的速度，需要进行坐标转换
            float delta_yaw = GetGimbalDeltaYawMid();
            CHASSIS.ref.speed_vector.vx = v_set.vx * cosf(delta_yaw);
            CHASSIS.ref.speed_vector.vy = 0;
            if (GetGimbalInitJudgeReturn()) {
                CHASSIS.ref.speed_vector.wz = 0;
            } else {
                CHASSIS.ref.speed_vector.wz =
                    PID_calc(&CHASSIS.pid.chassis_follow_gimbal, -delta_yaw, 0);
            }
        } break;
        case CHASSIS_AUTO: {  // 底盘自动模式，控制量为云台坐标系下的速度，需要进行坐标转换
            CHASSIS.ref.speed_vector.vx = v_set.vx;
            CHASSIS.ref.speed_vector.vy = 0;
            CHASSIS.ref.speed_vector.wz = v_set.wz;
            break;
        }
        case CHASSIS_STAND_UP: {
            CHASSIS.ref.speed_vector.vx = 0;
            CHASSIS.ref.speed_vector.vy = 0;
            CHASSIS.ref.speed_vector.wz = 0;
        } break;
        default:
            CHASSIS.ref.speed_vector.vx = 0;
            CHASSIS.ref.speed_vector.vy = 0;
            CHASSIS.ref.speed_vector.wz = 0;
            break;
    }

    // 计算期望状态
    // clang-format off
    for (uint8_t i = 0; i < 2; i++) {
        CHASSIS.ref.leg_state[i].theta     =  0;
        CHASSIS.ref.leg_state[i].theta_dot =  0;
        CHASSIS.ref.leg_state[i].x         =  0;//CHASSIS.ref.speed_vector.vx * CHASSIS_CONTROL_TIME_S * X_ADD_RATIO;
        CHASSIS.ref.leg_state[i].x_dot     =  0;//CHASSIS.ref.speed_vector.vx;
        CHASSIS.ref.leg_state[i].phi       =  0;
        CHASSIS.ref.leg_state[i].phi_dot   =  0;
    }
    // clang-format on

    // 腿部控制
    static float angle = M_PI_2;
    static float length = 0.12f;
    static float pos_debug_x_ref = 0.0f;
    static float pos_debug_x_dot_ref = 0.0f;
    static float pos_debug_yaw_ref = 0.0f;
    static ChassisMode_e last_mode = CHASSIS_OFF;
#if POS_DEBUG_YAW_ENABLE && POS_DEBUG_YAW_SPIN_ENABLE
    static bool pos_debug_yaw_spin_last = false;
#endif
    switch (CHASSIS.mode) {
        case CHASSIS_STAND_UP: {
            length = 0.12f;
            angle = M_PI_2;
        } break;
        case CHASSIS_DEBUG: {
            length = 0.12f;
            CHASSIS.ref.leg_state[0].theta = rc_angle * RC_TO_ONE * 0.3f;
            CHASSIS.ref.leg_state[1].theta = rc_angle * RC_TO_ONE * 0.3f;
        }
        case CHASSIS_FOLLOW_GIMBAL_YAW:
        case CHASSIS_CUSTOM: {
            angle = M_PI_2 + rc_angle * RC_TO_ONE * 0.3f;
            length = 0.18f + rc_length * RC_TO_ONE * 0.05f;  //0.24f + rc_length * RC_TO_ONE * 0.05f

            if (CHASSIS.step == JUMP_STEP_SQUST) {
                length = MIN_LEG_LENGTH;
            } else if (CHASSIS.step == JUMP_STEP_JUMP) {
                length = MAX_LEG_LENGTH;
            } else if (CHASSIS.step == JUMP_STEP_RECOVERY) {
                length = MIN_LEG_LENGTH + 0.05f;
            }
        } break;
        case CHASSIS_POS_DEBUG: {
            const float pos_debug_control_dt = CHASSIS.duration * MS_TO_S;

            // 进入 POS_DEBUG 时清一次历史量，防止上一轮起立或 LQR 的参考残留。
            if (last_mode != CHASSIS_POS_DEBUG) {
                ResetPosDebugControllers();
                ChassisDrawBack_Reset(&CHASSIS.draw_back);
                draw_back_handoff_done = false;
                draw_back_theta_handoff_active = false;

                length = 0.5f *
                    (CHASSIS.fdb.leg[0].rod.L0 + CHASSIS.fdb.leg[1].rod.L0);
                pos_debug_x_ref = CHASSIS.fdb.leg_state[0].x;
                pos_debug_x_dot_ref = 0.0f;
                pos_debug_yaw_ref = rad_format(CHASSIS.fdb.body.yaw);
            }

            const ChassisDrawBackInput_t draw_back_input = ChassisReadDrawBackInput();

            if (CHASSIS.draw_back.state == CHASSIS_DRAWBACK_IDLE) {
                ChassisDrawBack_Start(
                    &CHASSIS.draw_back, &draw_back_input, HAL_GetTick());
            }

            if (CHASSIS.draw_back.state == CHASSIS_DRAWBACK_RETRACT ||
                CHASSIS.draw_back.state == CHASSIS_DRAWBACK_SETTLE) {
                (void)ChassisDrawBack_Update(
                    &CHASSIS.draw_back, &draw_back_input, HAL_GetTick(),
                    pos_debug_control_dt, &draw_back_output);
            }

            if (CHASSIS.draw_back.state == CHASSIS_DRAWBACK_FAULT) {
                CHASSIS.error_code |= STAND_UP_TIMEOUT_OFFSET;
                CHASSIS.mode = CHASSIS_SAFE;
                break;
            }

            if (CHASSIS.draw_back.state == CHASSIS_DRAWBACK_DONE &&
                !draw_back_handoff_done) {
                ResetPosDebugControllers();
                draw_back_theta_handoff[0] = -draw_back_input.leg_angle_rad[0];
                draw_back_theta_handoff[1] = -draw_back_input.leg_angle_rad[1];
                draw_back_theta_handoff_active = true;
                ResetBodyVelocityObserver();

                length = 0.5f *
                    (draw_back_input.leg_length_m[0] + draw_back_input.leg_length_m[1]);
                pos_debug_x_ref = CHASSIS.fdb.leg_state[0].x;
                pos_debug_x_dot_ref = 0.0f;
                pos_debug_yaw_ref = rad_format(CHASSIS.fdb.body.yaw);
                draw_back_handoff_done = true;
            }

            if (CHASSIS.draw_back.state != CHASSIS_DRAWBACK_DONE) {
                length = 0.5f *
                    (draw_back_input.leg_length_m[0] + draw_back_input.leg_length_m[1]);
                angle = M_PI_2;
                pos_debug_x_ref = CHASSIS.fdb.leg_state[0].x;
                pos_debug_x_dot_ref = 0.0f;
                pos_debug_yaw_ref = rad_format(CHASSIS.fdb.body.yaw);
                CHASSIS.ref.body.yaw = pos_debug_yaw_ref;
                for (uint8_t i = 0; i < 2; i++) {
                    CHASSIS.ref.leg_state[i].x = CHASSIS.fdb.leg_state[i].x;
                    CHASSIS.ref.leg_state[i].x_dot = 0.0f;
                }
                // 此阶段速度目标保持为 0，不积累前后位移或 Yaw 请求。
                break;
            }

#if POS_DEBUG_YAW_ENABLE && POS_DEBUG_YAW_SPIN_ENABLE
            // 上档自转与中档跟随云台之间切换时清一次 yaw 环，
            // 避免自转时的角速度内环积分被带进跟随模式（反之亦然）。
            const bool yaw_spin_active = PosDebugYawSpinActive();
            if (yaw_spin_active != pos_debug_yaw_spin_last) {
                PID_clear(&CHASSIS.pid.yaw_angle);
                PID_clear(&CHASSIS.pid.yaw_velocity);
                pos_debug_yaw_spin_last = yaw_spin_active;
            }
#endif

            // 中档目标 0.20 m、上档目标 0.35 m，切换时限制目标腿长变化速度。
            length = PosDebugVelocityStep(
                length, pos_debug_leg_length_target,
                POS_DEBUG_LEG_LENGTH_RATE_MAX, pos_debug_control_dt);

            /*
             * rc.ch[1] 给出速度请求，经过加速度斜坡后再积分得到目标位移。
             * 松杆时先平滑减速到 0，然后保持 x_ref；不限制累计行程。
             */
            const float pos_debug_x_dot_request =
                POS_DEBUG_X_REF_DIRECTION *
                fp32_constrain(rc_pos_debug_x * RC_TO_ONE, -1.0f, 1.0f) *
                POS_DEBUG_X_REF_SPEED_MAX;

            pos_debug_x_dot_ref = PosDebugVelocityStep(
                pos_debug_x_dot_ref, pos_debug_x_dot_request,
                POS_DEBUG_X_REF_ACCEL_MAX, pos_debug_control_dt);
            pos_debug_x_ref += pos_debug_x_dot_ref * pos_debug_control_dt;

            CHASSIS.ref.speed_vector.vx = pos_debug_x_dot_ref;
            for (uint8_t i = 0; i < 2; i++) {
                CHASSIS.ref.leg_state[i].x = pos_debug_x_ref;
                CHASSIS.ref.leg_state[i].x_dot = pos_debug_x_dot_ref;
            }

            angle = M_PI_2;

        #if POS_DEBUG_YAW_ENABLE
        #if POS_DEBUG_YAW_SPIN_ENABLE
            // 模式开关上档：yaw 不跟随云台，改为恒定角速度自转。
            if (yaw_spin_active) {
                /*
                 * 目标角速度在 YawController 中直接作为角速度内环设定值；
                 * ref.body.yaw 保持跟踪实测角，退出自转时不会积累角度误差。
                 */
                pos_debug_yaw_ref = rad_format(CHASSIS.fdb.body.yaw);
                CHASSIS.ref.speed_vector.wz = POS_DEBUG_YAW_SPIN_RATE;
            } else {
        #endif
        #if POS_DEBUG_YAW_FOLLOW_GIMBAL_ENABLE
            /*
             * 底盘跟随云台：板间串口收到的 yaw_motor_pos 是云台相对底盘的 yaw 偏角，
             * 直接作为底盘 yaw 的角度误差。云台初始化完成前保持当前朝向，
             * 不使用尚未校准的相对角（GetGimbalInitJudgeReturn() 为 true 表示初始化完成）。
             */
            float yaw_follow_error = 0.0f;
            if (GetGimbalInitJudgeReturn()) {
                yaw_follow_error = PosDebugYawFollowError(
                    POS_DEBUG_YAW_FOLLOW_DIRECTION *
                        (GetGimbalDeltaYawMid() - POS_DEBUG_YAW_FOLLOW_OFFSET),
                    POS_DEBUG_YAW_FOLLOW_DEADBAND);
            }

            // 跟随模式不再使用遥控器速率，前馈置 0，转向由角度外环给出。
            CHASSIS.ref.speed_vector.wz = 0.0f;

        #if POS_DEBUG_YAW_ANGLE_LOOP_ENABLE
            // 目标角 = 实测 + 误差；YawController 内部按 rad_format(ref - fdb) 取误差。
            pos_debug_yaw_ref = rad_format(CHASSIS.fdb.body.yaw + yaw_follow_error);
        #else
            // 无角度外环时直接按同一比例律给出目标角速度。
            CHASSIS.ref.speed_vector.wz = fp32_constrain(
                KP_CHASSIS_YAW_ANGLE * yaw_follow_error,
                -MAX_OUT_CHASSIS_YAW_ANGLE,
                MAX_OUT_CHASSIS_YAW_ANGLE);
            pos_debug_yaw_ref = rad_format(CHASSIS.fdb.body.yaw);
        #endif

        #else
            // 保持当前工程的遥控器转向极性：
            // rc_wz 左打为负，因此加负号后得到正的 yaw 指令。
            float yaw_rc_rate =
                -rc_wz * RC_TO_ONE * POS_DEBUG_YAW_REF_RATE_MAX;

            // 内环单独调试时，该变量直接作为目标角速度。
            CHASSIS.ref.speed_vector.wz = yaw_rc_rate;

        #if POS_DEBUG_YAW_ANGLE_LOOP_ENABLE
            // add 目标限制相对机体的超前量，不限制累计旋转圈数。
            // 跟踪不及时不再积累到 ±PI，防止最短路径误差突然反号。
            pos_debug_yaw_ref = PosDebugYawReferenceStep(
                pos_debug_yaw_ref, CHASSIS.fdb.body.yaw,
                yaw_rc_rate, pos_debug_control_dt, POS_DEBUG_YAW_REF_LEAD_MAX);
        #else
            // 只调角速度内环时，不积累目标角度。
            pos_debug_yaw_ref = rad_format(CHASSIS.fdb.body.yaw);
        #endif
        #endif  // POS_DEBUG_YAW_FOLLOW_GIMBAL_ENABLE
        #if POS_DEBUG_YAW_SPIN_ENABLE
            }
        #endif

            CHASSIS.ref.body.yaw = pos_debug_yaw_ref;
        #else
            // 关闭 Yaw 后目标始终跟随当前位置，避免重新开启时发生跳变。
            CHASSIS.ref.speed_vector.wz = 0.0f;
            CHASSIS.ref.body.yaw = CHASSIS.fdb.body.yaw;
        #endif
        } break;
        case CHASSIS_FREE: {
        } break;
        default: {
            angle = M_PI_2;
            length = 0.12f;
        }
    }
    length = fp32_constrain(length, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
    angle = fp32_constrain(angle, MIN_LEG_ANGLE, MAX_LEG_ANGLE);

    CHASSIS.ref.rod_L0[0] = length;
    CHASSIS.ref.rod_L0[1] = length;
    CHASSIS.ref.rod_Angle[0] = angle;
    CHASSIS.ref.rod_Angle[1] = angle;

    const float roll_ref_limit =
        (CHASSIS.mode == CHASSIS_POS_DEBUG && POS_DEBUG_ROLL_ENABLE)
            ? POS_DEBUG_ROLL_REF_MAX
            : MAX_ROLL;
    CHASSIS.ref.body.roll = fp32_constrain(
        -rc_roll * RC_TO_ONE * roll_ref_limit,
        -roll_ref_limit,
        roll_ref_limit);

    if (CHASSIS.mode != CHASSIS_POS_DEBUG) {
        ChassisDrawBack_Reset(&CHASSIS.draw_back);
        draw_back_handoff_done = false;
        draw_back_theta_handoff_active = false;
    }

    last_mode = CHASSIS.mode;
}

/******************************************************************/
/* Console                                                        */
/*----------------------------------------------------------------*/
/* main function:      ChassisConsole                             */
/* auxiliary function: LocomotionController                       */
/*                     LegTorqueController                        */
/*                     LegFeedForward                             */
/*                     CalcLQR                                    */
/*                     ConsoleZeroForce                           */
/*                     ConsoleCalibrate                           */
/*                     ConsoleNormal                              */
/*                     ConsoleDebug                               */
/*                     ConsolePosDebug                            */
/*                     ConsoleStandUp                             */
/******************************************************************/

static void LocomotionController(void);
// static void LegPositionController(void);
static void LegTorqueController(void);
static float LegFeedForward(float theta);
static void CalcLQR(float k[2][6], float x[6], float t[2]);
static float GetPosDebugThetaReference(float leg_length);
static void LegSplitController(void);
static void YawController(void);
static void RollController(void);


static void ConsoleZeroForce(void);
static void ConsoleCalibrate(void);
static void ConsoleNormal(void);
static void ConsoleDebug(void);
static void ConsolePosDebug(void);
static void ConsoleStandUp(void);

/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
void ChassisConsole(void)
{
    memset(&CHASSIS.cmd, 0, sizeof(CHASSIS.cmd));//每个控制周期清零所有 cmd，防止非活跃字段残留垃圾值
    if (CHASSIS.mode != CHASSIS_POS_DEBUG) {
        PosDebugRollPidReset(&pos_debug_roll_pid);
        PID_clear(&CHASSIS.pid.roll_angle);
    }
    switch (CHASSIS.mode) {
        case CHASSIS_CALIBRATE: {
            ConsoleCalibrate();
        } break;
        case CHASSIS_ZERO_CALIBRATE:
        case CHASSIS_SAFE: {
            ConsoleZeroForce();
        } break;
        case CHASSIS_FOLLOW_GIMBAL_YAW:
        case CHASSIS_CUSTOM:
        case CHASSIS_FREE: {
            ConsoleNormal();
        } break;
        case CHASSIS_DEBUG: {
            ConsoleDebug();
        } break;
        case CHASSIS_POS_DEBUG: {
            ConsolePosDebug();
        } break;
        case CHASSIS_STAND_UP: {
            ConsoleStandUp();
        } break;
        case CHASSIS_OFF:
        default: {
            ConsoleZeroForce();
        }
    }

#if CLOSE_LEG_LEFT
    memset(&CHASSIS.joint_motor[0].set, 0, sizeof(CHASSIS.joint_motor[0].set));
    memset(&CHASSIS.joint_motor[1].set, 0, sizeof(CHASSIS.joint_motor[1].set));
    memset(&CHASSIS.wheel_motor[0].set, 0, sizeof(CHASSIS.wheel_motor[0].set));
#endif

#if CLOSE_LEG_RIGHT
    memset(&CHASSIS.joint_motor[2].set, 0, sizeof(CHASSIS.joint_motor[2].set));
    memset(&CHASSIS.joint_motor[3].set, 0, sizeof(CHASSIS.joint_motor[3].set));
    memset(&CHASSIS.wheel_motor[1].set, 0, sizeof(CHASSIS.wheel_motor[1].set));
#endif

#if LIFTED_UP
    CHASSIS.wheel_motor[0].set.tor = 0;
    CHASSIS.wheel_motor[1].set.tor = 0;
    CHASSIS.wheel_motor[0].set.value = 0;
    CHASSIS.wheel_motor[1].set.value = 0;
#endif
}

/**
 * @brief      运动控制器
 */
static float LinearInterpolateClamped(
    float x, float x0, float y0, float x1, float y1)
{
    if (x <= x0) {
        return y0;
    }
    if (x >= x1) {
        return y1;
    }

    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}

/**
 * @brief 根据平均腿长对 POS_DEBUG 的 theta 平衡点做分段线性插值
 * @note  返回 theta_ref（正值），控制误差为 theta_fdb - theta_ref。
 */
static float GetPosDebugThetaReference(float leg_length)
{
    if (leg_length < POS_DEBUG_THETA_REF_L0_1) {
        return LinearInterpolateClamped(
            leg_length,
            POS_DEBUG_THETA_REF_L0_0, POS_DEBUG_THETA_REF_VALUE_0,
            POS_DEBUG_THETA_REF_L0_1, POS_DEBUG_THETA_REF_VALUE_1);
    }

    if (leg_length < POS_DEBUG_THETA_REF_L0_2) {
        return LinearInterpolateClamped(
            leg_length,
            POS_DEBUG_THETA_REF_L0_1, POS_DEBUG_THETA_REF_VALUE_1,
            POS_DEBUG_THETA_REF_L0_2, POS_DEBUG_THETA_REF_VALUE_2);
    }

    return LinearInterpolateClamped(
        leg_length,
        POS_DEBUG_THETA_REF_L0_2, POS_DEBUG_THETA_REF_VALUE_2,
        POS_DEBUG_THETA_REF_L0_3, POS_DEBUG_THETA_REF_VALUE_3);
}

/*============================================================================*/
/*  10 状态 LQR 的输入                                                        */
/*----------------------------------------------------------------------------*/
/*  这里是整个工程唯一允许对 LQR 输入“减目标 / 取负号”的地方，别处不要再翻。   */
/*  所有状态统一为 fdb - ref，与后面的 +K·x 配套。                            */
/*============================================================================*/
_Static_assert(
    sizeof(Lqr10State_t) == LQR10_STATE_COUNT * sizeof(float),
    "Lqr10State_t 必须是 N 个连续 float，否则与 K 表的列序对不上");

/**
 * @brief          采集 10 状态 LQR 的输入
 * @param[out]     st  状态向量
 * @param[in]      fdb 反馈
 * @param[in]      ref 目标
 * @retval         none
 */
static void Lqr10StateUpdate(Lqr10State_t * st, const Fdb_t * fdb, const Ref_t * ref)
{
    // 前后运动：模型 s 与 body.x 反号，故直接用 leg_state.x（= -body.x）
    st->s  = ref->leg_state[0].x - fdb->leg_state[0].x;
    st->ds = ref->leg_state[0].x_dot - fdb->leg_state[0].x_dot;

    // 航向：本机暂无可靠 yaw 反馈，先接 0（新 K 的 yaw 增益约 0.03，等于先关掉）。
    // 接入 IMU yaw 后只改这两行。
    st->phi_yaw  = 0.0f;
    st->dphi_yaw = 0.0f;

    // 左右腿摆角。ref.theta_dot 目前恒为 0，统一减法与原实现等价。
    st->theta_l  = fdb->leg_state[0].theta - ref->leg_state[0].theta;
    st->dtheta_l = fdb->leg_state[0].theta_dot - ref->leg_state[0].theta_dot;
    st->theta_r  = fdb->leg_state[1].theta - ref->leg_state[1].theta;
    st->dtheta_r = fdb->leg_state[1].theta_dot - ref->leg_state[1].theta_dot;

    // 机体俯仰：K 表的 theta_b 以“前倾为正”，本工程 leg_state.phi = -body.phi，
    // 所以直接从 body.phi 取，不再经 leg_state 绕一次符号。
    // 交叉验证：旧 6 状态 K 在 h=0.20 的 phi 增益 +4.81，新表 theta_b 增益
    // -4.82，取负后同号同量级，说明两者是同一物理量的镜像。
    st->theta_b = fdb->body.phi;

    // 注意：leg_state.phi_dot = +body.phi_dot，而 leg_state.phi = -body.phi，
    // 这两个量本身不是“值 + 导数”对。此处沿用原映射以保持行为不变；
    // 若台架确认俯仰角速度应与 theta_b 同号，把本行换成 fdb->body.phi_dot。
    st->dtheta_b = fdb->leg_state[0].phi_dot;
}

/**
 * @brief          结构体 -> 列向量
 * @param[in]      st 状态向量
 * @param[out]     x  列向量，顺序与 K 表一致
 * @retval         none
 * @note           显式逐项展开，不用 memcpy：以后改字段顺序会在这里暴露出来。
 */
static void Lqr10StateToVector(const Lqr10State_t * st, float x[LQR10_STATE_COUNT])
{
    x[0] = st->s;
    x[1] = st->ds;
    x[2] = st->phi_yaw;
    x[3] = st->dphi_yaw;
    x[4] = st->theta_l;
    x[5] = st->dtheta_l;
    x[6] = st->theta_r;
    x[7] = st->dtheta_r;
    x[8] = st->theta_b;
    x[9] = st->dtheta_b;
}

static void LocomotionController(void)
{
    // 计算LQR增益=============================================
#if USE_LQR10_CONTROLLER
    float k10[4][10];
    float x10[LQR10_STATE_COUNT];
    float u10[4];
    Lqr10State_t state;
#else
    float k[2][6];
    float x[6];
    float T_Tp[2];
#endif
    const float l0_avg =
        0.5f * (CHASSIS.fdb.leg[0].rod.L0 + CHASSIS.fdb.leg[1].rod.L0);
    const float theta_ref =
        (CHASSIS.mode == CHASSIS_POS_DEBUG)
            ? GetPosDebugThetaReference(l0_avg)
            : -X0_OFFSET;

    for (uint8_t i = 0; i < 2; i++) {
        CHASSIS.ref.leg_state[i].theta = theta_ref;
    }

    // DrawBack -> LQR 交接：先保持当前腿摆角，再以 5 rad/s 斜坡到平衡点。
    if (CHASSIS.mode == CHASSIS_POS_DEBUG && draw_back_theta_handoff_active) {
        const float handoff_dt = fp32_constrain(
            CHASSIS.duration * MS_TO_S, 0.0f, CHASSIS_DRAWBACK_MAX_DT_S);
        bool both_done = true;

        for (uint8_t i = 0; i < 2; i++) {
            draw_back_theta_handoff[i] = PosDebugVelocityStep(
                draw_back_theta_handoff[i],
                theta_ref,
                CHASSIS_DRAWBACK_THETA_HANDOFF_RATE,
                handoff_dt);
            CHASSIS.ref.leg_state[i].theta = draw_back_theta_handoff[i];

            if (fabsf(draw_back_theta_handoff[i] - theta_ref) > 1e-4f) {
                both_done = false;
            }
        }

        if (both_done) {
            draw_back_theta_handoff_active = false;
        }
    }

#if !USE_LQR10_CONTROLLER
    bool is_take_off = CHASSIS.fdb.leg[0].is_take_off || CHASSIS.fdb.leg[1].is_take_off;
#if LIFTED_UP
    is_take_off = true;
#endif
#endif /* !USE_LQR10_CONTROLLER */
    // if (CHASSIS.step == JUMP_STEP_RECOVERY) {
    //     is_take_off = true;
    // }
#if USE_LQR10_CONTROLLER
    //==================== 10 状态整车 LQR ====================
    //  X = [s, ds, phi_yaw, dphi_yaw, theta_l, dtheta_l,
    //       theta_r, dtheta_r, theta_b, dtheta_b]
    //  u = [T_w_l, T_w_r, T_b_l, T_b_r]
    //  状态的取法、符号约定和 yaw 的空接说明见 Lqr10StateUpdate()。
    {
        const float h_l = CHASSIS.fdb.leg[0].rod.L0;
        const float h_r = CHASSIS.fdb.leg[1].rod.L0;

        Lqr10StateUpdate(&state, &CHASSIS.fdb, &CHASSIS.ref);
        Lqr10StateToVector(&state, x10);

        GetK10(h_l, h_r, k10);
        GetUd10(h_l, h_r, u10);   // 前馈项，本车 x_c=0 时全 0

        for (uint8_t row = 0; row < 4; row++) {
            for (uint8_t col = 0; col < LQR10_STATE_COUNT; col++) {
                u10[row] += k10[row][col] * x10[col];
            }
        }

        CHASSIS.cmd.leg[0].wheel.T = fp32_constrain(
            POS_DEBUG_WHEEL_LQR_GAIN_SCALE * u10[0],
            -POS_DEBUG_MAX_WHEEL_TORQUE, POS_DEBUG_MAX_WHEEL_TORQUE);
        CHASSIS.cmd.leg[1].wheel.T = fp32_constrain(
            POS_DEBUG_WHEEL_LQR_GAIN_SCALE * u10[1],
            -POS_DEBUG_MAX_WHEEL_TORQUE, POS_DEBUG_MAX_WHEEL_TORQUE);

        CHASSIS.cmd.leg[0].rod.Tp = fp32_constrain(
            POS_DEBUG_LEFT_LEG_TP_DIRECTION * POS_DEBUG_LEG_ANGLE_GAIN_SCALE * u10[2],
            -POS_DEBUG_MAX_LEG_TP, POS_DEBUG_MAX_LEG_TP);
        CHASSIS.cmd.leg[1].rod.Tp = fp32_constrain(
            POS_DEBUG_RIGHT_LEG_TP_DIRECTION * POS_DEBUG_LEG_ANGLE_GAIN_SCALE * u10[3],
            -POS_DEBUG_MAX_LEG_TP, POS_DEBUG_MAX_LEG_TP);
    }
#else
    for (uint8_t i = 0; i < 2; i++) {
        const float tp_direction =
            (i == 0) ? POS_DEBUG_LEFT_LEG_TP_DIRECTION
                     : POS_DEBUG_RIGHT_LEG_TP_DIRECTION;
        // float l0_avg = 0.5f * (CHASSIS.fdb.leg[0].rod.L0 + CHASSIS.fdb.leg[1].rod.L0);

        // float theta_avg = 0.5f * (CHASSIS.fdb.leg_state[0].theta + CHASSIS.fdb.leg_state[1].theta);

        // float theta_dot_avg =0.5f * (CHASSIS.fdb.leg_state[0].theta_dot + CHASSIS.fdb.leg_state[1].theta_dot);

        GetK(CHASSIS.fdb.leg[i].rod.L0, k, is_take_off);
        //GetK(l0_avg, k, is_take_off);

        // clang-format off
        //x[0] = X0_OFFSET + (theta_avg     - CHASSIS.ref.leg_state[i].theta);
        //x[1] = X1_OFFSET + (theta_dot_avg - CHASSIS.ref.leg_state[i].theta_dot);
        //x[0] = X0_OFFSET + (CHASSIS.fdb.leg_state[i].theta     - CHASSIS.ref.leg_state[i].theta);
        //x[1] = X1_OFFSET + (CHASSIS.fdb.leg_state[i].theta_dot - CHASSIS.ref.leg_state[i].theta_dot);
        //x[2] = 0;
        //x[3] = 0;
        //x[2] = X2_OFFSET + (CHASSIS.fdb.leg_state[i].x         - CHASSIS.ref.leg_state[i].x);
        //x[3] = X3_OFFSET + (CHASSIS.fdb.leg_state[i].x_dot     - CHASSIS.ref.leg_state[i].x_dot);
        //x[4] = X4_OFFSET + (CHASSIS.fdb.leg_state[i].phi       - CHASSIS.ref.leg_state[i].phi);
        //x[5] = X5_OFFSET + (CHASSIS.fdb.leg_state[i].phi_dot   - CHASSIS.ref.leg_state[i].phi_dot);
        // x[0] = X0_OFFSET + theta_avg;
        // x[1] = theta_dot_avg;
        x[0] = CHASSIS.fdb.leg_state[i].theta - CHASSIS.ref.leg_state[i].theta;
        x[1] = X1_OFFSET + CHASSIS.fdb.leg_state[i].theta_dot;
        x[2] = X2_OFFSET +
            (CHASSIS.fdb.leg_state[i].x - CHASSIS.ref.leg_state[i].x);
        x[3] = X3_OFFSET +
            (CHASSIS.fdb.leg_state[i].x_dot - CHASSIS.ref.leg_state[i].x_dot);
        x[4] = X4_OFFSET + CHASSIS.fdb.leg_state[i].phi;
        x[5] = X5_OFFSET + CHASSIS.fdb.leg_state[i].phi_dot;
        // clang-format on
        CalcLQR(k, x, T_Tp);

        //CHASSIS.cmd.leg[i].wheel.T = T_Tp[0];
        CHASSIS.cmd.leg[i].rod.Tp = T_Tp[1]; 

        // 分解扭矩: 分别计算 θ、x、φ 三个状态对车轮扭矩的贡献
        CHASSIS.cmd.leg[i].wheel.T_theta = k[0][0] * x[0] + k[0][1] * x[1];
        CHASSIS.cmd.leg[i].wheel.T_x     = k[0][2] * x[2] + k[0][3] * x[3];
        CHASSIS.cmd.leg[i].wheel.T_phi   = k[0][4] * x[4] + k[0][5] * x[5];

        CHASSIS.cmd.leg[i].wheel.T = CHASSIS.cmd.leg[i].wheel.T_theta + CHASSIS.cmd.leg[i].wheel.T_x + CHASSIS.cmd.leg[i].wheel.T_phi;

                // T_Tp[0] 是 LQR 驱动轮输出
        CHASSIS.cmd.leg[i].wheel.T = fp32_constrain(
            POS_DEBUG_WHEEL_LQR_GAIN_SCALE * T_Tp[0],
            -POS_DEBUG_MAX_WHEEL_TORQUE,
            POS_DEBUG_MAX_WHEEL_TORQUE);

        // T_Tp[1] 使用完整六状态 LQR，经 VMC 控制关节电机。
        CHASSIS.cmd.leg[i].rod.Tp = fp32_constrain(tp_direction *POS_DEBUG_LEG_ANGLE_GAIN_SCALE *T_Tp[1],-POS_DEBUG_MAX_LEG_TP,POS_DEBUG_MAX_LEG_TP);
    }
#endif /* USE_LQR10_CONTROLLER */

}

/**
 * @brief POS_DEBUG Roll 外环：机体横滚角 -> 左右腿长目标总差
 *
 * 原始 Euler Roll 在水平姿态附近为 +/-pi，因此只在控制器内部减去安装零点并
 * wrap 到 [-pi,pi]；不能改写原始姿态量，否则会改变惯导坐标变换的含义。
 */
static void RollController(void)
{
#if POS_DEBUG_ROLL_ENABLE
    const bool is_take_off =
        CHASSIS.fdb.leg[0].is_take_off || CHASSIS.fdb.leg[1].is_take_off;
    const float dt = CHASSIS.duration * MS_TO_S;
    const float roll_feedback = PosDebugRollFeedback(
        CHASSIS.fdb.body.roll,
        POS_DEBUG_ROLL_ZERO_RAD,
        POS_DEBUG_ROLL_ANGLE_DIRECTION);
    const float roll_rate =
        POS_DEBUG_ROLL_RATE_DIRECTION * CHASSIS.fdb.body.roll_dot;

    if (CHASSIS.mode != CHASSIS_POS_DEBUG || is_take_off ||
        !isfinite(roll_feedback) || !isfinite(roll_rate) ||
        dt <= 0.0f || dt > POS_DEBUG_ROLL_CONTROL_DT_MAX_S) {
        PosDebugRollPidReset(&pos_debug_roll_pid);
        PID_clear(&CHASSIS.pid.roll_angle);
        return;
    }

    const float leg_length_diff = PosDebugRollPidStep(
        &pos_debug_roll_pid,
        roll_feedback,
        CHASSIS.ref.body.roll,
        roll_rate,
        dt,
        KP_CHASSIS_ROLL_ANGLE,
        KI_CHASSIS_ROLL_ANGLE,
        KD_CHASSIS_ROLL_ANGLE,
        MAX_IOUT_CHASSIS_ROLL_ANGLE,
        MAX_OUT_CHASSIS_ROLL_ANGLE);

    // 同步到原 PID 结构，供调试继续观察 set/fdb/P/I/D/out。
    CHASSIS.pid.roll_angle.set = CHASSIS.ref.body.roll;
    CHASSIS.pid.roll_angle.fdb = roll_feedback;
    CHASSIS.pid.roll_angle.error[2] = CHASSIS.pid.roll_angle.error[1];
    CHASSIS.pid.roll_angle.error[1] = CHASSIS.pid.roll_angle.error[0];
    CHASSIS.pid.roll_angle.error[0] = CHASSIS.ref.body.roll - roll_feedback;
    CHASSIS.pid.roll_angle.Pout = pos_debug_roll_pid.p_out;
    CHASSIS.pid.roll_angle.Iout = pos_debug_roll_pid.i_out;
    CHASSIS.pid.roll_angle.Dout = pos_debug_roll_pid.d_out;
    CHASSIS.pid.roll_angle.out = leg_length_diff;

    // leg_length_diff 是完整的 L-R 目标差；左右腿各分配一半。
    CoordinateLegLength(
        &CHASSIS.ref.rod_L0[0],
        &CHASSIS.ref.rod_L0[1],
        leg_length_diff,
        0.0f);
#else
    PosDebugRollPidReset(&pos_debug_roll_pid);
    PID_clear(&CHASSIS.pid.roll_angle);
#endif
}

// 按单侧实测腿长（m）拟合气弹簧沿伸腿方向提供的轴向力（N）。
static float GasSpringExtensionForce(float leg_length_m)
{
    return POS_DEBUG_GAS_SPRING_FORCE_N *
        (0.454465f + leg_length_m * (0.220712f + leg_length_m *
        (-0.0286685f + leg_length_m * 0.00269336f)));
}

/**
 * @brief 腿部力矩控制
 */
static void LegTorqueController(void)
{
    // 腿长控制
    float F_ff, F_compensate;

    // float roll_vel_limit_f =
    //     fp32_constrain(CHASSIS.fdb.body.roll_dot * ROLL_VEL_LIMIT_FACTOR, -0.2, 0.2);

    if (CHASSIS.mode == CHASSIS_POS_DEBUG) {
        // 关节进入 LQR 后，电机只需提供目标轴向力与气弹簧伸腿力的差值。
        for (uint8_t i = 0; i < 2; i++) {
            const float leg_length_m = CHASSIS.fdb.leg[i].rod.L0;
            F_ff = POS_DEBUG_GRAVITY_FF_RATIO *
                LegFeedForward(CHASSIS.fdb.leg_state[i].theta);
            F_compensate = POS_DEBUG_LEG_FORCE_DIRECTION * PID_calc(
                &CHASSIS.pid.pos_debug_leg_length_force[i], leg_length_m,
                CHASSIS.ref.rod_L0[i]);

            CHASSIS.cmd.leg[i].rod.F = fp32_constrain(
                F_ff + F_compensate - GasSpringExtensionForce(leg_length_m),
                -MAX_OUT_POS_DEBUG_LEG_LENGTH_FORCE,
                MAX_OUT_POS_DEBUG_LEG_LENGTH_FORCE);
        }

        CalcVmc(
            CHASSIS.cmd.leg[0].rod.F, CHASSIS.cmd.leg[0].rod.Tp,
            CHASSIS.fdb.leg[0].J, CHASSIS.cmd.leg[0].joint.T);
        CalcVmc(
            CHASSIS.cmd.leg[1].rod.F, CHASSIS.cmd.leg[1].rod.Tp,
            CHASSIS.fdb.leg[1].J, CHASSIS.cmd.leg[1].joint.T);
        return;
    }

    for (uint8_t i = 0; i < 2; i++) {
        if (CHASSIS.step == JUMP_STEP_JUMP) {
            // 直接给一个超大力F起飞
            CHASSIS.cmd.leg[i].rod.F = 40;
        } else {
            // 计算前馈力
            F_ff = LegFeedForward(CHASSIS.fdb.leg_state[i].theta) * FF_RATIO;
            // PID补偿
            F_compensate = PID_calc(
                &CHASSIS.pid.leg_length_length[i], CHASSIS.fdb.leg[i].rod.L0,
                CHASSIS.ref.rod_L0[i]);
            // 计算总力
            CHASSIS.cmd.leg[i].rod.F = F_ff + F_compensate;
        }
        // CHASSIS.cmd.leg[i].rod.F = F_ff + F_compensate - F_ff;
    }

    //CHASSIS.cmd.leg[0].rod.F -= roll_vel_limit_f;
    //CHASSIS.cmd.leg[1].rod.F += roll_vel_limit_f;//roll补偿

    // 转换为关节力矩
    CalcVmc(
        CHASSIS.cmd.leg[0].rod.F, CHASSIS.cmd.leg[0].rod.Tp, CHASSIS.fdb.leg[0].J,
        CHASSIS.cmd.leg[0].joint.T);
    CalcVmc(
        CHASSIS.cmd.leg[1].rod.F, CHASSIS.cmd.leg[1].rod.Tp, CHASSIS.fdb.leg[1].J,
        CHASSIS.cmd.leg[1].joint.T);
}

/**
 * @brief        前馈控制
 * @param[in]    theta 当前腿与竖直方向夹角
 * @return       前馈量
 */
static float LegFeedForward(float theta) { return BODY_MASS * GRAVITY * cosf(theta) / 2; }

/**
 * @brief         矩阵相乘，计算LQR输出
 * @param[in]     k   LQR反馈矩阵K
 * @param[in]     x   状态变量向量
 * @param[out]    T_Tp 反馈数据T和Tp
 * @return        none
 */
static void CalcLQR(float k[2][6], float x[6], float T_Tp[2])
{
    T_Tp[0] = k[0][0] * x[0] + k[0][1] * x[1] + k[0][2] * x[2] + k[0][3] * x[3] + k[0][4] * x[4] +
              k[0][5] * x[5];
    T_Tp[1] = k[1][0] * x[0] + k[1][1] * x[1] + k[1][2] * x[2] + k[1][3] * x[3] + k[1][4] * x[4] +
              k[1][5] * x[5];
}
/**
 * @brief 左右腿摆角差 PD 抑制
 *
 * theta_diff > 0 时，期望左腿 theta 减小、右腿 theta 增大。
 * 补偿先按统一的 LQR 广义力矩坐标计算，再分别经过左右腿 Tp 极性。
 */
static void LegSplitController(void)
{
#if POS_DEBUG_LEG_SPLIT_ENABLE
    const float theta_diff =
        CHASSIS.fdb.leg_state[0].theta -
        CHASSIS.fdb.leg_state[1].theta;

    const float theta_dot_diff =
        CHASSIS.fdb.leg_state[0].theta_dot -
        CHASSIS.fdb.leg_state[1].theta_dot;

    float split_tp =
        KP_POS_DEBUG_LEG_SPLIT * theta_diff +
        KD_POS_DEBUG_LEG_SPLIT * theta_dot_diff;

    split_tp = fp32_constrain(
        split_tp,
        -MAX_OUT_POS_DEBUG_LEG_SPLIT,
        MAX_OUT_POS_DEBUG_LEG_SPLIT);

    split_tp *= POS_DEBUG_LEG_SPLIT_DIRECTION;

    /*
     * 统一广义力矩坐标下：
     * 左腿补偿 = -split_tp
     * 右腿补偿 = +split_tp
     *
     * 当前 rod.Tp 已经包含每条腿各自的 Tp 执行极性，
     * 所以差动补偿也必须分别乘对应的方向参数。
     */
    CHASSIS.cmd.leg[0].rod.Tp -=
        POS_DEBUG_LEFT_LEG_TP_DIRECTION * split_tp;

    CHASSIS.cmd.leg[1].rod.Tp +=
        POS_DEBUG_RIGHT_LEG_TP_DIRECTION * split_tp;

    // 叠加差动补偿后再次做总 Tp 限幅。
    CHASSIS.cmd.leg[0].rod.Tp = fp32_constrain(
        CHASSIS.cmd.leg[0].rod.Tp,
        -POS_DEBUG_MAX_LEG_TP,
        POS_DEBUG_MAX_LEG_TP);

    CHASSIS.cmd.leg[1].rod.Tp = fp32_constrain(
        CHASSIS.cmd.leg[1].rod.Tp,
        -POS_DEBUG_MAX_LEG_TP,
        POS_DEBUG_MAX_LEG_TP);
#endif
}

/**
 * @brief POS_DEBUG Yaw 双环控制
 *
 * 外环：yaw 角度误差 -> 目标 yaw 角速度
 * 内环：yaw 角速度误差 -> 左右轮差动力矩
 * 模式开关上档（POS_DEBUG_YAW_SPIN_ENABLE）：旁路角度外环，直接以
 * POS_DEBUG_YAW_SPIN_RATE 作为内环目标角速度，实现恒定角速度自转。
 */
static void YawController(void)
{
#if POS_DEBUG_YAW_ENABLE
    float yaw_dot_ref;

#if POS_DEBUG_YAW_ANGLE_LOOP_ENABLE
    // 必须先把角度误差约束到 [-PI, PI]，避免跨越 ±PI 时绕远路。
    const float yaw_error = rad_format(
        CHASSIS.ref.body.yaw -
        CHASSIS.fdb.body.yaw);

    /*
     * 本工程 PID_calc(pid, fdb, set)，内部误差为 set - fdb。
     * 这里已经提前算出了环形角度误差，所以使用 fdb=0、set=yaw_error。
     */
    yaw_dot_ref = PID_calc(
        &CHASSIS.pid.yaw_angle,
        0.0f,
        yaw_error);
    // 目标角度本身在移动：叠加其角速度，避免靠持续角度落后来产生转速。
    // 这是速度参考前馈，不是直接给车轮加力矩；松杆后仅保留角度纠偏。
    yaw_dot_ref += POS_DEBUG_YAW_RATE_FF * CHASSIS.ref.speed_vector.wz;
#else
    // 调内环阶段：遥控器直接给目标 yaw 角速度。
    yaw_dot_ref = CHASSIS.ref.speed_vector.wz;
#endif

    yaw_dot_ref = fp32_constrain(
        yaw_dot_ref,
        -MAX_OUT_CHASSIS_YAW_ANGLE,
        MAX_OUT_CHASSIS_YAW_ANGLE);

#if POS_DEBUG_YAW_SPIN_ENABLE
    /*
     * 模式开关上档：恒定角速度自转，不再跟随云台。
     * 自转目标一般高于角度外环的输出限幅，因此在限幅之后直接覆盖内环目标；
     * 自转与跟随切换时 yaw 环已在 ChassisReference 中清零，不会残留积分。
     */
    if (PosDebugYawSpinActive()) {
        yaw_dot_ref = POS_DEBUG_YAW_SPIN_RATE;
    }
#endif

    // 角速度内环输出为单侧车轮差动力矩。
    float yaw_torque = PID_calc(
        &CHASSIS.pid.yaw_velocity,
        CHASSIS.fdb.body.yaw_dot,
        yaw_dot_ref);

    yaw_torque *= POS_DEBUG_YAW_TORQUE_DIRECTION;

    /*
     * wheel.T 是轮电机极性转换前的统一逻辑力矩：
     * 同号力矩控制前后运动，异号力矩控制 Yaw。
     */
    CHASSIS.cmd.leg[0].wheel.T += yaw_torque;
    CHASSIS.cmd.leg[1].wheel.T -= yaw_torque;

    // LQR 与 Yaw 叠加后，对最终逻辑轮力矩再次限幅。
    CHASSIS.cmd.leg[0].wheel.T = fp32_constrain(
        CHASSIS.cmd.leg[0].wheel.T,
        -POS_DEBUG_MAX_WHEEL_TORQUE,
        POS_DEBUG_MAX_WHEEL_TORQUE);

    CHASSIS.cmd.leg[1].wheel.T = fp32_constrain(
        CHASSIS.cmd.leg[1].wheel.T,
        -POS_DEBUG_MAX_WHEEL_TORQUE,
        POS_DEBUG_MAX_WHEEL_TORQUE);
#endif
}


//* 各个模式下的控制

static void ConsoleZeroForce(void)
{
    CHASSIS.joint_motor[0].set.tor = 0;
    CHASSIS.joint_motor[1].set.tor = 0;
    CHASSIS.joint_motor[2].set.tor = 0;
    CHASSIS.joint_motor[3].set.tor = 0;

    CHASSIS.joint_motor[0].set.vel = 0;
    CHASSIS.joint_motor[1].set.vel = 0;
    CHASSIS.joint_motor[2].set.vel = 0;
    CHASSIS.joint_motor[3].set.vel = 0;

    CHASSIS.wheel_motor[0].set.vel = 0;
    CHASSIS.wheel_motor[1].set.vel = 0;

    CHASSIS.wheel_motor[0].set.value =
        PID_calc(&CHASSIS.pid.wheel_stop[0], CHASSIS.wheel_motor[0].fdb.vel, 0);
    CHASSIS.wheel_motor[1].set.value =
        PID_calc(&CHASSIS.pid.wheel_stop[1], CHASSIS.wheel_motor[1].fdb.vel, 0);
}

static void ConsoleCalibrate(void)
{
    CHASSIS.joint_motor[0].set.vel = -CALIBRATE_VELOCITY;
    CHASSIS.joint_motor[1].set.vel = CALIBRATE_VELOCITY;
    CHASSIS.joint_motor[2].set.vel = CALIBRATE_VELOCITY;
    CHASSIS.joint_motor[3].set.vel = -CALIBRATE_VELOCITY;

    CHASSIS.wheel_motor[0].set.tor = 0;
    CHASSIS.wheel_motor[1].set.tor = 0;
}

static void ConsoleNormal(void)
{
    LocomotionController();
    LegTorqueController();

    // 给关节电机赋值
    CHASSIS.joint_motor[0].set.tor = CHASSIS.cmd.leg[0].joint.T[0] * (J0_DIRECTION);
    CHASSIS.joint_motor[1].set.tor = -CHASSIS.cmd.leg[0].joint.T[1] * (J1_DIRECTION);
    CHASSIS.joint_motor[2].set.tor = CHASSIS.cmd.leg[1].joint.T[0] * (J2_DIRECTION);
    CHASSIS.joint_motor[3].set.tor = -CHASSIS.cmd.leg[1].joint.T[1] * (J3_DIRECTION);

    for (uint8_t i = 0; i < 4; i++) {
        if (CHASSIS.step == JUMP_STEP_JUMP) {
            CHASSIS.joint_motor[i].set.tor = fp32_constrain(
                CHASSIS.joint_motor[i].set.tor, MIN_JOINT_TORQUE_JUMP, MAX_JOINT_TORQUE_JUMP);
        } else {
            CHASSIS.joint_motor[i].set.tor =
                fp32_constrain(CHASSIS.joint_motor[i].set.tor, MIN_JOINT_TORQUE, MAX_JOINT_TORQUE);
        }
    }

    // 给驱动轮电机赋值
    // QUESTION: 排查电机发送的力矩要反向的问题，这种情况下控制正常
    //不知道为什么要反向，待后续研究
    CHASSIS.wheel_motor[0].set.tor = -(CHASSIS.cmd.leg[0].wheel.T * (W0_DIRECTION));
    CHASSIS.wheel_motor[1].set.tor = -(CHASSIS.cmd.leg[1].wheel.T * (W1_DIRECTION));
    CHASSIS.wheel_motor[0].set.value = WheelTorqueTo3508Cmd(CHASSIS.wheel_motor[0].set.tor);
    CHASSIS.wheel_motor[1].set.value = WheelTorqueTo3508Cmd(CHASSIS.wheel_motor[1].set.tor);
}

static void ConsoleDebug(void)
{
    LocomotionController();
    LegTorqueController();

    // 给关节电机赋值
    CHASSIS.joint_motor[0].set.tor = CHASSIS.cmd.leg[0].joint.T[0] * (J0_DIRECTION);
    CHASSIS.joint_motor[1].set.tor = CHASSIS.cmd.leg[0].joint.T[1] * (J1_DIRECTION);
    CHASSIS.joint_motor[2].set.tor = CHASSIS.cmd.leg[1].joint.T[0] * (J2_DIRECTION);
    CHASSIS.joint_motor[3].set.tor = CHASSIS.cmd.leg[1].joint.T[1] * (J3_DIRECTION);

    for (uint8_t i = 0; i < 4; i++) {
        CHASSIS.joint_motor[i].set.tor =
            fp32_constrain(CHASSIS.joint_motor[i].set.tor, MIN_JOINT_TORQUE, MAX_JOINT_TORQUE);
    }
}

static void SetLqrWheelOutput(void)
{
    // LQR 坐标系力矩转换到两个驱动轮的实际电机方向。
    CHASSIS.wheel_motor[0].set.tor =
        POS_DEBUG_WHEEL_TORQUE_DIRECTION * CHASSIS.cmd.leg[0].wheel.T * W0_DIRECTION;
    CHASSIS.wheel_motor[1].set.tor =
        POS_DEBUG_WHEEL_TORQUE_DIRECTION * CHASSIS.cmd.leg[1].wheel.T * W1_DIRECTION;

    CHASSIS.wheel_motor[0].set.value =
        WheelTorqueTo3508Cmd(CHASSIS.wheel_motor[0].set.tor);
    CHASSIS.wheel_motor[1].set.value =
        WheelTorqueTo3508Cmd(CHASSIS.wheel_motor[1].set.tor);
}

static void SetDrawBackWheelOutput(void)
{
#if CHASSIS_DRAWBACK_WHEEL_MODE == 0
    // PDF DrawBack：Recovery 阶段轮力矩为零。
    for (uint8_t i = 0; i < 2; i++) {
        CHASSIS.wheel_motor[i].set.tor = 0.0f;
        CHASSIS.wheel_motor[i].set.value = 0.0f;
    }
#elif CHASSIS_DRAWBACK_WHEEL_MODE == 1
    // 地面摩擦较大时可用轮速阻尼，避免收腿时整车滑移。
    for (uint8_t i = 0; i < 2; i++) {
        CHASSIS.wheel_motor[i].set.tor = 0.0f;
        CHASSIS.wheel_motor[i].set.value = WheelValueTo3508Cmd(PID_calc(
            &CHASSIS.pid.wheel_stop[i],
            CHASSIS.wheel_motor[i].fdb.vel,
            0.0f));
    }
#else
    SetLqrWheelOutput();
#endif
}

static void ConsolePosDebug(void)
{
    const bool draw_back_active =
        CHASSIS.draw_back.state == CHASSIS_DRAWBACK_RETRACT ||
        CHASSIS.draw_back.state == CHASSIS_DRAWBACK_SETTLE;

    if (draw_back_active) {
        ApplyDrawBackLegCommand(&draw_back_output);
    } else {
        LocomotionController();
        RollController();
        LegSplitController();
        YawController();
        LegTorqueController();
    }

    // 关节极性沿用已经工作的正常模式 VMC 力矩映射。
    CHASSIS.joint_motor[0].set.tor = CHASSIS.cmd.leg[0].joint.T[0] * J0_DIRECTION;
    CHASSIS.joint_motor[1].set.tor = CHASSIS.cmd.leg[0].joint.T[1] * J1_DIRECTION;
    CHASSIS.joint_motor[2].set.tor = CHASSIS.cmd.leg[1].joint.T[0] * J2_DIRECTION;
    CHASSIS.joint_motor[3].set.tor = CHASSIS.cmd.leg[1].joint.T[1] * J3_DIRECTION;

    const float joint_limit = draw_back_active
        ? CHASSIS_DRAWBACK_MAX_JOINT_TORQUE_NM
        : POS_DEBUG_MAX_JOINT_TORQUE;

    for (uint8_t i = 0; i < 4; i++) {
        CHASSIS.joint_motor[i].set.tor = fp32_constrain(
            CHASSIS.joint_motor[i].set.tor, -joint_limit, joint_limit);
    }

    if (draw_back_active) {
        SetDrawBackWheelOutput();
    } else {
        SetLqrWheelOutput();
    }
}

static void ConsoleStandUp(void)
{
    // ===腿部位置控制===

    double joint_pos_l[2] = {NAN, NAN}, joint_pos_r[2] = {NAN, NAN};
    // LegController(joint_pos_l, joint_pos_r);

    // 当解算出的角度正常时，设置目标角度
    if (!(isnan(joint_pos_l[0]) || isnan(joint_pos_l[1]) || isnan(joint_pos_r[0]) ||
          isnan(joint_pos_r[1]))) {
        CHASSIS.joint_motor[0].set.pos =
            theta_transform(joint_pos_l[1], -J0_ANGLE_OFFSET, J0_DIRECTION, 1);
        CHASSIS.joint_motor[1].set.pos =
            theta_transform(joint_pos_l[0], -J1_ANGLE_OFFSET, J1_DIRECTION, 1);
        CHASSIS.joint_motor[2].set.pos =
            theta_transform(joint_pos_r[1], -J2_ANGLE_OFFSET, J2_DIRECTION, 1);
        CHASSIS.joint_motor[3].set.pos =
            theta_transform(joint_pos_r[0], -J3_ANGLE_OFFSET, J3_DIRECTION, 1);
    }
    // 检测设定角度是否超过电机角度限制
    CHASSIS.joint_motor[0].set.pos =
        fp32_constrain(CHASSIS.joint_motor[0].set.pos, MIN_J0_ANGLE, MAX_J0_ANGLE);
    CHASSIS.joint_motor[1].set.pos =
        fp32_constrain(CHASSIS.joint_motor[1].set.pos, MIN_J1_ANGLE, MAX_J1_ANGLE);
    CHASSIS.joint_motor[2].set.pos =
        fp32_constrain(CHASSIS.joint_motor[2].set.pos, MIN_J2_ANGLE, MAX_J2_ANGLE);
    CHASSIS.joint_motor[3].set.pos =
        fp32_constrain(CHASSIS.joint_motor[3].set.pos, MIN_J3_ANGLE, MAX_J3_ANGLE);

    // ===驱动轮pid控制===
    float feedforward = -220;
    PID_calc(&CHASSIS.pid.stand_up, CHASSIS.fdb.body.phi, 0);
    CHASSIS.wheel_motor[0].set.value = (feedforward + CHASSIS.pid.stand_up.out) * W0_DIRECTION;
    CHASSIS.wheel_motor[1].set.value = (feedforward + CHASSIS.pid.stand_up.out) * W1_DIRECTION;
}

/******************************************************************/
/* Cmd                                                            */
/*----------------------------------------------------------------*/
/* main function:      ChassisSendCmd                             */
/* auxiliary function: SendJointMotorCmd                          */
/*                     SendWheelMotorCmd                          */
/******************************************************************/

#define DM_DELAY 250

static void SendJointMotorCmd(void);
static void SendWheelMotorCmd(void);

/**
 * @brief          发送控制量
 * @param[in]      none
 * @retval         none
 */
void ChassisSendCmd(void)
{

    SendWheelMotorCmd();
    SendJointMotorCmd();
}

/**
 * @brief 发送关节电机控制指令
 * @param[in] chassis
 */
static void SendJointMotorCmd(void)
{
    uint8_t cnt = 0;
    // static uint8_t j_motor_state[4] = {0};  // 0=等待存零, 1=存零完成等待使能, 2=已使能正常控制
    if (CHASSIS.mode == CHASSIS_OFF) {
        DmMitStop(&CHASSIS.joint_motor[0]);
        DmMitStop(&CHASSIS.joint_motor[1]);
        delay_us(DM_DELAY);
        
        DmMitStop(&CHASSIS.joint_motor[2]);
        DmMitStop(&CHASSIS.joint_motor[3]);
    } else {
        // bool flag = false;


        for (uint8_t i = 0; i < 4; i++) {
            if (cnt % 2 == 0) {
                delay_us(DM_DELAY);
            }
            if (CHASSIS.joint_motor[i].fdb.state == DM_STATE_DISABLE) {
                DmEnable(&CHASSIS.joint_motor[i]);
                // flag = true;
                cnt++;
            }
        }

        delay_us(DM_DELAY);

        switch (CHASSIS.mode) {
            case CHASSIS_FOLLOW_GIMBAL_YAW:
            case CHASSIS_DEBUG:
            case CHASSIS_CUSTOM:
            case CHASSIS_FREE: {
                 DmMitCtrlTorque(&CHASSIS.joint_motor[0]);
                 DmMitCtrlTorque(&CHASSIS.joint_motor[1]);
                 delay_us(DM_DELAY);
                 DmMitCtrlTorque(&CHASSIS.joint_motor[2]);
                 DmMitCtrlTorque(&CHASSIS.joint_motor[3]);
            } break;
            case CHASSIS_STAND_UP: {
                // DmMitCtrlPosition(&CHASSIS.joint_motor[0], NORMAL_POS_KP, NORMAL_POS_KD);
                // DmMitCtrlPosition(&CHASSIS.joint_motor[1], NORMAL_POS_KP, NORMAL_POS_KD);
                // delay_us(DM_DELAY);
                // DmMitCtrlPosition(&CHASSIS.joint_motor[2], NORMAL_POS_KP, NORMAL_POS_KD);
                // DmMitCtrlPosition(&CHASSIS.joint_motor[3], NORMAL_POS_KP, NORMAL_POS_KD);
            } break;
            case CHASSIS_CALIBRATE: {
                // DmMitCtrlVelocity(&CHASSIS.joint_motor[0], CALIBRATE_VEL_KP);
                // DmMitCtrlVelocity(&CHASSIS.joint_motor[1], CALIBRATE_VEL_KP);
                // delay_us(DM_DELAY);
                // DmMitCtrlVelocity(&CHASSIS.joint_motor[2], CALIBRATE_VEL_KP);
                // DmMitCtrlVelocity(&CHASSIS.joint_motor[3], CALIBRATE_VEL_KP);

                if (CALIBRATE.reached[0] && CALIBRATE.reached[1] && CALIBRATE.reached[2] &&
                    CALIBRATE.reached[3]) {
                    // delay_us(DM_DELAY);
                    // DmSavePosZero(&CHASSIS.joint_motor[0]);
                    // DmSavePosZero(&CHASSIS.joint_motor[1]);
                    // delay_us(DM_DELAY);
                    // DmSavePosZero(&CHASSIS.joint_motor[2]);
                    // DmSavePosZero(&CHASSIS.joint_motor[3]);
                }
            } break;
            case CHASSIS_ZERO_CALIBRATE: {
                if (ZERO_CALIBRATE.state == ZERO_CALIBRATE_STOP_MOTOR) {
                    for (uint8_t i = 0; i < 4; i++) {
                        DmMitStop(&CHASSIS.joint_motor[i]);
                        if (i < 3) delay_us(DM_DELAY);
                    }
                    ZERO_CALIBRATE.state = ZERO_CALIBRATE_WRITE_ZERO;
                } else if (ZERO_CALIBRATE.state == ZERO_CALIBRATE_WRITE_ZERO) {
                    for (uint8_t i = 0; i < 4; i++) {
                        DmSavePosZero(&CHASSIS.joint_motor[i]);
                        if (i < 3) delay_us(DM_DELAY);
                    }
                    ZERO_CALIBRATE.verify_start_time = HAL_GetTick();
                    ZERO_CALIBRATE.state = ZERO_CALIBRATE_VERIFY;
                } else {
                    // 等待位置反馈期间保持零速度阻尼，并持续获取电机反馈。
                    DmMitCtrlVelocity(&CHASSIS.joint_motor[0], ZERO_FORCE_VEL_KP);
                    DmMitCtrlVelocity(&CHASSIS.joint_motor[1], ZERO_FORCE_VEL_KP);
                    delay_us(DM_DELAY);
                    DmMitCtrlVelocity(&CHASSIS.joint_motor[2], ZERO_FORCE_VEL_KP);
                    DmMitCtrlVelocity(&CHASSIS.joint_motor[3], ZERO_FORCE_VEL_KP);
                }
            } break;
            case CHASSIS_POS_DEBUG: {
                DmMitCtrlTorque(&CHASSIS.joint_motor[0]);
                DmMitCtrlTorque(&CHASSIS.joint_motor[1]);
                delay_us(DM_DELAY);
                DmMitCtrlTorque(&CHASSIS.joint_motor[2]);
                DmMitCtrlTorque(&CHASSIS.joint_motor[3]);
            } break;
            case CHASSIS_SAFE:
            default: {
                DmMitCtrlVelocity(&CHASSIS.joint_motor[0], ZERO_FORCE_VEL_KP);
                DmMitCtrlVelocity(&CHASSIS.joint_motor[1], ZERO_FORCE_VEL_KP);
                delay_us(DM_DELAY);
                DmMitCtrlVelocity(&CHASSIS.joint_motor[2], ZERO_FORCE_VEL_KP);
                DmMitCtrlVelocity(&CHASSIS.joint_motor[3], ZERO_FORCE_VEL_KP);
            }
        }
    }
}

/**
 * @brief 发送驱动轮电机控制指令
 * @param chassis
 */
static void SendWheelMotorCmd(void)
{
    int16_t cmd_l = 0;
    int16_t cmd_r = 0;
    switch (CHASSIS.mode) {
        case CHASSIS_FOLLOW_GIMBAL_YAW:
        case CHASSIS_CUSTOM:
        case CHASSIS_FREE: {
            // cmd_l = - WheelValueTo3508Cmd(CHASSIS.wheel_motor[0].set.value);
            // cmd_r = - WheelValueTo3508Cmd(CHASSIS.wheel_motor[1].set.value);

            cmd_l = 0;
            cmd_r = 0;
        } break;
        case CHASSIS_POS_DEBUG: {
            // 起立准备和关节接管阶段均发送当前 LQR 驱动轮输出。
            cmd_l = WheelValueTo3508Cmd(CHASSIS.wheel_motor[0].set.value);
            cmd_r = WheelValueTo3508Cmd(CHASSIS.wheel_motor[1].set.value);
        } break;
        case CHASSIS_STAND_UP: {
            cmd_l = 0;
            cmd_r = 0;
        } break;
        case CHASSIS_CALIBRATE:
        case CHASSIS_ZERO_CALIBRATE:
        case CHASSIS_OFF: {
            cmd_l = 0;
            cmd_r = 0;
        } break;
        case CHASSIS_SAFE:
        default: {
            // 安全模式统一按直接控制量发，通常这里是刹停/零力相关输出
            cmd_l = 0;
            cmd_r = 0;
        } break;
    }
    CanCmdDjiMotor(WHEEL_CAN, WHEEL_DJI_STDID, cmd_l, cmd_r, 0, 0);
}

/******************************************************************/
/* Public                                                         */
/*----------------------------------------------------------------*/
/* main function:      None                                       */
/* auxiliary function: SetCali                                    */
/*                     CmdCali                                    */
/*                     ChassisSetCaliData                         */
/*                     ChassisCmdCali                             */
/*                     ChassisGetStatus                           */
/*                     ChassisGetDuration                         */
/*                     ChassisGetSpeedVx                          */
/*                     ChassisGetSpeedVy                          */
/*                     ChassisGetSpeedWz                          */
/******************************************************************/

void SetCali(const fp32 motor_middle[4]) {}

bool_t CmdCali(fp32 motor_middle[4])
{
    // if (CALIBRATE.calibrated) {  // 校准完成
    //     CHASSIS.mode = CHASSIS_SAFE;
    //     CALIBRATE.calibrated = false;
    //     return true;
    // }

    // if (CHASSIS.mode != CHASSIS_CALIBRATE) {
    //     CALIBRATE.toggle = true;
    // }

    // return false;

    return true;
}

static int16_t WheelTorqueTo3508Cmd(float wheel_torque)
{
    float cmd = wheel_torque * WHEEL_TORQUE_TO_3508_CMD;
    cmd = fp32_constrain(cmd, -WHEEL_3508_CMD_MAX, WHEEL_3508_CMD_MAX);
    return (int16_t)cmd;
}

static int16_t WheelValueTo3508Cmd(float value)
{
    value = fp32_constrain(value, -WHEEL_3508_CMD_MAX, WHEEL_3508_CMD_MAX);
    return (int16_t)value;
}

void ChassisSetCaliData(const fp32 motor_middle[4]) { SetCali(motor_middle); }

bool_t ChassisCmdCali(fp32 motor_middle[4]) { return CmdCali(motor_middle); }

inline uint8_t ChassisGetStatus(void) { return 0; }
inline uint32_t ChassisGetDuration(void) { return CHASSIS.duration; }
inline float ChassisGetSpeedVx(void) { return CHASSIS.fdb.speed_vector.vx; }
inline float ChassisGetSpeedVy(void) { return CHASSIS.fdb.speed_vector.vy; }
inline float ChassisGetSpeedWz(void) { return CHASSIS.fdb.speed_vector.wz; }
#endif /* CHASSIS_BALANCE */
/*------------------------------ End of File ------------------------------*/
