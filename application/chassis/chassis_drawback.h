#ifndef CHASSIS_DRAWBACK_H
#define CHASSIS_DRAWBACK_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 收腿起立（PDF: DrawBack）
 *
 * 坐标约定：
 *   leg_length_m        五连杆虚拟腿长度，沿杆方向
 *   leg_angle_rad       rod.Theta，0 表示虚拟腿竖直
 *   leg_force_n         沿杆方向，正 = 伸腿
 *   hip_torque_nm       虚拟髋关节力矩，已乘左右腿方向
 *   body_roll_error_rad 已减安装零点并 wrap 到 [-pi, pi]
 *
 * 本模块不访问 HAL、电机、IMU，只做纯计算。
 * 调用者负责把输出映射到 VMC、电机方向和 CAN 指令。
 */

typedef enum {
    CHASSIS_DRAWBACK_IDLE = 0,
    CHASSIS_DRAWBACK_RETRACT,
    CHASSIS_DRAWBACK_SETTLE,
    CHASSIS_DRAWBACK_DONE,
    CHASSIS_DRAWBACK_FAULT,
} ChassisDrawBackState_e;

typedef struct {
    float leg_length_m[2];
    float leg_length_rate_mps[2];
    float leg_angle_rad[2];
    float leg_angle_rate_radps[2];

    float body_pitch_rad;
    float body_roll_error_rad;
} ChassisDrawBackInput_t;

typedef struct {
    float leg_force_n[2];
    float hip_torque_nm[2];
} ChassisDrawBackOutput_t;

typedef struct {
    float target_length_m;
    float length_rate_mps;
    float angle_rate_radps;

    float length_tolerance_m;
    float length_difference_tolerance_m;
    float angle_tolerance_rad;
    float pitch_tolerance_rad;
    float roll_tolerance_rad;

    uint32_t settle_hold_ms;
    uint32_t timeout_ms;
    float max_dt_s;

    float min_length_m;
    float max_length_m;

    float length_kp_n_per_m;
    float length_kd_n_per_mps;
    float max_leg_force_n;

    float angle_kp_nm_per_rad;
    float angle_kd_nm_per_radps;
    float max_hip_torque_nm;
    float hip_torque_direction[2];
} ChassisDrawBackConfig_t;

typedef struct {
    ChassisDrawBackState_e state;

    uint32_t start_time_ms;
    uint32_t settle_start_time_ms;

    float length_reference_m[2];
    float length_rate_reference_mps[2];
    float angle_reference_rad[2];
    float angle_rate_reference_radps[2];
} ChassisDrawBack_t;

const ChassisDrawBackConfig_t *ChassisDrawBack_Config(void);

void ChassisDrawBack_Reset(ChassisDrawBack_t *self);

void ChassisDrawBack_Start(
    ChassisDrawBack_t *self,
    const ChassisDrawBackInput_t *input,
    uint32_t now_ms);

ChassisDrawBackState_e ChassisDrawBack_Update(
    ChassisDrawBack_t *self,
    const ChassisDrawBackInput_t *input,
    uint32_t now_ms,
    float dt_s,
    ChassisDrawBackOutput_t *output);

#endif
