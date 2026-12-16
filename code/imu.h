// 珠走玉盘 · IMU 模块接口

#ifndef _imu_h
#define _imu_h

#include "zf_common_headfile.h"

// 一帧的 IMU 增量结果
typedef struct
{
    int16  delta_roll;    // Δρ，单位 0.01°
    int16  delta_pitch;   // Δθ，单位 0.01°
    int16  delta_yaw;     // Δψ，单位 0.01°
    uint16 acc_norm;      // ‖f‖，单位 1 mg
} imu_delta_t;

// 初始化 IMU，返回 0 成功、非 0 失败
uint8 imu_init(void);

// 取走“上一帧曝光时刻到本帧曝光时刻”的积分增量并清零
void imu_get_delta(imu_delta_t *delta);

#endif
