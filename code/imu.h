// 珠走玉盘 · IMU 模块接口

#ifndef _imu_h
#define _imu_h

#include "zf_common_headfile.h"
#include "app.h"

// 一帧的 IMU 增量结果
typedef struct
{
    int16  delta_roll;    // Δρ，单位 0.01°
    int16  delta_pitch;   // Δθ，单位 0.01°
    int16  delta_yaw;     // Δψ，单位 0.01°
    uint16 acc_norm;      // ‖f‖，单位 1 mg
} imu_delta_t;

// 初始化 IMU（1000Hz HAODR + 静止零偏校准 + Smart FIFO），返回 0 成功、非 0 失败
uint8 imu_init(void);

// 读取 FIFO 积分得到帧间增量并计算加速度模值 ‖f‖
// 返回 0 正常；返回非 0 表示 IMU 离线或单帧增量超过 ±5° 已截断（对应状态位 bit1）
uint8 imu_get_delta(imu_delta_t *delta);

#endif
