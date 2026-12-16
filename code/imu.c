// 珠走玉盘 · IMU 模块实现

#include "imu.h"

// 初始化 IMU
uint8 imu_init(void)
{
    // TODO：初始化 LSM6DSV16XTR / LSM6DSRTR 的 SPI/I2C
    // TODO：配置 1kHz 采样、量程、FSYNC 对齐相机帧
    // TODO：注册 INT 中断，在 isr.c 里累积原始陀螺数据

    return 0;   // 占位，实际按初始化结果返回
}

// 取走帧间积分增量
void imu_get_delta(imu_delta_t *delta)
{
    // TODO：把曝光区间内累积的陀螺积分换算成 0.01°
    // TODO：加速度三轴取模，换算成 1 mg
    // TODO：取走后清零累积量

    // 下面是占位值，防止变量未初始化
    delta->delta_roll = 0;
    delta->delta_pitch = 0;
    delta->delta_yaw = 0;
    delta->acc_norm = 0;
}
