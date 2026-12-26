// 珠走玉盘 · IMU 模块实现（逐飞 IMU660RC / ST LSM6DSV16X）
// 功能：1000Hz HAODR 配置、上电静止零偏校准、Smart FIFO 批量读陀螺积分、计算加速度模值 ‖f‖

#include "imu.h"
#include <math.h>

// LSM6DSV16X 补充寄存器地址（逐飞头文件未定义的部分）
#define IMU_REG_FIFO_CTRL3      (0x09)   // FIFO 批量写入速率配置（高4位陀螺，低4位加速度）
#define IMU_REG_FIFO_CTRL4      (0x0A)   // FIFO 工作模式配置
#define IMU_REG_FIFO_STATUS1    (0x1B)   // FIFO 未读条数低 8 位
#define IMU_REG_HAODR_CFG       (0x62)   // 高精度 ODR 频表选择（0x01 选 1000Hz 频表）
#define IMU_REG_FIFO_DATA_TAG   (0x78)   // FIFO 输出首地址（1字节TAG + 6字节XYZ）
#define IMU_FIFO_TAG_GYRO       (0x01)   // 陀螺仪数据 TAG

// ---- 调试观察变量（不加 static，方便在 Keil Watch 窗口直接看）----
uint8  imu_ready = 0;            // IMU 初始化是否成功：1 正常、0 失败
uint16 imu_fifo_count = 0;       // 本次从 FIFO 读到的陀螺样本数（60fps 下正常约 16~17）
float  imu_gyro_bias[3] = {0};   // 上电标定的三轴陀螺零偏（原始轴，单位 °/s）
float  imu_gyro_dps[3] = {0};    // 最新一笔去零偏后的头部系角速度（°/s）
float  imu_total_deg[3] = {0};   // 开机以来三轴累计角度（°），桌面转 90° 可直接核对精度与符号
uint16 imu_acc_norm_mg = 0;      // 最新加速度模值 ‖f‖（mg，平放静止约 1000）

// 通过硬件 SPI4 向 IMU660RC 写 1 个寄存器
static void imu_write_reg(uint8 reg, uint8 data)
{
    IMU660RC_CS(0);
    spi_write_8bit_register(IMU660RC_SPI, reg | IMU660RC_SPI_W, data);
    IMU660RC_CS(1);
}

// 通过硬件 SPI4 从 IMU660RC 连续读多个寄存器
static void imu_read_regs(uint8 reg, uint8 *buf, uint32 len)
{
    IMU660RC_CS(0);
    spi_read_8bit_registers(IMU660RC_SPI, reg | IMU660RC_SPI_R, buf, len);
    IMU660RC_CS(1);
}

// 把浮点角度（°）量化为 int16（0.01°/LSB），超过 ±5°（±500）则截断并标记 clipped
static int16 deg_to_delta_lsb(float deg, uint8 *clipped)
{
    float scaled = deg * 100.0f;
    int32 val = (scaled >= 0.0f) ? (int32)(scaled + 0.5f) : (int32)(scaled - 0.5f);

    if(val > IMU_DELTA_MAX_LSB)
    {
        *clipped = 1;
        return IMU_DELTA_MAX_LSB;
    }
    if(val < -IMU_DELTA_MAX_LSB)
    {
        *clipped = 1;
        return -IMU_DELTA_MAX_LSB;
    }
    return (int16)val;
}

// 初始化 IMU660RC：基础初始化 -> 切 1000Hz HAODR -> 静止零偏校准 -> 开启陀螺 FIFO
uint8 imu_init(void)
{
    int32 sum_x = 0, sum_y = 0, sum_z = 0;
    uint16 i = 0;

    // 1、调用逐飞库完成 SPI4 初始化、自检(0x70)、量程(±8g / ±2000dps)和硬件滤波配置
    if(imu660rc_init(IMU660RC_QUARTERNION_DISABLE) != 0)
    {
        imu_ready = 0;
        return 1;
    }

    // 2、按手册要求：先关闭输出(Power-Down)，再选 HAODR Set1(0x01)，再开启精确 1000Hz
    imu_write_reg(IMU660RC_CTRL1, 0x00);      // 加速度先掉电
    imu_write_reg(IMU660RC_CTRL2, 0x00);      // 陀螺先掉电
    system_delay_ms(5);
    imu_write_reg(IMU_REG_HAODR_CFG, 0x01);   // 选 HAODR Set1（精确 1000Hz 频表）
    imu_write_reg(IMU660RC_CTRL1, 0x19);      // 加速度：HAODR 模式，1000Hz
    imu_write_reg(IMU660RC_CTRL2, 0x19);      // 陀螺仪：HAODR 模式，1000Hz
    system_delay_ms(50);                      // 等陀螺仪启振和内部滤波器稳定

    // 3、上电静止零偏校准：连续采 IMU_CALIB_SAMPLES 点（约 0.1 秒）求平均零偏
    for(i = 0; i < IMU_CALIB_SAMPLES; i++)
    {
        imu660rc_get_gyro();
        sum_x += imu660rc_gyro_x;
        sum_y += imu660rc_gyro_y;
        sum_z += imu660rc_gyro_z;
        system_delay_ms(1);
    }
    imu_gyro_bias[0] = imu660rc_gyro_transition((float)sum_x / IMU_CALIB_SAMPLES);
    imu_gyro_bias[1] = imu660rc_gyro_transition((float)sum_y / IMU_CALIB_SAMPLES);
    imu_gyro_bias[2] = imu660rc_gyro_transition((float)sum_z / IMU_CALIB_SAMPLES);

    // 4、开启 Smart FIFO：先 Bypass 清空，再设置仅陀螺 1000Hz 进 FIFO，切 Stream 连续模式
    imu_write_reg(IMU_REG_FIFO_CTRL4, 0x00);  // Bypass 模式清空旧数据
    imu_write_reg(IMU_REG_FIFO_CTRL3, 0x90);  // 高4位=9(陀螺1000Hz进FIFO)，低4位=0(加速度不进)
    imu_write_reg(IMU_REG_FIFO_CTRL4, 0x06);  // Stream 模式（满 512 条自动覆盖最旧的，不锁死）

    imu_ready = 1;
    return 0;
}

// 读空 FIFO 完成陀螺积分，同时读取加速度计计算 ‖f‖
uint8 imu_get_delta(imu_delta_t *delta)
{
    uint8  status_buf[2] = {0};
    uint8  fifo_buf[7] = {0};
    uint16 count = 0;
    uint16 i = 0;
    uint8  clipped = 0;
    float  d_roll = 0.0f, d_pitch = 0.0f, d_yaw = 0.0f;
    float  ax, ay, az, norm_g;

    // IMU 没初始化成功时输出全 0 并上报异常
    if(!imu_ready)
    {
        delta->delta_roll = 0;
        delta->delta_pitch = 0;
        delta->delta_yaw = 0;
        delta->acc_norm = 0;
        return 1;
    }

    // 1、读 FIFO_STATUS1/2，拿到当前未读条数（9 位：STATUS1 全 8 位 + STATUS2 第 0 位）
    imu_read_regs(IMU_REG_FIFO_STATUS1, status_buf, 2);
    count = (uint16)status_buf[0] | ((uint16)(status_buf[1] & 0x01) << 8);
    imu_fifo_count = count;

    // 2、逐条读出 FIFO 里的 1000Hz 陀螺数据，去零偏 -> 映射到头部系 -> 累加积分
    for(i = 0; i < count; i++)
    {
        imu_read_regs(IMU_REG_FIFO_DATA_TAG, fifo_buf, 7);

        // TAG 在首字节高 5 位，只处理陀螺仪数据（0x01）
        if((fifo_buf[0] >> 3) == IMU_FIFO_TAG_GYRO)
        {
            int16 raw_x = (int16)((uint16)fifo_buf[1] | ((uint16)fifo_buf[2] << 8));
            int16 raw_y = (int16)((uint16)fifo_buf[3] | ((uint16)fifo_buf[4] << 8));
            int16 raw_z = (int16)((uint16)fifo_buf[5] | ((uint16)fifo_buf[6] << 8));

            // 换算成 °/s 并减去上电零偏
            float gx = imu660rc_gyro_transition(raw_x) - imu_gyro_bias[0];
            float gy = imu660rc_gyro_transition(raw_y) - imu_gyro_bias[1];
            float gz = imu660rc_gyro_transition(raw_z) - imu_gyro_bias[2];

            // 映射到头部坐标系 (FLU: x前=Roll, y左=Pitch, z上=Yaw)
            float wx = IMU_R00 * gx + IMU_R01 * gy + IMU_R02 * gz;
            float wy = IMU_R10 * gx + IMU_R11 * gy + IMU_R12 * gz;
            float wz = IMU_R20 * gx + IMU_R21 * gy + IMU_R22 * gz;

            // 记录最新角速度，并按 1ms 步长积分
            imu_gyro_dps[0] = wx;
            imu_gyro_dps[1] = wy;
            imu_gyro_dps[2] = wz;

            d_roll  += wx * IMU_DT_S;
            d_pitch += wy * IMU_DT_S;
            d_yaw   += wz * IMU_DT_S;
        }
    }

    // 累加到开机总角度，方便桌面转 90° 直接在 Watch 里核对
    imu_total_deg[0] += d_roll;
    imu_total_deg[1] += d_pitch;
    imu_total_deg[2] += d_yaw;

    // 3、量化为 0.01°/LSB，超 ±5° 截断并记 clipped
    delta->delta_roll  = deg_to_delta_lsb(d_roll,  &clipped);
    delta->delta_pitch = deg_to_delta_lsb(d_pitch, &clipped);
    delta->delta_yaw   = deg_to_delta_lsb(d_yaw,   &clipped);

    // 4、读一次加速度计，算三轴模值 ‖f‖ 并量化为 1 mg/LSB
    imu660rc_get_acc();
    ax = imu660rc_acc_transition(imu660rc_acc_x);
    ay = imu660rc_acc_transition(imu660rc_acc_y);
    az = imu660rc_acc_transition(imu660rc_acc_z);
    norm_g = sqrtf(ax * ax + ay * ay + az * az);
    imu_acc_norm_mg = (uint16)(norm_g * 1000.0f + 0.5f);
    delta->acc_norm = imu_acc_norm_mg;

    return clipped;
}
