// 珠走玉盘 · IMU 模块实现（逐飞 IMU660RC / ST LSM6DSV16X）
// 功能：1000Hz HAODR 配置与回读校验、上电静止零偏校准（均值+峰峰值判静）、
//       Smart FIFO 批量读陀螺积分（含溢出与断线保护）、计算加速度模值 ‖f‖

#include "imu.h"
#include <math.h>   // 使用 fabsf（浮点绝对值）和 sqrtf（浮点开方）

// LSM6DSV16X 补充寄存器地址与位掩码（逐飞头文件未定义的部分）
#define IMU_REG_FIFO_CTRL3      (0x09)   // FIFO 批量写入速率配置（高4位陀螺，低4位加速度）
#define IMU_REG_FIFO_CTRL4      (0x0A)   // FIFO 工作模式配置（0x00=Bypass清空，0x06=Stream连续）
#define IMU_REG_FIFO_STATUS1    (0x1B)   // FIFO 状态寄存器首地址（1B=计数低8位，1C=计数第9位+标志）
#define IMU_REG_HAODR_CFG       (0x62)   // 高精度 ODR 频表选择（0x01 选 1000Hz 频表）
#define IMU_REG_FIFO_DATA_TAG   (0x78)   // FIFO 数据输出首地址（78=TAG，79~7E=XYZ 共 6 字节）
#define IMU_FIFO_TAG_GYRO       (0x01)   // FIFO 数据 TAG 值：0x01 表示这一条是陀螺仪数据
#define IMU_FIFO_OVR_MASK       (0x48)   // FIFO_STATUS2 溢出掩码：bit6 瞬时溢出(0x40) | bit3 锁存溢出(0x08)
#define IMU_FIFO_MAX_NORMAL     (100)    // 单次正常读上限（60fps 约 16~17 条，超 100 说明已积压 >100ms）

// ---- 调试观察变量（不加 static，方便在 Keil Watch 窗口直接看）----
uint8  imu_ready = 0;            // IMU 初始化是否成功：1 正常、0 失败
uint8  imu_calib_ok = 0;         // 上电静止零偏校准是否通过：1 通过、0 上电时晃动未通过
uint16 imu_fifo_count = 0;       // 本次从 FIFO 读到的陀螺样本数（60fps 下正常约 16~17）
float  imu_gyro_bias[3] = {0};   // 上电标定的三轴陀螺零偏（模块原轴，单位 °/s）
float  imu_gyro_dps[3] = {0};    // 最新一笔去零偏后的头部系角速度（°/s）
float  imu_total_deg[3] = {0};   // 开机以来三轴累计角度（°），桌面转 90° 可直接核对精度与符号
uint16 imu_acc_norm_mg = 0;      // 最新加速度模值 ‖f‖（mg，平放静止约 1000）

// 通过硬件 SPI4 向 IMU660RC 指定寄存器写 1 个字节
// reg：目标寄存器地址；data：要写入的字节值
static void imu_write_reg(uint8 reg, uint8 data)
{
    IMU660RC_CS(0);                                                       // 拉低片选，选中 IMU 芯片
    spi_write_8bit_register(IMU660RC_SPI, reg | IMU660RC_SPI_W, data);    // SPI 写寄存器（最高位 0 表示写）
    IMU660RC_CS(1);                                                       // 拉高片选，结束本次通信
}

// 通过硬件 SPI4 从 IMU660RC 指定寄存器读 1 个字节（用于配置回读校验）
// reg：目标寄存器地址；返回读到的寄存器值
static uint8 imu_read_reg(uint8 reg)
{
    uint8 data = 0;                                                       // 存放读回来的 1 字节结果
    IMU660RC_CS(0);                                                       // 拉低片选
    data = spi_read_8bit_register(IMU660RC_SPI, reg | IMU660RC_SPI_R);    // SPI 读寄存器（最高位 1 表示读）
    IMU660RC_CS(1);                                                       // 拉高片选
    return data;
}

// 通过硬件 SPI4 从 IMU660RC 连续读多个字节（用于一次读 FIFO 状态或 7 字节数据）
// reg：起始寄存器地址；buf：存放数据的缓冲区；len：要连续读的字节数
static void imu_read_regs(uint8 reg, uint8 *buf, uint32 len)
{
    IMU660RC_CS(0);                                                             // 拉低片选
    spi_read_8bit_registers(IMU660RC_SPI, reg | IMU660RC_SPI_R, buf, len);      // 连续读 len 个字节到 buf
    IMU660RC_CS(1);                                                             // 拉高片选
}

// 把浮点角度（°）量化成帧协议要求的 int16（0.01°/LSB），超过 ±5°（±500）则截断
// deg：本帧积分得到的角度（°）；clipped：若发生截断则把 *clipped 置 1 通知上层
static int16 deg_to_delta_lsb(float deg, uint8 *clipped)
{
    float scaled = deg * 100.0f;                                                // 放大 100 倍，换算到 0.01°/LSB
    int32 val = (scaled >= 0.0f) ? (int32)(scaled + 0.5f) : (int32)(scaled - 0.5f); // 四舍五入取整

    if(val > IMU_DELTA_MAX_LSB)                                                 // 超过 +5°（+500）截断
    {
        *clipped = 1;
        return IMU_DELTA_MAX_LSB;
    }
    if(val < -IMU_DELTA_MAX_LSB)                                                // 低于 -5°（-500）截断
    {
        *clipped = 1;
        return -IMU_DELTA_MAX_LSB;
    }
    return (int16)val;
}

// 初始化 IMU660RC：重试自检 -> 切 1000Hz HAODR 并回读校验 -> 静止零偏校准 -> 开启陀螺 FIFO
// 返回：0 表示初始化成功，1 表示通信或配置校验失败
uint8 imu_init(void)
{
    uint8  retry = 0;   // 重试次数计数器（自检重试、零偏校准重试共用）
    uint16 i = 0;       // 零偏校准的采样循环下标

    imu_ready = 0;      // 先标记未就绪，全部配置通过后再置 1
    imu_calib_ok = 0;   // 先标记校准未通过

    // 1、调用逐飞库完成 SPI4 初始化、自检(ID=0x70)、量程(±8g / ±2000dps)和硬件滤波配置
    //    最多重试 3 次，防止头部上电稍慢导致偶发自检失败
    for(retry = 0; retry < 3; retry++)
    {
        if(imu660rc_init(IMU660RC_QUARTERNION_DISABLE) == 0)
        {
            break;      // 返回 0 说明自检通过，跳出重试
        }
        system_delay_ms(50);
    }
    if(retry >= 3)      // 3 次都失败，放弃 IMU 初始化，不卡死主程序
    {
        return 1;
    }

    // 2、按手册要求：先掉电(Power-Down)，再选 HAODR Set1(0x01)，再开启精确 1000Hz
    imu_write_reg(IMU660RC_CTRL1, 0x00);      // 加速度先掉电
    imu_write_reg(IMU660RC_CTRL2, 0x00);      // 陀螺先掉电
    system_delay_ms(5);
    imu_write_reg(IMU_REG_HAODR_CFG, 0x01);   // 选 HAODR Set1（精确 1000Hz 频表）
    imu_write_reg(IMU660RC_CTRL1, 0x19);      // 加速度：HAODR 模式，1000Hz
    imu_write_reg(IMU660RC_CTRL2, 0x19);      // 陀螺仪：HAODR 模式，1000Hz
    system_delay_ms(50);                      // 等陀螺仪启振和内部滤波器稳定

    // 同时回读 HAODR_CFG 和 CTRL2，确保芯片真的进了精确 1000Hz（而不是留在 960Hz 或 480Hz）
    if((imu_read_reg(IMU_REG_HAODR_CFG) & 0x03) != 0x01 ||
       imu_read_reg(IMU660RC_CTRL2) != 0x19)
    {
        return 1;
    }

    // 3、上电静止零偏校准：最多尝试 3 轮，要求均值 <= 5°/s 且峰峰值 <= 3°/s（防来回晃动抵消）
    for(retry = 0; retry < 3; retry++)
    {
        int32 sum_x = 0, sum_y = 0, sum_z = 0;         // 三轴陀螺原始读数累加和，用来求均值
        int16 min_x = 32767, max_x = -32768;           // X 轴本轮采样最小值、最大值
        int16 min_y = 32767, max_y = -32768;           // Y 轴本轮采样最小值、最大值
        int16 min_z = 32767, max_z = -32768;           // Z 轴本轮采样最小值、最大值
        float bx, by, bz;                              // 本轮算出的三轴平均零偏（°/s）
        float ppx, ppy, ppz;                           // 本轮三轴峰峰值 max-min（°/s），判断是否静止

        for(i = 0; i < IMU_CALIB_SAMPLES; i++)
        {
            imu660rc_get_gyro();                       // 读一次陀螺三轴原始值到 imu660rc_gyro_x/y/z
            sum_x += imu660rc_gyro_x;
            sum_y += imu660rc_gyro_y;
            sum_z += imu660rc_gyro_z;

            // 同步更新三轴极值，用来抓“先正晃再反晃、均值抵消”的情况
            if(imu660rc_gyro_x < min_x) min_x = imu660rc_gyro_x;
            if(imu660rc_gyro_x > max_x) max_x = imu660rc_gyro_x;
            if(imu660rc_gyro_y < min_y) min_y = imu660rc_gyro_y;
            if(imu660rc_gyro_y > max_y) max_y = imu660rc_gyro_y;
            if(imu660rc_gyro_z < min_z) min_z = imu660rc_gyro_z;
            if(imu660rc_gyro_z > max_z) max_z = imu660rc_gyro_z;

            system_delay_ms(1);                        // 间隔 1ms，与 1000Hz 采样节拍对齐
        }

        // 把原始 LSB 均值和峰峰值换算成 °/s（(int32) 强转防 int16 相减溢出）
        bx = imu660rc_gyro_transition((float)sum_x / IMU_CALIB_SAMPLES);
        by = imu660rc_gyro_transition((float)sum_y / IMU_CALIB_SAMPLES);
        bz = imu660rc_gyro_transition((float)sum_z / IMU_CALIB_SAMPLES);

        ppx = imu660rc_gyro_transition((int32)max_x - (int32)min_x);
        ppy = imu660rc_gyro_transition((int32)max_y - (int32)min_y);
        ppz = imu660rc_gyro_transition((int32)max_z - (int32)min_z);

        // 三轴均值和峰峰值全部达标，确认开机处于静止状态，才采纳这组零偏
        if(fabsf(bx) <= 5.0f && fabsf(by) <= 5.0f && fabsf(bz) <= 5.0f &&
           ppx <= 3.0f && ppy <= 3.0f && ppz <= 3.0f)
        {
            imu_gyro_bias[0] = bx;
            imu_gyro_bias[1] = by;
            imu_gyro_bias[2] = bz;
            imu_calib_ok = 1;
            break;
        }
    }

    // 4、开启 Smart FIFO：先 Bypass 清空，仅陀螺 1000Hz 进 FIFO，切 Stream 模式并回读确认
    imu_write_reg(IMU_REG_FIFO_CTRL4, 0x00);  // Bypass 模式清空旧数据
    imu_write_reg(IMU_REG_FIFO_CTRL3, 0x90);  // 高4位=9(陀螺1000Hz进FIFO)，低4位=0(加速度不进)
    imu_write_reg(IMU_REG_FIFO_CTRL4, 0x06);  // Stream 模式（满 512 条自动覆盖最旧的，不锁死）

    if((imu_read_reg(IMU_REG_FIFO_CTRL4) & 0x07) != 0x06)  // 回读低 3 位确认确实进入 Stream 模式
    {
        return 1;
    }

    imu_ready = 1;
    return 0;
}

// 读空 FIFO 完成本帧陀螺积分，同时读取加速度计计算 ‖f‖
// delta：输出结构体，填入 Δρ/Δθ/Δψ 和 ‖f‖；返回 0 正常，非 0 表示有异常（对应状态位 bit1）
uint8 imu_get_delta(imu_delta_t *delta)
{
    uint8  status_buf[2] = {0};                    // 存 FIFO_STATUS1(0x1B) 和 FIFO_STATUS2(0x1C)
    uint8  fifo_buf[7] = {0};                      // 存单条 FIFO 原始数据：buf[0]=TAG，buf[1..6]=XYZ
    uint16 count = 0;                              // 当前 FIFO 里未读的数据条数
    uint16 i = 0;                                  // 读取 FIFO 的循环下标
    uint8  imu_err = 0;                            // 本帧异常标志：0 正常，1 表示溢出/空读/截断
    float  d_roll = 0.0f, d_pitch = 0.0f, d_yaw = 0.0f; // 本帧累计出的头部系三轴角度增量（°）
    float  ax, ay, az;                             // 换算成物理单位 g 后的三轴加速度
    float  norm_g;                                 // 三轴加速度合成模值 ‖f‖（单位 g）

    // IMU 没初始化成功时输出全 0 并上报异常
    if(!imu_ready)
    {
        delta->delta_roll = 0;
        delta->delta_pitch = 0;
        delta->delta_yaw = 0;
        delta->acc_norm = 0;
        return 1;
    }

    // 1、读 FIFO_STATUS1/2，先拦截 SPI 断线读全 0xFF（避免后面空跑 511 次 SPI 卡死本帧）
    imu_read_regs(IMU_REG_FIFO_STATUS1, status_buf, 2);
    if(status_buf[0] == 0xFF && status_buf[1] == 0xFF)
    {
        delta->delta_roll = 0;
        delta->delta_pitch = 0;
        delta->delta_yaw = 0;
        delta->acc_norm = 0;
        return 1;
    }

    // 拼出 9 位未读条数（STATUS1 全 8 位 + STATUS2 第 0 位）
    count = (uint16)status_buf[0] | ((uint16)(status_buf[1] & 0x01) << 8);
    imu_fifo_count = count;

    // 2、检查溢出（瞬时 bit6 | 锁存 bit3）或严重积压（>100条）：
    //    说明中间已丢数据或卡顿过久，直接清掉陈旧积压并标异常，不把过期数据拖到下一帧
    if((status_buf[1] & IMU_FIFO_OVR_MASK) != 0 || count > IMU_FIFO_MAX_NORMAL)
    {
        imu_write_reg(IMU_REG_FIFO_CTRL4, 0x00);  // Bypass 清空陈旧数据
        imu_write_reg(IMU_REG_FIFO_CTRL4, 0x06);  // 恢复 Stream 模式
        count = 0;
        imu_err = 1;
    }
    else if(count == 0)
    {
        // 本帧没读到任何新陀螺样本，标记异常
        imu_err = 1;
    }

    // 3、逐条读出正常区间内的 1000Hz 陀螺数据，去零偏 -> 映射到头部系 -> 累加积分
    for(i = 0; i < count; i++)
    {
        imu_read_regs(IMU_REG_FIFO_DATA_TAG, fifo_buf, 7);

        // TAG 在首字节高 5 位，只处理陀螺仪数据（0x01）
        if((fifo_buf[0] >> 3) == IMU_FIFO_TAG_GYRO)
        {
            // 按小端格式拼出 16 位有符号陀螺原始值
            int16 raw_x = (int16)((uint16)fifo_buf[1] | ((uint16)fifo_buf[2] << 8));
            int16 raw_y = (int16)((uint16)fifo_buf[3] | ((uint16)fifo_buf[4] << 8));
            int16 raw_z = (int16)((uint16)fifo_buf[5] | ((uint16)fifo_buf[6] << 8));

            // 换算成 °/s 并减去上电标定的零偏（得到模块原轴净角速度）
            float gx = imu660rc_gyro_transition(raw_x) - imu_gyro_bias[0];
            float gy = imu660rc_gyro_transition(raw_y) - imu_gyro_bias[1];
            float gz = imu660rc_gyro_transition(raw_z) - imu_gyro_bias[2];

            // 乘 3x3 轴映射矩阵，转换到头部坐标系 FLU（wx=前/Roll, wy=左/Pitch, wz=上/Yaw）
            float wx = IMU_R00 * gx + IMU_R01 * gy + IMU_R02 * gz;
            float wy = IMU_R10 * gx + IMU_R11 * gy + IMU_R12 * gz;
            float wz = IMU_R20 * gx + IMU_R21 * gy + IMU_R22 * gz;

            // 保存最新角速度供调试观察，并按 1ms 步长累加到本帧角度增量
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

    // 4、把角度增量量化为 0.01°/LSB，任一轴超 ±5° 截断时自动置位 imu_err
    delta->delta_roll  = deg_to_delta_lsb(d_roll,  &imu_err);
    delta->delta_pitch = deg_to_delta_lsb(d_pitch, &imu_err);
    delta->delta_yaw   = deg_to_delta_lsb(d_yaw,   &imu_err);

    // 5、调用逐飞库读一次加速度计，算三轴模值 ‖f‖ 并四舍五入量化为 1 mg/LSB
    imu660rc_get_acc();
    ax = imu660rc_acc_transition(imu660rc_acc_x);
    ay = imu660rc_acc_transition(imu660rc_acc_y);
    az = imu660rc_acc_transition(imu660rc_acc_z);
    norm_g = sqrtf(ax * ax + ay * ay + az * az);
    imu_acc_norm_mg = (uint16)(norm_g * 1000.0f + 0.5f);
    delta->acc_norm = imu_acc_norm_mg;

    return imu_err;
}
