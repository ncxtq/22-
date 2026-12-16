// 珠走玉盘 · 无线发送模块实现

#include "wireless.h"

// 本机帧号计数器，每发一帧加一
static uint16 frame_no = 0;

// 计算 CRC16-CCITT-FALSE：多项式 0x1021，初值 0xFFFF，不反转
static uint16 crc16_ccitt(const uint8 *data, uint16 len)
{
    uint16 crc = 0xFFFF;      // CRC 初值
    uint16 i = 0;             // 正在处理的字节下标
    uint8  j = 0;             // 正在处理的位下标

    // 逐个字节处理
    for(i = 0; i < len; i++)
    {
        // 当前字节移到高 8 位后与 CRC 异或
        crc = crc ^ ((uint16)data[i] << 8);

        // 逐位处理这 8 位
        for(j = 0; j < 8; j++)
        {
            // 最高位是 1 就左移并异或多项式，否则只左移
            if(crc & 0x8000)
            {
                crc = (uint16)((crc << 1) ^ 0x1021);
            }
            else
            {
                crc = (uint16)(crc << 1);
            }
        }
    }

    // 返回算好的 CRC
    return crc;
}

// 初始化无线发送
uint8 wireless_init(void)
{
    // TODO：初始化无线串口模块（可参考逐飞库 wireless_uart 驱动）
    return 0;
}

// 组帧并发送
void wireless_send_frame(const image_result_t *img, const imu_delta_t *imu, uint8 status)
{
    uint8 frame[FRAME_LEN] = {0};   // 29 字节帧缓冲区，先清 0
    uint16 crc = 0;                 // 存放计算出的 CRC

    // ---- 组装帧头 ----
    frame[0] = FRAME_HEAD_1;
    frame[1] = FRAME_HEAD_2;

    // ---- 帧号，小端存放 ----
    frame[2] = (uint8)(frame_no & 0xFF);
    frame[3] = (uint8)(frame_no >> 8);

    // ---- 时间戳占位：4 字节（frame[4] ~ frame[7]）----
    // TODO：从 camera_get_timestamp_us() 取曝光时刻，拆成 4 字节填进来

    // ---- 目标数 ----
    frame[8] = img->target_count;

    // ---- 目标槽：dx/dy/dz，各 int16 小端，共 6 字节 ----
    // 这三个量由 camera 模块第 7、8 步算好（去畸变、反投影、乘 R、量化）
    frame[9]  = (uint8)(img->dx & 0xFF);
    frame[10] = (uint8)((img->dx >> 8) & 0xFF);
    frame[11] = (uint8)(img->dy & 0xFF);
    frame[12] = (uint8)((img->dy >> 8) & 0xFF);
    frame[13] = (uint8)(img->dz & 0xFF);
    frame[14] = (uint8)((img->dz >> 8) & 0xFF);

    // ---- 光斑宽度（uint16，小端）----
    frame[15] = (uint8)(img->width & 0xFF);
    frame[16] = (uint8)(img->width >> 8);

    // ---- 光斑亮度（uint8）----
    frame[17] = img->brightness;

    // ---- IMU 增量（int16，小端）----
    frame[18] = (uint8)(imu->delta_roll & 0xFF);
    frame[19] = (uint8)(imu->delta_roll >> 8);
    frame[20] = (uint8)(imu->delta_pitch & 0xFF);
    frame[21] = (uint8)(imu->delta_pitch >> 8);
    frame[22] = (uint8)(imu->delta_yaw & 0xFF);
    frame[23] = (uint8)(imu->delta_yaw >> 8);

    // ---- 加速度模值（uint16，小端）----
    frame[24] = (uint8)(imu->acc_norm & 0xFF);
    frame[25] = (uint8)(imu->acc_norm >> 8);

    // ---- 状态位 ----
    frame[26] = status;

    // ---- 计算 CRC，覆盖 frame[0] 到 frame[26] 共 27 字节 ----
    crc = crc16_ccitt(frame, FRAME_LEN - 2);
    frame[27] = (uint8)(crc & 0xFF);
    frame[28] = (uint8)(crc >> 8);

    // TODO：调用无线串口把这一帧发出去
    // 例如 wireless_uart_send_buffer(frame, FRAME_LEN);

    // 帧号加一，供壳内检测丢帧
    frame_no++;
}
