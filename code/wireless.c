// 珠走玉盘 · 无线发送模块实现
// 功能：按 29 字节协议打包帧头、帧号、时间戳、视觉目标、IMU 增量、状态位与 CRC16

#include "wireless.h"

// 最近一次组装好的 29 字节帧缓冲（不加 static，方便在 Keil Watch 直接观察）
uint8 wireless_tx_frame[FRAME_LEN] = {0};

// 本机帧号计数器，每发一帧加 1
static uint16 frame_no = 0;

// 计算 CRC16-CCITT-FALSE：多项式 0x1021，初值 0xFFFF，不反转
static uint16 crc16_ccitt(const uint8 *data, uint16 len)
{
    uint16 crc = 0xFFFF;
    uint16 i = 0;
    uint8  j = 0;

    for(i = 0; i < len; i++)
    {
        crc = crc ^ ((uint16)data[i] << 8);
        for(j = 0; j < 8; j++)
        {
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
    return crc;
}

// 初始化无线发送
uint8 wireless_init(void)
{
    // TODO：初始化无线串口模块（待无线模块与 RTS 接线确认后再接）
    return 0;
}

// 按 29 字节小端协议组帧并发送
void wireless_send_frame(uint32 timestamp_us, const image_result_t *img, const imu_delta_t *imu, uint8 status)
{
    uint8 *frame = wireless_tx_frame;
    uint16 crc = 0;

    // 帧头（2 字节）
    frame[0] = FRAME_HEAD_1;
    frame[1] = FRAME_HEAD_2;

    // 帧号（uint16，小端）
    frame[2] = (uint8)(frame_no & 0xFF);
    frame[3] = (uint8)(frame_no >> 8);

    // 本帧配套微秒时间戳（uint32，小端）
    frame[4] = (uint8)(timestamp_us & 0xFF);
    frame[5] = (uint8)((timestamp_us >> 8) & 0xFF);
    frame[6] = (uint8)((timestamp_us >> 16) & 0xFF);
    frame[7] = (uint8)((timestamp_us >> 24) & 0xFF);

    // 目标数（uint8：0 或 1）
    frame[8] = img->target_count;

    // 头部系单位视线 dx/dy/dz（int16×3，小端）
    frame[9]  = (uint8)(img->dx & 0xFF);
    frame[10] = (uint8)((img->dx >> 8) & 0xFF);
    frame[11] = (uint8)(img->dy & 0xFF);
    frame[12] = (uint8)((img->dy >> 8) & 0xFF);
    frame[13] = (uint8)(img->dz & 0xFF);
    frame[14] = (uint8)((img->dz >> 8) & 0xFF);

    // 光斑等效宽度（uint16，小端）与峰值亮度（uint8）
    frame[15] = (uint8)(img->width & 0xFF);
    frame[16] = (uint8)(img->width >> 8);
    frame[17] = img->brightness;

    // IMU 帧间角度增量 Δρ/Δθ/Δψ（int16×3，0.01°/LSB，小端）
    frame[18] = (uint8)(imu->delta_roll & 0xFF);
    frame[19] = (uint8)((imu->delta_roll >> 8) & 0xFF);
    frame[20] = (uint8)(imu->delta_pitch & 0xFF);
    frame[21] = (uint8)((imu->delta_pitch >> 8) & 0xFF);
    frame[22] = (uint8)(imu->delta_yaw & 0xFF);
    frame[23] = (uint8)((imu->delta_yaw >> 8) & 0xFF);

    // 加速度三轴模值 ‖f‖（uint16，1 mg/LSB，小端）
    frame[24] = (uint8)(imu->acc_norm & 0xFF);
    frame[25] = (uint8)(imu->acc_norm >> 8);

    // 状态位（uint8）
    frame[26] = status;

    // CRC16-CCITT-FALSE，覆盖 frame[0..26] 共 27 字节（小端）
    crc = crc16_ccitt(frame, FRAME_LEN - 2);
    frame[27] = (uint8)(crc & 0xFF);
    frame[28] = (uint8)(crc >> 8);

    // TODO：调用无线串口把这一帧发出去
    // 例如 wireless_uart_send_buffer(frame, FRAME_LEN);

    frame_no++;
}
