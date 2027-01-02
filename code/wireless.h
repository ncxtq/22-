// 珠走玉盘 · 无线发送模块接口

#ifndef _wireless_h
#define _wireless_h

#include "zf_common_headfile.h"
#include "app.h"
#include "camera.h"
#include "imu.h"

// 最近一次组装好的 29 字节完整帧，供 Keil Watch 观察核对
extern uint8 wireless_tx_frame[FRAME_LEN];

// 初始化无线发送（2.4G / 无线串口），返回 0 成功、非 0 失败
uint8 wireless_init(void);

// 按 29 字节格式组帧并发送一帧
// timestamp_us：本帧配套时间戳（微秒，来自 main_frame_ts_us）
// img：图像处理结果；imu：IMU 增量；status：状态位
void wireless_send_frame(uint32 timestamp_us, const image_result_t *img, const imu_delta_t *imu, uint8 status);

#endif
