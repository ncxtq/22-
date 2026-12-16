// 珠走玉盘 · 无线发送模块接口

#ifndef _wireless_h
#define _wireless_h

#include "zf_common_headfile.h"
#include "app.h"
#include "camera.h"
#include "imu.h"

// 初始化无线发送（2.4G / 无线串口），返回 0 成功、非 0 失败
uint8 wireless_init(void);

// 按 29 字节格式组帧并发送一帧
// img：图像处理结果；imu：IMU 增量；status：状态位
void wireless_send_frame(const image_result_t *img, const imu_delta_t *imu, uint8 status);

#endif
