// 珠走玉盘 · 取流 + 图像加工模块接口

#ifndef _camera_h
#define _camera_h

#include "zf_common_headfile.h"
#include "app.h"

// 视觉目标跟踪状态机
typedef enum
{
    CAM_STATE_LOST      = 0,   // 丢目标 / 冷启动搜索
    CAM_STATE_DETECTING = 1,   // 疑似目标确认中（连续 2 帧确认，第 1 帧对外报 N=0）
    CAM_STATE_TRACKING  = 2,   // 稳定锁定跟踪中
    CAM_STATE_CLIPPING  = 3    // 目标触底截断（max_row == 119），仅按横向跟踪
} cam_track_state_t;

// 一帧图像加工完的结果
typedef struct
{
    uint8  target_count;   // 目标数量，0 或 1
    float  centroid_u;     // 亚像素质心 u（列方向）
    float  centroid_v;     // 亚像素质心 v（行方向）
    uint16 width;          // 光斑等效宽度（√面积）
    uint8  brightness;     // 光斑亮度（峰值灰度）
    int16  dx;             // 头部系视线 x（int16 量化）
    int16  dy;             // 头部系视线 y（int16 量化）
    int16  dz;             // 头部系视线 z（int16 量化）
    uint8  is_clipping;    // 1 表示当前处于触底截断（CLIPPING）状态，供置 STATUS_CLIPPING
} image_result_t;

// 二值图缓冲的引用声明，调试观察用
extern uint8 binary_image[MT9V03X_H][MT9V03X_W];

// 初始化总钻风摄像头，返回 0 成功、非 0 失败
uint8 camera_module_init(void);

// 判断是否有一帧新图像采好，1 有、0 没有
uint8 camera_frame_ready(void);

// 返回最新一帧图像的首地址，用法：image[行][列]
uint8 (*camera_get_image(void))[MT9V03X_W];

// 读取当前系统微秒时钟（GPT1 硬件计数，供全工程统一时间基准用）
uint32 camera_get_now_us(void);

// CSI 帧完成中断中调用：立刻打本帧时间戳并更新帧间隔
void camera_on_frame_irq(void);

// 读取最近一帧完成时刻的时间戳（微秒）
uint32 camera_get_timestamp_us(void);

// 读取有效帧序号计数器（每完成一帧 CSI 有效采集加 1，用于主循环判新帧与一致性复核）
uint32 camera_get_frame_seq(void);

// 通知“这一帧已处理完”，准备等下一帧
void camera_frame_done(void);

// 加工一帧图像（ROI 二值化、连通域、状态机选优/跟踪、去畸变反投影），结果写入 result
void camera_process_image(const uint8 (*image)[MT9V03X_W], image_result_t *result);

#endif
