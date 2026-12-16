// 珠走玉盘 · 公共配置
// 这里集中放阈值、帧格式、状态位等经常要改的常量

#ifndef _app_h
#define _app_h

#include "zf_common_headfile.h"   // 统一包含逐飞库的类型定义

// ---- 调试图传开关：1 开、0 关 ----
// 开：调试串口 B12/B13 接 USB-TTL 转接板，逐飞助手实时看二值图
// 关：正式跑车时关掉，避免 USB 图传占用主循环时间
#define DEBUG_VISUAL    (0)

// ---- 图像处理阈值（待现场标定）----
#define IMG_THRESHOLD   (128)     // 固定二值化阈值，灰度大于它就算亮斑
#define MIN_BLOB_AREA   (8)       // 最小光斑面积，用来滤掉噪点
#define MAX_BLOB_AREA   (2000)    // 最大光斑面积，用来滤掉大片反光

// ---- 相机内参（2026-12-14 标定，OpenCV 5.1.0 张正友法）----
#define CAM_FX  (62.4653f)        // 焦距 fx，单位像素
#define CAM_FY  (62.4896f)        // 焦距 fy，单位像素
#define CAM_CX  (94.5076f)        // 光心 cx，单位像素
#define CAM_CY  (49.4745f)        // 光心 cy，单位像素

// ---- 畸变系数（plumb_bob 模型）----
#define CAM_K1  (0.13243f)        // 径向畸变 k1
#define CAM_K2  (-0.13285f)       // 径向畸变 k2
#define CAM_P1  (0.002206f)       // 切向畸变 p1
#define CAM_P2  (0.024880f)       // 切向畸变 p2
// 注：k3=-0.00274、p1 都极小，去畸变时忽略，误差可接受

// ---- 相机系 -> 头部系 旋转矩阵 R_cam2head（外参待标定，先单位阵占位）----
#define CAM_R00 (1.0f)
#define CAM_R01 (0.0f)
#define CAM_R02 (0.0f)
#define CAM_R10 (0.0f)
#define CAM_R11 (1.0f)
#define CAM_R12 (0.0f)
#define CAM_R20 (0.0f)
#define CAM_R21 (0.0f)
#define CAM_R22 (1.0f)

// ---- 29 字节帧格式 ----
#define FRAME_HEAD_1    (0x5A)    // 帧头第一个字节
#define FRAME_HEAD_2    (0xA5)    // 帧头第二个字节
#define FRAME_LEN       (29)      // 整帧长度

// ---- 状态位 bit 定义 ----
#define STATUS_NO_TARGET    (0x01)   // bit0：本帧无目标
#define STATUS_IMU_FAIL     (0x02)   // bit1：IMU 异常
#define STATUS_OVEREXP      (0x04)   // bit2：画面过曝

// ---- 第 5 步过滤：亮度阈值（第一版，待标定）----
// 用法：连通域的峰值灰度，低于此值的判为反光假斑
// 为什么用峰值不用平均灰度：峰值代表信标最亮处，真信标接近饱和、反光斑明显更暗，
// 区分度更好；后面判断过曝（STATUS_OVEREXP）时也直接看峰值是否顶到 255
#define MIN_BLOB_BRIGHTNESS (180)

// ---- 第二版预留：最近帧锁定 + 连续 N 帧确认（当前未启用）----
// 升级思路：面积/亮度初筛 -> 距离上一帧质心最近者优先 -> 连续 N 帧确认
// 将来实现时启用下面的宏即可，不需要动 blobs 那套结构
// #define LOCK_CONFIRM_FRAMES  (5)    // 连续多少帧确认后才算锁定
// #define LOCK_MAX_JUMP        (20)   // 相邻帧质心允许的最大位移（像素），超过视为新目标

#endif
