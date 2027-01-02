// 珠走玉盘 · 公共配置
// 这里集中放阈值、标定参数、状态机门限、帧格式、状态位等经常要改的常量

#ifndef _app_h
#define _app_h

#include "zf_common_headfile.h"   // 统一包含逐飞库的类型定义

// ---- 调试图传开关：1 开、0 关 ----
// 开：调试串口 B12/B13 接 USB-TTL 转接板，逐飞助手实时看灰度图
// 关：正式跑车或测 60fps 流水线时关掉，避免串口图传阻塞主循环
#define DEBUG_VISUAL    (1)

// ---- 图像 ROI 与基础阈值（待现场标定）----
#define ROI_TOP_ROW         (12)      // ROI 顶行，仅扫描 [12, 119]，滤除地平线以上杂光
#define IMG_THRESHOLD       (128)     // 固定二值化阈值，灰度大于它就算亮斑
#define MIN_BLOB_AREA       (4)       // 最小有效光斑面积（滤除零星噪点）
#define MAX_BLOB_AREA_COLD  (6000)    // 冷启动（LOST）最大面积
#define MAX_BLOB_AREA_TRACK (10000)   // 跟踪 / 触底截断阶段最大面积
#define MIN_BLOB_BRIGHTNESS (180)     // 有效光斑最低峰值灰度（滤除暗反光斑）
#define COLD_HIGH_PEAK      (220)     // LOST 冷启动选优：优先选峰值 >= 220 的高亮斑

// ---- 大斑形状过滤（仅对 area >= 80 且 max_row < 119 的完整大斑生效）----
#define SHAPE_MIN_AREA      (80)      // 启用形状过滤的最小面积
#define BLOB_MIN_FILL_RATIO (0.45f)   // 最小填充率 = area / (bw * bh)
#define BLOB_MIN_ASPECT     (0.4f)    // 最小长宽比 = bw / bh
#define BLOB_MAX_ASPECT     (4.5f)    // 最大长宽比 = bw / bh

// ---- 三态（LOST / DETECTING / TRACKING）+ 极简 CLIPPING 状态机参数 ----
#define LOCK_CONFIRM_FRAMES (2)       // DETECTING 连续确认帧数（第 1 帧对外报 N=0）
#define TRACK_BASE_GATE_PX  (28.0f)   // 质心匹配门限基数：DETECTING=28px，TRACKING=28*(miss+1)
#define TRACK_MAX_MISS      (2)       // TRACKING 连续容错丢帧上限（miss > 2 回 LOST）
#define TRACK_BLIND_ROW     (114)     // 丢帧时上次底边 >= 114 判为进盲区，直接回 LOST
#define CLIP_ENTER_ROW      (119)     // 光斑底边触底（max_row == 119）进入 CLIPPING
#define CLIP_EXIT_ROW       (115)     // CLIPPING 底边回落到 <= 115 防抖回 TRACKING
#define CLIP_MATCH_MIN_ROW  (110)     // CLIPPING 阶段候选光斑底边要求 >= 110
#define CLIP_MAX_DU_PX      (35.0f)   // CLIPPING 阶段横向匹配门限 |du| <= 35px

// ---- 相机内参（标定 v3：目前最好的一版，r=1.59 数值反解通过；OpenCV 5.1.0 张正友法）----
#define CAM_FX  (64.04360450485542f)   // 焦距 fx，单位像素
#define CAM_FY  (64.05096557633459f)   // 焦距 fy，单位像素
#define CAM_CX  (92.48489848245498f)   // 光心 cx，单位像素
#define CAM_CY  (55.10451300179362f)   // 光心 cy，单位像素

// ---- 畸变系数（plumb_bob 模型；源数据顺序为 k1,k2,p1,p2,k3）----
#define CAM_K1  (0.18030705178909898f)    // 径向畸变 k1
#define CAM_K2  (-0.17871884566493054f)   // 径向畸变 k2
#define CAM_K3  (0.037538325282270205f)   // 径向畸变 k3，保留以改善边缘反解稳定性
#define CAM_P1  (0.0010064207117361972f)  // 切向畸变 p1
#define CAM_P2  (-0.0010852785908845913f) // 切向畸变 p2

// ---- 去畸变有效半径保护（已前置到候选过滤，超出半径直接剔除）----
#define UNDIST_MAX_R   (1.59f)

// ---- 相机系 -> 头部系 旋转矩阵 R_cam2head（按名义 15° 向下俯角，待后续外参实测微调）----
// 名义轴置换 (前=zc, 左=-xc, 上=-yc) 后绕头部左轴(y)向下俯倾 15°
// cos(15°) = 0.96592583, sin(15°) = 0.25881905
#define CAM_R00 (0.0f)
#define CAM_R01 (-0.25881905f)
#define CAM_R02 (0.96592583f)
#define CAM_R10 (-1.0f)
#define CAM_R11 (0.0f)
#define CAM_R12 (0.0f)
#define CAM_R20 (0.0f)
#define CAM_R21 (-0.96592583f)
#define CAM_R22 (-0.25881905f)

// ---- 29 字节帧格式 ----
#define FRAME_HEAD_1    (0x5A)    // 帧头第一个字节
#define FRAME_HEAD_2    (0xA5)    // 帧头第二个字节
#define FRAME_LEN       (29)      // 整帧长度

// ---- 状态位 bit 定义 ----
#define STATUS_NO_TARGET    (0x01)   // bit0：本帧无目标
#define STATUS_IMU_FAIL     (0x02)   // bit1：IMU 异常或超限截断
#define STATUS_OVEREXP      (0x04)   // bit2：画面过曝（判据暂缓，待下一轮拍板）
#define STATUS_CLIPPING     (0x08)   // bit3：目标触底截断（CLIPPING 状态）

// ---- IMU 参数（逐飞 IMU660RC / LSM6DSV16X，1000Hz HAODR）----
#define IMU_CALIB_SAMPLES   (100)     // 上电静止零偏校准采样点数（100 点约 0.1 秒）
#define IMU_DT_S            (0.001f)  // 1000Hz 采样周期（秒）
#define IMU_DELTA_MAX_LSB   (1500)    // 单帧增量截断上限：±15°（0.01°/LSB 对应 ±1500）

// ---- IMU 轴 -> 头部坐标系 (FLU: x前/y左/z上) 映射矩阵 ----
// 桌面调通阶段先用恒等矩阵（直接输出模块丝印 X/Y/Z）
// 装到头部结构后，按实际贴装朝向把下面 9 个数改成对应的 ±1 / 0 即可
#define IMU_R00 (1.0f)
#define IMU_R01 (0.0f)
#define IMU_R02 (0.0f)
#define IMU_R10 (0.0f)
#define IMU_R11 (1.0f)
#define IMU_R12 (0.0f)
#define IMU_R20 (0.0f)
#define IMU_R21 (0.0f)
#define IMU_R22 (1.0f)

#endif
