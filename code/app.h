// 珠走玉盘 · 公共配置
// 这里集中放阈值、帧格式、状态位等经常要改的常量

#ifndef _app_h
#define _app_h

#include "zf_common_headfile.h"   // 统一包含逐飞库的类型定义

// ---- 调试图传开关：1 开、0 关 ----
// 开：调试串口 B12/B13 接 USB-TTL 转接板，逐飞助手实时看二值图
// 关：正式跑车时关掉，避免 USB 图传占用主循环时间
#define DEBUG_VISUAL    (1)

// ---- 图像处理阈值（待现场标定）----
#define IMG_THRESHOLD   (128)     // 固定二值化阈值，灰度大于它就算亮斑
#define MIN_BLOB_AREA   (8)       // 最小光斑面积，用来滤掉噪点
#define MAX_BLOB_AREA   (2000)    // 最大光斑面积，用来滤掉大片反光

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

// ---- 去畸变有效半径保护 ----
// 目前最好的一版标定参数，r=1.59 数值反解通过：
// r≤1.59 约覆盖全图 97.88% 整数像素，8 次迭代最大回代残差约 0.0715px；
// 0.25px 亚像素网格约覆盖 97.85%，float32 最大残差约 0.0797px，无点超过 0.1px。
// 真实角度精度和安装外参仍需独立验收。
// 超出此半径就按“无目标”处理，让壳内走盲推
#define UNDIST_MAX_R   (1.59f)

// ---- 相机系 -> 头部系 旋转矩阵 R_cam2head ----
// 拆成两部分：名义轴置换（由 4.1/4.2 轴向定义直接推出，安装零误差也必须有）
//             × 安装角小误差（外参标定得到，当前未标定，先用单位阵）
// 名义轴置换：头部 x(前)=相机 z，头部 y(左)=-相机 x，头部 z(上)=-相机 y
// 即 d_head = (d_cam_z, -d_cam_x, -d_cam_y)
#define CAM_R00 (0.0f)    // 名义：0
#define CAM_R01 (0.0f)    // 名义：0
#define CAM_R02 (1.0f)    // 名义：1
#define CAM_R10 (-1.0f)   // 名义：-1
#define CAM_R11 (0.0f)    // 名义：0
#define CAM_R12 (0.0f)    // 名义：0
#define CAM_R20 (0.0f)    // 名义：0
#define CAM_R21 (-1.0f)   // 名义：-1
#define CAM_R22 (0.0f)    // 名义：0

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

// ---- IMU 参数（逐飞 IMU660RC / LSM6DSV16X，1000Hz HAODR）----
#define IMU_CALIB_SAMPLES   (100)     // 上电静止零偏校准采样点数（100 点约 0.1 秒）
#define IMU_DT_S            (0.001f)  // 1000Hz 采样周期（秒）
#define IMU_DELTA_MAX_LSB   (500)     // 单帧增量截断上限：±5°（0.01°/LSB 对应 ±500）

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
