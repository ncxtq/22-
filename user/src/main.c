// 珠走玉盘 · 视觉主程序
// 只做外设初始化与主循环调度，具体算法在各模块中实现

#include "zf_common_headfile.h"   // 逐飞库总头文件
#include "camera.h"               // 取流 + 时间基准 + 视觉状态机
#include "imu.h"                  // IMU 1000Hz FIFO 增量模块
#include "wireless.h"             // 29 字节组帧发送模块
#include <string.h>               // memcpy 拷贝私有帧缓冲

// 独立帧工作缓冲：保存拷出的整帧灰度图，供图像处理和调试图传共用
static uint8 frame_image[MT9V03X_H][MT9V03X_W];

// 与当前 frame_image 配套的本帧时间戳（微秒），不加 static 方便在 Keil Watch 观察
uint32 main_frame_ts_us = 0;

int main(void)
{
    image_result_t img;      // 存放一帧图像的视觉处理结果
    imu_delta_t imu;         // 存放一帧的 IMU 增量与加速度模值
    uint8  imu_err = 0;      // imu_get_delta 返回值：0 正常，非 0 异常或超限截断
    uint8  status = 0;       // 29 字节帧状态位
    uint32 last_seq = 0;     // 上一次已处理的帧序号
    uint32 seq_before = 0;   // 拷帧前读取的帧序号
    uint32 seq_after = 0;    // 拷帧后复核的帧序号
    uint32 frame_ts = 0;     // 拷帧过程中暂存的时间戳

    // 初始化 600MHz 系统时钟与调试串口，等待外设上电稳定
    clock_init(SYSTEM_CLOCK_600M);
    debug_init();
    system_delay_ms(300);

#if DEBUG_VISUAL
    // 调试图传：通过调试串口发送 frame_image 原始灰度图到逐飞助手（正式跑车须置 0）
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, frame_image[0], MT9V03X_W, MT9V03X_H);
#endif

    // 初始化摄像头、IMU 与无线模块
    camera_module_init();
    imu_init();
    wireless_init();

    // 打开全局可屏蔽中断开关
    interrupt_global_enable(0);

    // 主循环：检测新帧 -> 拷帧与时间戳 -> 读 IMU -> 图像处理 -> 组装状态位 -> 组帧 -> 调试图传
    while(1)
    {
        if(camera_get_frame_seq() != last_seq)
        {
            // 1、通过帧序号前后比对 + 内存屏障，拷出整帧图像与配套时间戳
            do
            {
                seq_before = camera_get_frame_seq();
                __DMB();
                frame_ts = camera_get_timestamp_us();
                memcpy(frame_image[0], camera_get_image()[0], MT9V03X_IMAGE_SIZE);
                __DMB();
                seq_after = camera_get_frame_seq();
            } while(seq_before != seq_after);

            last_seq = seq_after;
            main_frame_ts_us = frame_ts;
            camera_frame_done();

            // 2、拷帧后立刻取走 IMU FIFO 陀螺增量和加速度模值
            imu_err = imu_get_delta(&imu);

            // 3、加工私有缓冲中的图像（ROI 二值化、连通域、状态机跟踪、方向解算）
            camera_process_image((const uint8 (*)[MT9V03X_W])frame_image, &img);

            // 4、组装状态位（bit2 过曝判据本轮暂缓，待下一轮拍板）
            status = 0;
            if(img.target_count == 0)
            {
                status |= STATUS_NO_TARGET;
            }
            if(imu_err != 0)
            {
                status |= STATUS_IMU_FAIL;
            }
            if(img.is_clipping != 0)
            {
                status |= STATUS_CLIPPING;
            }

            // 5、传入本帧配套时间戳、视觉结果、IMU 增量与状态位，组装 29 字节帧
            wireless_send_frame(main_frame_ts_us, &img, &imu, status);

#if DEBUG_VISUAL
            // 6、调试图传：把私有缓冲 frame_image 发给逐飞助手（会阻塞主循环，正式跑车关掉）
            seekfree_assistant_camera_send();
#endif
        }
    }
}
