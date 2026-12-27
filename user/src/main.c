// 珠走玉盘 · 视觉主程序
// 这里只做“初始化 + 调度”，具体功能都在各模块里

#include "zf_common_headfile.h"   // 包含逐飞库总头文件
#include "camera.h"               // 取流 + 图像加工模块
#include "imu.h"                  // IMU 模块
#include "wireless.h"             // 无线发送模块
#include <string.h>               // memcpy 用，把原始帧拷进独立工作缓冲

// 独立帧工作缓冲：主循环把当前帧拷出来再做图像处理和图传
// 作用：把可能受 DMA 影响的窗口压到 ~30us 拷贝期，拷贝完成后算法与图传期间绝不再被覆写；
//       同时替代原来的 assistant_image，不额外多占内存
static uint8 frame_image[MT9V03X_H][MT9V03X_W];

// 与当前 frame_image 配套的本帧时间戳（微秒），不加 static 方便在 Keil Watch 观察
uint32 main_frame_ts_us = 0;

// 主函数：程序从这里开始
int main(void)
{
    image_result_t img;      // 存放一帧图像的处理结果（目标数、方向、宽度、亮度）
    imu_delta_t imu;         // 存放一帧的 IMU 增量结果（Δρ/Δθ/Δψ 和加速度模值 ‖f‖）
    uint8  status = 0;       // 帧状态位（bit0 无目标 / bit1 IMU 异常 / bit2 过曝）
    uint32 last_seq = 0;     // 主循环上一次处理完的帧序号，用来判断有没有新帧到达
    uint32 seq_before = 0;   // 拷贝整帧图像前读到的帧序号
    uint32 seq_after = 0;    // 拷贝整帧图像后复核的帧序号（与 seq_before 一致说明期间未进新帧中断）
    uint32 frame_ts = 0;     // 拷贝过程中暂存的本帧微秒时间戳

    // 初始化系统时钟为 600MHz
    clock_init(SYSTEM_CLOCK_600M);

    // 初始化调试串口
    debug_init();

    // 等 300 毫秒，让外设上电稳定
    system_delay_ms(300);

#if DEBUG_VISUAL
    // 走调试串口（B12/B13 接 USB-TTL 转接板），和官方 E8_08 例程一样
    // 注意：115200 下 188x120 一帧约 2 秒，慢但能看，适合静态调参
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);

    // 配置图传图像信息：直接发私有工作缓冲 frame_image，不再多开一份 assistant_image
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, frame_image[0], MT9V03X_W, MT9V03X_H);

    // 标记点显示已关闭（质心点/光心点不再画在图像上）
    // 以后想恢复时，先声明 mark_x[2]、mark_y[2]，再按官方库的用法调用：
    // seekfree_assistant_camera_boundary_config(XY_BOUNDARY, 1, &mark_x[0], &mark_x[1], NULL, &mark_y[0], &mark_y[1], NULL);
#endif

    // 初始化摄像头（内部已含重试与 GPT1 微秒时钟启动）
    camera_module_init();

    // 初始化 IMU（1000Hz HAODR + 静止零偏校准 + Smart FIFO）
    imu_init();

    // 初始化无线发送
    wireless_init();

    // 打开内核可屏蔽中断总开关，使 CPU 可以响应已经配置好的中断
    interrupt_global_enable(0);

    // 主循环：靠帧序号变化检测新帧 -> 拷出独立帧与时间戳 -> 加工图像 -> 读 IMU -> 组帧发送
    while(1)
    {
        // 只要最新帧序号不等于上次已处理的帧序号，说明有新帧完成
        if(camera_get_frame_seq() != last_seq)
        {
            // 1、拷贝整帧图像与配套时间戳（受限于逐飞库双缓冲回调，不能算硬件级绝对零撕裂，
            //    但通过拷贝前后比对帧序号 + __DMB() 内存屏障，可把风险窗压缩到 ~30us 拷贝期，
            //    并保证拷贝期间若撞上 CSI 中断会自动重拷）
            do
            {
                seq_before = camera_get_frame_seq();                               // 拷贝前先读帧序号
                __DMB();                                                           // 内存屏障：防止后续读取被提前重排
                frame_ts = camera_get_timestamp_us();                              // 读该帧对应的时间戳
                memcpy(frame_image[0], camera_get_image()[0], MT9V03X_IMAGE_SIZE); // 整帧拷到私有缓冲
                __DMB();                                                           // 内存屏障：确保拷贝完再复核帧序号
                seq_after = camera_get_frame_seq();                                // 复核拷贝期间帧序号有无变化
            } while(seq_before != seq_after);

            last_seq = seq_after;           // 更新已处理帧序号（不靠清布尔标志，避免吞帧或重复帧）
            main_frame_ts_us = frame_ts;    // 锁存与 frame_image 配套的时间戳
            camera_frame_done();            // 顺手清一下逐飞库自带标志位，保持库状态整洁

            // 2、加工私有缓冲里的图像：二值化、连通域、质心、去畸变反投影
            camera_process_image((const uint8 (*)[MT9V03X_W])frame_image, &img);

#if DEBUG_VISUAL
            // 调试：把本帧原始灰度图发给逐飞助手看（frame_image 是私有缓冲，发送期间不会被覆写）
            // 115200 下发一帧约 2 秒，慢但能看；正式跑车记得把 DEBUG_VISUAL 关掉
            seekfree_assistant_camera_send();
#endif

            // 3、取走 IMU FIFO 里的陀螺增量和加速度模值
            imu_get_delta(&imu);

            // 4、组帧并发送
            wireless_send_frame(&img, &imu, status);
        }
    }
}
