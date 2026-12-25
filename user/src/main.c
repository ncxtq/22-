// 珠走玉盘 · 视觉主程序
// 这里只做“初始化 + 调度”，具体功能都在各模块里

#include "zf_common_headfile.h"   // 包含逐飞库总头文件
#include "camera.h"               // 取流 + 图像加工模块
#include "imu.h"                  // IMU 模块
#include "wireless.h"             // 无线发送模块
#include <string.h>               // memcpy 用，把原始帧拷进图传缓冲

#if DEBUG_VISUAL
// 图传拷贝缓冲：主循环把当前原始帧拷进来，再交给逐飞助手发送
// 为什么拷贝一份：库是双缓冲采图，直接发 mt9v03x_image 会在发送期间被下一帧覆盖，
// 拷贝后画面稳定不撕裂
static uint8 assistant_image[MT9V03X_H][MT9V03X_W];
#endif

// 主函数：程序从这里开始
int main(void)
{
    image_result_t img;      // 存放一帧图像的处理结果
    imu_delta_t imu;         // 存放一帧的 IMU 增量
    uint8 status = 0;        // 状态位，先默认 0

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

    // 配置图传图像信息：发原始灰度图（内容来自 assistant_image 拷贝缓冲）
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, assistant_image[0], MT9V03X_W, MT9V03X_H);

    // 标记点显示已关闭（质心点/光心点不再画在图像上）
    // 以后想恢复时，先声明 mark_x[2]、mark_y[2]，再按官方库的用法调用：
    // seekfree_assistant_camera_boundary_config(XY_BOUNDARY, 1, &mark_x[0], &mark_x[1], NULL, &mark_y[0], &mark_y[1], NULL);
#endif

    // 初始化摄像头（内部已含重试）
    camera_module_init();

    // 初始化 IMU
    imu_init();

    // 初始化无线发送
    wireless_init();

    // 打开内核可屏蔽中断总开关，使 CPU 可以响应已经配置好的中断
    // 注意：这里不负责配置具体外设；CSI 等外设的中断源和 NVIC 通道，
    // 仍由各自的驱动初始化函数配置和使能
    interrupt_global_enable(0);

    // 中断与主循环的分工：
    // 1、CSI 帧完成中断只做记录完成缓冲区、切换双缓冲、置完成标志等短操作，
    //    保证摄像头事件得到及时响应，不在中断里执行耗时图像算法
    // 2、主循环通过 camera_frame_ready() 发现新帧后，再执行二值化、连通域、
    //    质心和组帧等耗时处理，避免长时间占用中断、影响其他外设
    // 3、中断可能异步修改共享帧信息，因此图像指针、时间戳和完成标志，
    //    必须注意帧间对应关系与访问一致性
    //
    // 主循环：每来一帧就按流水线处理一遍
    while(1)
    {
        // 判断是否有一帧新图像采好
        if(camera_frame_ready())
        {
            // 1、加工图像：二值化、连通域、质心
            camera_process_image(camera_get_image(), &img);

#if DEBUG_VISUAL
            // 先把当前原始帧拷进图传缓冲，避免发送期间被库的双缓冲覆盖
            memcpy(assistant_image[0], camera_get_image()[0], MT9V03X_IMAGE_SIZE);

            // 调试：把本帧原始灰度图发给逐飞助手看
            // 115200 下发一帧约 2 秒，慢但能看；正式跑车记得把 DEBUG_VISUAL 关掉
            seekfree_assistant_camera_send();
#endif

            // 2、取走这段曝光区间的 IMU 增量
            imu_get_delta(&imu);

            // 3、组帧并发送
            wireless_send_frame(&img, &imu, status);

            // 4、本帧处理完，清标志等下一帧
            camera_frame_done();
        }
    }
}

