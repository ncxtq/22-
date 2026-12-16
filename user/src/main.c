// 珠走玉盘 · 视觉主程序
// 这里只做“初始化 + 调度”，具体功能都在各模块里

#include "zf_common_headfile.h"   // 包含逐飞库总头文件
#include "camera.h"               // 取流 + 图像加工模块
#include "imu.h"                  // IMU 模块
#include "wireless.h"             // 无线发送模块

// 主函数：程序从这里开始
int main(void)
{
    image_result_t img;      // 存放一帧图像的处理结果
    imu_delta_t imu;         // 存放一帧的 IMU 增量
    uint8 status = 0;        // 状态位，先默认 0

#if DEBUG_VISUAL
    uint8 mark_x[2] = {0};   // 标记点 x 坐标：0=目标质心，1=相机光心
    uint8 mark_y[2] = {0};   // 标记点 y 坐标
#endif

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

    // 配置图传图像信息：发二值图，188x120 灰度
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, binary_image[0], MT9V03X_W, MT9V03X_H);

    // 配置两个标记点：点0=目标质心，点1=相机光心，逐飞助手会画在图像上
    // 官方库里 dot_num 是“每条边界的点数”，boundary_num 是“边界条数”
    // 两个独立点 = 2 条边界、每条 1 个点，所以传 dot_num=1 并给两组坐标
    // 之前写成 1 条边界 2 个点，会被助手当成一条只有两个点的线，所以看不到点
    seekfree_assistant_camera_boundary_config(XY_BOUNDARY, 1, &mark_x[0], &mark_x[1], NULL, &mark_y[0], &mark_y[1], NULL);
#endif

    // 初始化摄像头（内部已含重试）
    camera_module_init();

    // 初始化 IMU
    imu_init();

    // 初始化无线发送
    wireless_init();

    // 打开全局中断，让 CSI、IMU 等中断生效
    interrupt_global_enable(0);

    // 主循环：每来一帧就按流水线处理一遍
    while(1)
    {
        // 判断是否有一帧新图像采好
        if(camera_frame_ready())
        {
            // 1、加工图像：二值化、连通域、质心
            camera_process_image(camera_get_image(), &img);

#if DEBUG_VISUAL
            // 更新标记点坐标：点0 是目标质心，点1 是相机光心
            // 无目标时质心是 0，点0 会落在左上角，看到就知道本帧没识别到
            mark_x[0] = (uint8)img.centroid_u;
            mark_y[0] = (uint8)img.centroid_v;
            mark_x[1] = (uint8)(CAM_CX + 0.5f);
            mark_y[1] = (uint8)(CAM_CY + 0.5f);

            // 调试：把本帧二值图发给逐飞助手看阈值/连通域效果
            // 如果觉得拖慢主循环，就把这里改成每 3~5 帧发一次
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

