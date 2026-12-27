// 珠走玉盘 · 取流 + 图像加工模块实现
// 只封装逐飞库的摄像头函数，不自己写驱动

#include "camera.h"
#include <math.h>   // 归一化向量要用 sqrtf，RT1064 带硬件 FPU，开销很小

// 本帧完成时刻（微秒），由 CSI 中断直接打点写入，供无线帧时间戳使用
volatile uint32 camera_timestamp_us = 0;

// 相邻两帧的时间间隔（微秒），60fps 下正常约 16667，方便在 Keil Watch 观察帧率与抖动
volatile uint32 camera_frame_dt_us = 0;

// 有效帧序号计数器：每次 CSI 有效帧完成中断加 1，用于主循环判断新帧、避免吞帧与重复帧
volatile uint32 camera_frame_seq = 0;

// 初始化硬件微秒定时器 GPT1（75MHz / 75 = 1MHz，每跳 1 下 = 1 微秒）
// 32 位计数器约 71.5 分钟自然回绕一次，替代会每 7.16 秒突跳的 DWT->CYCCNT/600
static void timing_init(void)
{
    timer_init(GPT_TIM_1, TIMER_US);   // 初始化 GPT1 为 1 微秒计时模式
    GPT1->CR |= GPT_CR_FRR_MASK;       // 设为自由运行模式，计满 0xFFFFFFFF 后自动从 0 继续
    timer_start(GPT_TIM_1);            // 启动计时
}

// 读取当前系统微秒时刻（全工程统一时钟源）
uint32 camera_get_now_us(void)
{
    return timer_get(GPT_TIM_1);
}

// 读取当前有效帧序号计数器
uint32 camera_get_frame_seq(void)
{
    return camera_frame_seq;
}

// CSI 帧完成中断调用：在整帧 DMA 搬完瞬间打时间戳、算帧间隔、再递增帧序号
void camera_on_frame_irq(void)
{
    uint32 now = timer_get(GPT_TIM_1);              // 读当前微秒计数
    camera_frame_dt_us = now - camera_timestamp_us; // 无符号相减，自动兼容 32 位自然回绕
    camera_timestamp_us = now;                      // 保存本帧时间戳
    __DMB();                                        // 内存屏障：保证时间戳先写完，再更新帧序号
    camera_frame_seq++;                             // 帧序号加 1，通知主循环有新帧到达
}

// 摄像头初始化，内部循环重试直到成功
uint8 camera_module_init(void)
{
    timing_init();   // 启动 GPT1 硬件微秒时钟

    // 反复尝试初始化，直到库返回成功
    while(1)
    {
        // 调用逐飞库初始化总钻风摄像头，0 表示成功
        if(mt9v03x_init() == 0)
        {
            // 初始化成功，跳出循环
            break;
        }

        // 失败就等 1 秒再重试
        system_delay_ms(1000);
    }

    // 固定曝光时间，防止信标过曝，数值待现场调
    mt9v03x_set_exposure_time(250);

    // 返回成功
    return 0;
}

// 判断是否有一帧新图像采好
uint8 camera_frame_ready(void)
{
    if(mt9v03x_finish_flag == 1)
    {
        return 1;
    }
    return 0;
}

// 返回最新一帧图像的首地址
uint8 (*camera_get_image(void))[MT9V03X_W]
{
    // 库已经把最新完成帧放进这个数组，直接交给上层使用
    return mt9v03x_image;
}

// 读取最近一帧完成时刻的时间戳（微秒）
uint32 camera_get_timestamp_us(void)
{
    return camera_timestamp_us;
}

// 本帧处理完，清标志等下一帧
void camera_frame_done(void)
{
    // 清掉完成标志，库才会开始等下一帧
    mt9v03x_finish_flag = 0;
}

// 二值图缓冲，存 188x120 个 0/255，后面的连通域直接用它
// 0 表示背景（黑），255 表示亮斑（白），每像素占 1 字节，一共 22560 字节
// 不加 static，是为了在 Keil 的 Watch 窗口直接输 binary_image 就能看
uint8 binary_image[MT9V03X_H][MT9V03X_W];

// 连通域最多记录 64 个，超出就丢弃（正常场景远用不满）
#define MAX_BLOBS (64)

// 描述一个连通域（一块连在一起的亮斑）
typedef struct
{
    uint16 area;      // 面积：这块亮斑一共有多少个像素
    uint8  min_row;   // 包围盒最小行（最上面）
    uint8  max_row;   // 包围盒最大行（最下面）
    uint8  min_col;   // 包围盒最小列（最左边）
    uint8  max_col;   // 包围盒最大列（最右边）
    uint32 sum_u;     // Σ(灰度 * 列)，第 6 步算质心 u 用
    uint32 sum_v;     // Σ(灰度 * 行)，第 6 步算质心 v 用
    uint32 sum_i;     // Σ灰度，第 6 步做亮度加权用
    uint8  peak;      // 峰值灰度：这块亮斑里最亮的那个像素
                      // 为什么加它：第 5 步过滤和第 6 步输出都用峰值而不是平均灰度，
                      // 峰值更能区分接近饱和的真信标和更暗的反光斑
} blob_t;

// 连通域结果数组和数量，不加 static，方便在 Keil 里直接看
blob_t blobs[MAX_BLOBS];
uint8  blob_count = 0;

// 访问标记图：1 表示这个点已经归进某个连通域了，0 表示还没处理
static uint8 visited[MT9V03X_H][MT9V03X_W];

// 显式栈：BFS 遍历连通域用，存的是像素的线性索引（行 * 188 + 列）
static uint16 stack[MT9V03X_H * MT9V03X_W];

// 把灰度图二值化：灰度大于阈值的点记为 255，其余记为 0
static void camera_binarize(const uint8 (*image)[MT9V03X_W])
{
    uint8 row = 0;     // 行号，对应图像的 v 方向（上到下）
    uint8 col = 0;     // 列号，对应图像的 u 方向（左到右）

    // 外层循环：一行一行往下扫
    for(row = 0; row < MT9V03X_H; row++)
    {
        // 内层循环：在当前行里从左往右扫
        for(col = 0; col < MT9V03X_W; col++)
        {
            // 判断当前点是否比阈值亮
            if(image[row][col] > IMG_THRESHOLD)
            {
                // 比阈值亮，二值图记为 255（白）
                binary_image[row][col] = 255;
            }
            else
            {
                // 不比阈值亮，二值图记为 0（黑）
                binary_image[row][col] = 0;
            }
        }
    }
}

// 8 邻域连通域：把二值图里连成一片的亮像素聚成一个连通域
static void camera_find_blobs(const uint8 (*image)[MT9V03X_W])
{
    int8 drow[8] = {-1, -1, -1, 0, 0, 1, 1, 1};   // 8 个邻居的行偏移
    int8 dcol[8] = {-1, 0, 1, -1, 1, -1, 0, 1};   // 8 个邻居的列偏移
    uint8 row = 0;      // 当前扫描的行
    uint8 col = 0;      // 当前扫描的列
    uint8 k = 0;        // 遍历 8 个方向的计数器
    int16 top = -1;     // 栈顶下标，-1 表示栈是空的
    uint16 idx = 0;     // 从栈里弹出来的像素线性索引
    uint8 r = 0;        // 当前处理的像素行
    uint8 c = 0;        // 当前处理的像素列
    int16 nr = 0;       // 邻居的行，用 int16 是为了能存负值
    int16 nc = 0;       // 邻居的列，用 int16 是为了能存负值
    blob_t *b = NULL;   // 指向当前正在统计的连通域

    // 先把访问标记图全部清 0
    for(row = 0; row < MT9V03X_H; row++)
    {
        // 一列一列清
        for(col = 0; col < MT9V03X_W; col++)
        {
            visited[row][col] = 0;
        }
    }

    // 连通域数量从 0 开始数
    blob_count = 0;

    // 外层循环：一行一行往下扫
    for(row = 0; row < MT9V03X_H; row++)
    {
        // 内层循环：在当前行里从左往右扫
        for(col = 0; col < MT9V03X_W; col++)
        {
            // 不是亮斑，或者已经访问过，就跳过
            if(binary_image[row][col] != 255 || visited[row][col] != 0)
            {
                continue;
            }

            // 连通域数量达到上限就不再新增，直接结束
            if(blob_count >= MAX_BLOBS)
            {
                return;
            }

            // 把当前连通域的结果写到数组里
            b = &blobs[blob_count];

            // 连通域数量加一
            blob_count++;

            // 初始化这个连通域的统计量
            b->area = 0;
            b->min_row = row;
            b->max_row = row;
            b->min_col = col;
            b->max_col = col;
            b->sum_u = 0;
            b->sum_v = 0;
            b->sum_i = 0;
            b->peak = 0;

            // 栈先清空，准备从种子点开始遍历
            top = -1;

            // 标记种子点已访问
            visited[row][col] = 1;

            // 种子点换算成线性索引后入栈
            top++;
            stack[top] = (uint16)(row * MT9V03X_W + col);

            // 只要栈里还有像素，就一直遍历
            while(top >= 0)
            {
                // 弹出一个像素
                idx = stack[top];
                top--;

                // 从线性索引还原出行和列
                r = idx / MT9V03X_W;
                c = idx % MT9V03X_W;

                // 面积加一
                b->area++;

                // 更新包围盒的四条边
                if(r < b->min_row)
                {
                    b->min_row = r;
                }
                if(r > b->max_row)
                {
                    b->max_row = r;
                }
                if(c < b->min_col)
                {
                    b->min_col = c;
                }
                if(c > b->max_col)
                {
                    b->max_col = c;
                }

                // 累加亮度加权质心要用的三个量
                b->sum_u += (uint32)image[r][c] * c;
                b->sum_v += (uint32)image[r][c] * r;
                b->sum_i += image[r][c];

                // 顺带记录峰值：当前像素更亮就更新，遍历完就是这块的最大灰度
                if(image[r][c] > b->peak)
                {
                    b->peak = image[r][c];
                }

                // 检查这个点的 8 个邻居
                for(k = 0; k < 8; k++)
                {
                    // 算出邻居的行和列
                    nr = r + drow[k];
                    nc = c + dcol[k];

                    // 邻居越界就跳过
                    if(nr < 0 || nr >= MT9V03X_H || nc < 0 || nc >= MT9V03X_W)
                    {
                        continue;
                    }

                    // 邻居是亮斑且没访问过，就收进来
                    if(binary_image[nr][nc] == 255 && visited[nr][nc] == 0)
                    {
                        // 标记已访问
                        visited[nr][nc] = 1;

                        // 邻居入栈，等待处理
                        top++;
                        stack[top] = (uint16)(nr * MT9V03X_W + nc);
                    }
                }
            }
        }
    }
}

// ============================================================
// 第二版预留：最近帧锁定 + 连续 N 帧确认（当前未启用）
// 升级思路：面积/亮度初筛 -> 距离上一帧质心最近者优先 -> 连续 N 帧确认
// 将来只在这里加逻辑，下面这些变量直接可用，不推翻 blobs 结构
// ============================================================

// 上一帧选中目标的质心（第 6 步算完质心后存进来，供下一帧筛选用）
float last_centroid_u = 0.0f;   // 上一帧质心 u（列方向）
float last_centroid_v = 0.0f;   // 上一帧质心 v（行方向）

// 上一帧是否有有效目标：1 有、0 没有，冷启动和盲区回来时靠它回退
uint8 last_target_valid = 0;

// 当前候选连续被确认的帧数，达到 LOCK_CONFIRM_FRAMES 就算锁定
uint8 confirm_count = 0;

// 面积/亮度初筛，再从候选中按“面积最大、面积相同比亮度”选唯一
// 返回选中的连通域下标，没有候选就返回 -1
static int16 camera_filter_blobs(void)
{
    int16 best = -1;          // 当前最优连通域的下标，-1 表示还没有
    uint8 i = 0;              // 遍历连通域的下标
    uint32 best_area = 0;     // 当前最优连通域的面积
    uint8 best_peak = 0;      // 当前最优连通域的峰值灰度
    uint8 peak = 0;           // 正在检查的这个连通域的峰值灰度

    // 逐个检查所有连通域
    for(i = 0; i < blob_count; i++)
    {
        // 面积不在合理区间就跳过：太小是噪点，太大是整片反光
        if(blobs[i].area < MIN_BLOB_AREA || blobs[i].area > MAX_BLOB_AREA)
        {
            continue;
        }

        // 取这个连通域的峰值灰度
        peak = blobs[i].peak;

        // 峰值不够亮，说明是暗的反光斑，跳过
        // 不用平均灰度的原因：均值会被光斑边缘的暗像素拉低，还随光斑大小漂
        if(peak < MIN_BLOB_BRIGHTNESS)
        {
            continue;
        }

        // 还没有候选，或者这个目标面积更大，就换成它
        if((best < 0) || (blobs[i].area > best_area))
        {
            best = i;
            best_area = blobs[i].area;
            best_peak = peak;
        }
        // 面积一样大时，比峰值亮度，峰值高的胜出
        else if((blobs[i].area == best_area) && (peak > best_peak))
        {
            best = i;
            best_peak = peak;
        }
    }

    // 返回最佳下标，没有候选就是 -1
    return best;
}

// 整数开平方：返回 x 的平方根（向下取整）
// 为什么自己写、不用 math.h 的 sqrtf：避免引入浮点数学库，链接更省事；
// area 最大只有 22560，开出来也就 0~150，牛顿迭代几次就收敛
static uint16 camera_isqrt(uint32 x)
{
    uint32 r = 0;       // 当前估计的平方根
    uint32 r_next = 0;  // 下一次迭代的估计值

    // 0 和 1 直接返回，避免下面出现除 0
    if(x <= 1)
    {
        return (uint16)x;
    }

    // 初始估计取 x，足够大，不会低估
    r = x;

    // 反复用牛顿迭代逼近，直到不再变小
    while(1)
    {
        // 牛顿迭代公式：新估计 = (旧估计 + x / 旧估计) / 2
        r_next = (r + x / r) / 2;

        // 新值不再比旧值小，说明已经收敛
        if(r_next >= r)
        {
            break;
        }

        // 更新估计值，继续迭代
        r = r_next;
    }

    // 返回结果
    return (uint16)r;
}

// 第 7、8 步：质心 -> 去畸变 -> 内参反投影 -> 乘 R_cam2head -> 量化 int16
// 结果写进 result 的 dx/dy/dz，供 wireless 模块组帧
// 返回 1 表示解算成功，返回 0 表示质心超出有效半径、方向不可信
static uint8 camera_project_direction(image_result_t *result)
{
    float u = result->centroid_u;   // 质心 u（像素）
    float v = result->centroid_v;   // 质心 v（像素）
    float x = 0.0f;     // 带畸变的归一化坐标 x
    float y = 0.0f;     // 带畸变的归一化坐标 y
    float xd = 0.0f;    // 迭代中估计的理想坐标 x
    float yd = 0.0f;    // 迭代中估计的理想坐标 y
    float r2 = 0.0f;    // 点到光轴中心的距离平方
    float radial = 0.0f;// 径向畸变系数
    float tx = 0.0f;    // 切向畸变在 x 方向的分量
    float ty = 0.0f;    // 切向畸变在 y 方向的分量
    float dcx = 0.0f;   // d_cam 的 x
    float dcy = 0.0f;   // d_cam 的 y
    float dcz = 0.0f;   // d_cam 的 z
    float len = 0.0f;   // 向量长度，用于归一化
    float hx = 0.0f;    // d_head 的 x
    float hy = 0.0f;    // d_head 的 y
    float hz = 0.0f;    // d_head 的 z
    int i = 0;          // 迭代计数器

    // 第 7 步第一步：像素坐标 -> 带畸变的归一化坐标（移光心、除焦距）
    x = (u - CAM_CX) / CAM_FX;
    y = (v - CAM_CY) / CAM_FY;

    // 保护：检查质心离光心的归一化半径，超出有效区就不信任去畸变模型
    // 理由见 app.h：只信任已完成数值复核的半径范围，超半径目标不参与解算
    r2 = x * x + y * y;
    if(r2 > UNDIST_MAX_R * UNDIST_MAX_R)
    {
        // 方向不可信：清掉输出并返回失败，调用方会按“无目标”处理
        result->dx = 0;
        result->dy = 0;
        result->dz = 0;
        return 0;
    }

    // 去畸变用不动点迭代：先假设理想坐标等于观测坐标
    xd = x;
    yd = y;

    // 迭代 8 次：r 超过 1.2 后 5 次还没收敛完，8 次能在有效区内收敛
    for(i = 0; i < 8; i++)
    {
        // 到光轴中心的距离平方
        r2 = xd * xd + yd * yd;

        // 径向畸变系数，k3 很小但保留，边缘反解略准一点
        radial = 1.0f + CAM_K1 * r2 + CAM_K2 * r2 * r2 + CAM_K3 * r2 * r2 * r2;

        // 切向畸变分量
        tx = 2.0f * CAM_P1 * xd * yd + CAM_P2 * (r2 + 2.0f * xd * xd);
        ty = CAM_P1 * (r2 + 2.0f * yd * yd) + 2.0f * CAM_P2 * xd * yd;

        // 反解正向畸变模型，得到更接近真实的理想坐标
        xd = (x - tx) / radial;
        yd = (y - ty) / radial;
    }

    // 内参反投影成单位方向向量 d_cam = normalize(xd, yd, 1)
    dcx = xd;
    dcy = yd;
    dcz = 1.0f;
    len = sqrtf(dcx * dcx + dcy * dcy + dcz * dcz);
    dcx = dcx / len;
    dcy = dcy / len;
    dcz = dcz / len;

    // 第 8 步：乘 R_cam2head 得到头部系方向
    // 当前 R 只含名义轴置换（前=光轴、左=-右、上=-下），安装角待外参标定后叠加
    hx = CAM_R00 * dcx + CAM_R01 * dcy + CAM_R02 * dcz;
    hy = CAM_R10 * dcx + CAM_R11 * dcy + CAM_R12 * dcz;
    hz = CAM_R20 * dcx + CAM_R21 * dcy + CAM_R22 * dcz;

    // 量化成 int16：分量（-1~1）乘 32767 后截断，误差小于 1 LSB 可忽略
    result->dx = (int16)(hx * 32767.0f);
    result->dy = (int16)(hy * 32767.0f);
    result->dz = (int16)(hz * 32767.0f);

    // 解算成功
    return 1;
}

// 加工一帧图像
void camera_process_image(const uint8 (*image)[MT9V03X_W], image_result_t *result)
{
    int16 best_blob = -1;   // 第 5 步选中的连通域下标，-1 表示无目标

    // 第3步：固定阈值二值化，结果存进 binary_image
    camera_binarize(image);

    // 第4步：8 邻域连通域，结果存进 blobs 和 blob_count
    camera_find_blobs(image);

    // 第5步：面积/亮度初筛，面积最大者选唯一（第一版）
    //       第二版再升级为“最近帧锁定 + 连续 N 帧确认”，见上方预留区
    best_blob = camera_filter_blobs();

    // 第 5、6 步合并：根据筛选结果填完整的目标信息
    if(best_blob >= 0)
    {
        blob_t *p = &blobs[best_blob];   // 指向选中的那个连通域

        // 有目标，数量填 1
        result->target_count = 1;

        // 第 6 步：亮度加权质心，结果是亚像素的 float，单位是像素
        // 为什么要转 float：sum_u/sum_i 是带小数的坐标，直接整数除会丢掉精度
        result->centroid_u = (float)p->sum_u / (float)p->sum_i;
        result->centroid_v = (float)p->sum_v / (float)p->sum_i;

        // 宽度用等效直径 = √面积
        // 为什么不用包围盒宽：包围盒对光斑倾斜、拖尾、相机旋转都敏感，
        // √面积只跟像素数有关，做远近分档更稳定
        result->width = camera_isqrt(p->area);

        // 亮度用峰值，见 blob_t 里 peak 字段的说明
        result->brightness = p->peak;

        // 第 7、8 步：去畸变、反投影、乘 R、量化，写进 result 的 dx/dy/dz
        // 返回 0 表示质心超出有效半径，方向不可信，整帧按无目标处理
        if(camera_project_direction(result) == 0)
        {
            // 超出保护半径：整帧按无目标处理，壳内会走盲推
            result->target_count = 0;
            result->centroid_u = 0.0f;
            result->centroid_v = 0.0f;
            result->width = 0;
            result->brightness = 0;

            // 无效目标不更新最近帧状态，第二版冷启动时也不会拿它当参考
            last_target_valid = 0;
            confirm_count = 0;
        }
        else
        {
            // 方向可信，把本帧质心存进预留区，第二版“最近帧锁定”直接读这里
            last_centroid_u = result->centroid_u;
            last_centroid_v = result->centroid_v;
            last_target_valid = 1;
        }
    }
    else
    {
        // 没有目标，数量填 0
        result->target_count = 0;

        // 没有目标，质心、宽度、亮度全部清 0
        result->centroid_u = 0.0f;
        result->centroid_v = 0.0f;
        result->width = 0;
        result->brightness = 0;
        result->dx = 0;
        result->dy = 0;
        result->dz = 0;

        // 上一帧有效标志清 0，确认计数也清 0，供第二版冷启动判断
        last_target_valid = 0;
        confirm_count = 0;
    }
}
