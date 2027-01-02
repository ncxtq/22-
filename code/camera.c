// 珠走玉盘 · 取流 + 图像加工模块实现
// 只封装逐飞库的摄像头函数，不自己写驱动

#include "camera.h"
#include <math.h>   // 使用 sqrtf 和 fabsf

// 本帧完成时刻（微秒），由 CSI 中断直接打点写入，供无线帧时间戳使用
volatile uint32 camera_timestamp_us = 0;

// 相邻两帧的时间间隔（微秒），60fps 下正常约 16667，方便在 Keil Watch 观察帧率与抖动
volatile uint32 camera_frame_dt_us = 0;

// 有效帧序号计数器：每次 CSI 有效帧完成中断加 1，用于主循环判断新帧、避免吞帧与重复帧
volatile uint32 camera_frame_seq = 0;

// 初始化硬件微秒定时器 GPT1（75MHz / 75 = 1MHz，每跳 1 下 = 1 微秒）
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

    while(1)
    {
        if(mt9v03x_init() == 0)
        {
            break;
        }
        system_delay_ms(1000);
    }

    // 固定曝光时间，防止信标过曝，数值待现场调
    mt9v03x_set_exposure_time(250);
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
    mt9v03x_finish_flag = 0;
}

// 二值图缓冲（0=背景，255=亮斑），不加 static 方便在 Keil Watch 直接观察
uint8 binary_image[MT9V03X_H][MT9V03X_W];

// 连通域最多记录 64 个
#define MAX_BLOBS (64)

// 描述一个连通域的几何与亮度统计量
typedef struct
{
    uint16 area;      // 像素面积
    uint8  min_row;   // 包围盒最小行
    uint8  max_row;   // 包围盒最大行
    uint8  min_col;   // 包围盒最小列
    uint8  max_col;   // 包围盒最大列
    uint32 sum_u;     // Σ(灰度 * 列)，算质心 u 用
    uint32 sum_v;     // Σ(灰度 * 行)，算质心 v 用
    uint32 sum_i;     // Σ灰度，亮度加权分母
    uint8  peak;      // 峰值灰度
} blob_t;

// 连通域结果数组和数量，不加 static 方便在 Keil Watch 直接观察
blob_t blobs[MAX_BLOBS];
uint8  blob_count = 0;

// 访问标记图与 BFS 显式栈
static uint8  visited[MT9V03X_H][MT9V03X_W];
static uint16 stack[MT9V03X_H * MT9V03X_W];

// 对 ROI [ROI_TOP_ROW, 119] 从底向上二值化：大于阈值记 255，其余记 0
static void camera_binarize(const uint8 (*image)[MT9V03X_W])
{
    int16 row = 0;
    uint8 col = 0;

    for(row = MT9V03X_H - 1; row >= ROI_TOP_ROW; row--)
    {
        for(col = 0; col < MT9V03X_W; col++)
        {
            binary_image[row][col] = (image[row][col] > IMG_THRESHOLD) ? 255 : 0;
        }
    }
}

// 8 邻域连通域提取：在 ROI [ROI_TOP_ROW, 119] 内从底向上（119 -> 12）扫描，汇总每个光斑的统计量
static void camera_find_blobs(const uint8 (*image)[MT9V03X_W])
{
    int8  drow[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    int8  dcol[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    int16 row = 0;
    uint8 col = 0;
    uint8 k = 0;
    int16 top = -1;
    uint16 idx = 0;
    uint8 r = 0, c = 0;
    int16 nr = 0, nc = 0;
    blob_t *b = NULL;

    // 清空 ROI 区域的访问标记，重置连通域计数
    memset(&visited[ROI_TOP_ROW][0], 0, (MT9V03X_H - ROI_TOP_ROW) * MT9V03X_W);
    blob_count = 0;

    for(row = MT9V03X_H - 1; row >= ROI_TOP_ROW; row--)
    {
        for(col = 0; col < MT9V03X_W; col++)
        {
            if(binary_image[row][col] != 255 || visited[row][col] != 0)
            {
                continue;
            }
            if(blob_count >= MAX_BLOBS)
            {
                return;
            }

            b = &blobs[blob_count];
            blob_count++;

            b->area    = 0;
            b->min_row = (uint8)row;
            b->max_row = (uint8)row;
            b->min_col = col;
            b->max_col = col;
            b->sum_u   = 0;
            b->sum_v   = 0;
            b->sum_i   = 0;
            b->peak    = 0;

            top = 0;
            visited[row][col] = 1;
            stack[0] = (uint16)(row * MT9V03X_W + col);

            while(top >= 0)
            {
                idx = stack[top];
                top--;

                r = (uint8)(idx / MT9V03X_W);
                c = (uint8)(idx % MT9V03X_W);

                b->area++;
                if(r < b->min_row) b->min_row = r;
                if(r > b->max_row) b->max_row = r;
                if(c < b->min_col) b->min_col = c;
                if(c > b->max_col) b->max_col = c;

                b->sum_u += (uint32)image[r][c] * c;
                b->sum_v += (uint32)image[r][c] * r;
                b->sum_i += image[r][c];
                if(image[r][c] > b->peak) b->peak = image[r][c];

                // 遍历 8 邻域，行范围限制在 [ROI_TOP_ROW, 119]
                for(k = 0; k < 8; k++)
                {
                    nr = r + drow[k];
                    nc = c + dcol[k];
                    if(nr < ROI_TOP_ROW || nr >= MT9V03X_H || nc < 0 || nc >= MT9V03X_W)
                    {
                        continue;
                    }
                    if(binary_image[nr][nc] == 255 && visited[nr][nc] == 0)
                    {
                        visited[nr][nc] = 1;
                        top++;
                        stack[top] = (uint16)(nr * MT9V03X_W + nc);
                    }
                }
            }
        }
    }
}

// ============================================================
// 三态（LOST / DETECTING / TRACKING）+ 极简 CLIPPING 状态机
//   LOST      ：无目标，全图选优；命中进 DETECTING（本帧报 N=0）
//   DETECTING ：连续 2 帧在 28px 内确认，通过后进 TRACKING/CLIPPING 并对外输出
//   TRACKING  ：按门限 28*(miss+1) 跟踪，容错 miss<=2（丢帧期报 N=0），超限或底边>=114 回 LOST
//   CLIPPING  ：底边==119 进入，仅按横向 |du|<=35px 匹配（max_row>=110），<=115 回 TRACKING，丢失回 LOST
// ============================================================
cam_track_state_t cam_state = CAM_STATE_LOST;   // 当前状态（0=LOST 1=DETECTING 2=TRACKING 3=CLIPPING）
float cam_track_u = 0.0f;                       // 上次匹配目标质心 u（列）
float cam_track_v = 0.0f;                       // 上次匹配目标质心 v（行）
uint8 cam_track_max_row = 0;                    // 上次匹配目标底边行号
uint8 cam_confirm_count = 0;                    // DETECTING 连续确认帧数
uint8 cam_miss_count = 0;                       // TRACKING 连续丢帧次数

// 候选合法性过滤：检查面积、峰值亮度、大斑形状及去畸变有效半径 r²<=1.59²
// 通过返回 1 并输出亚像素质心 (*out_u, *out_v)；不通过返回 0
static uint8 blob_is_valid(const blob_t *b, uint16 max_area, float *out_u, float *out_v)
{
    float u, v, nx, ny;

    // 1、面积与峰值亮度过滤
    if(b->area < MIN_BLOB_AREA || b->area > max_area)
    {
        return 0;
    }
    if(b->peak < MIN_BLOB_BRIGHTNESS)
    {
        return 0;
    }

    // 2、大斑形状过滤（仅针对 area >= 80 且 max_row < 119 的光斑）
    if(b->area >= SHAPE_MIN_AREA && b->max_row < CLIP_ENTER_ROW)
    {
        uint16 bw = (uint16)(b->max_col - b->min_col) + 1;
        uint16 bh = (uint16)(b->max_row - b->min_row) + 1;
        float fill   = (float)b->area / (float)((uint32)bw * bh);
        float aspect = (float)bw / (float)bh;

        if(fill < BLOB_MIN_FILL_RATIO || aspect < BLOB_MIN_ASPECT || aspect > BLOB_MAX_ASPECT)
        {
            return 0;
        }
    }

    // 3、计算亮度加权亚像素质心，并校验去畸变有效半径 r² <= 1.59²
    u  = (float)b->sum_u / (float)b->sum_i;
    v  = (float)b->sum_v / (float)b->sum_i;
    nx = (u - CAM_CX) / CAM_FX;
    ny = (v - CAM_CY) / CAM_FY;
    if(nx * nx + ny * ny > UNDIST_MAX_R * UNDIST_MAX_R)
    {
        return 0;
    }

    *out_u = u;
    *out_v = v;
    return 1;
}

// LOST 冷启动选优：面积 4~6000，优先 peak >= 220，同档选面积最大（同面积选峰值更高）
static int16 find_best_cold_blob(float *out_u, float *out_v)
{
    int16  best = -1;
    uint8  best_high = 0;
    uint16 best_area = 0;
    uint8  best_peak = 0;
    uint8  i = 0;

    for(i = 0; i < blob_count; i++)
    {
        float u, v;
        uint8 is_high;

        if(!blob_is_valid(&blobs[i], MAX_BLOB_AREA_COLD, &u, &v))
        {
            continue;
        }

        is_high = (blobs[i].peak >= COLD_HIGH_PEAK) ? 1 : 0;

        if((best < 0) ||
           (is_high > best_high) ||
           (is_high == best_high && blobs[i].area > best_area) ||
           (is_high == best_high && blobs[i].area == best_area && blobs[i].peak > best_peak))
        {
            best      = i;
            best_high = is_high;
            best_area = blobs[i].area;
            best_peak = blobs[i].peak;
            *out_u    = u;
            *out_v    = v;
        }
    }
    return best;
}

// DETECTING / TRACKING 近距匹配：在 max_dist 像素范围内找离 (ref_u, ref_v) 最近的合法光斑
static int16 find_nearest_blob(float ref_u, float ref_v, float max_dist, float *out_u, float *out_v)
{
    int16 best = -1;
    float best_d2 = max_dist * max_dist;
    uint8 i = 0;

    for(i = 0; i < blob_count; i++)
    {
        float u, v, du, dv, d2;

        if(!blob_is_valid(&blobs[i], MAX_BLOB_AREA_TRACK, &u, &v))
        {
            continue;
        }

        du = u - ref_u;
        dv = v - ref_v;
        d2 = du * du + dv * dv;
        if(d2 <= best_d2)
        {
            best    = i;
            best_d2 = d2;
            *out_u  = u;
            *out_v  = v;
        }
    }
    return best;
}

// CLIPPING 横向匹配：筛选 max_row >= 110 且 |du| <= 35px 中横向最接近的合法光斑
static int16 find_clipping_blob(float ref_u, float *out_u, float *out_v)
{
    int16 best = -1;
    float best_du = CLIP_MAX_DU_PX;
    uint8 i = 0;

    for(i = 0; i < blob_count; i++)
    {
        float u, v, du;

        if(blobs[i].max_row < CLIP_MATCH_MIN_ROW)
        {
            continue;
        }
        if(!blob_is_valid(&blobs[i], MAX_BLOB_AREA_TRACK, &u, &v))
        {
            continue;
        }

        du = fabsf(u - ref_u);
        if(du <= best_du)
        {
            best    = i;
            best_du = du;
            *out_u  = u;
            *out_v  = v;
        }
    }
    return best;
}

// 整数开平方（向下取整），用于计算光斑等效宽度 √面积
static uint16 camera_isqrt(uint32 x)
{
    uint32 r = x;
    uint32 r_next = 0;

    if(x <= 1)
    {
        return (uint16)x;
    }

    while(1)
    {
        r_next = (r + x / r) / 2;
        if(r_next >= r)
        {
            break;
        }
        r = r_next;
    }
    return (uint16)r;
}

// 去畸变（8次迭代）-> 内参反投影 -> 乘 15° 俯角 R_cam2head -> 量化 int16
static void camera_project_direction(image_result_t *result)
{
    float x  = (result->centroid_u - CAM_CX) / CAM_FX;
    float y  = (result->centroid_v - CAM_CY) / CAM_FY;
    float xd = x;
    float yd = y;
    float r2, radial, tx, ty;
    float dcx, dcy, dcz, len;
    float hx, hy, hz;
    int i;

    for(i = 0; i < 8; i++)
    {
        r2     = xd * xd + yd * yd;
        radial = 1.0f + CAM_K1 * r2 + CAM_K2 * r2 * r2 + CAM_K3 * r2 * r2 * r2;
        tx     = 2.0f * CAM_P1 * xd * yd + CAM_P2 * (r2 + 2.0f * xd * xd);
        ty     = CAM_P1 * (r2 + 2.0f * yd * yd) + 2.0f * CAM_P2 * xd * yd;
        xd     = (x - tx) / radial;
        yd     = (y - ty) / radial;
    }

    dcx = xd;
    dcy = yd;
    dcz = 1.0f;
    len = sqrtf(dcx * dcx + dcy * dcy + dcz * dcz);
    dcx /= len;
    dcy /= len;
    dcz /= len;

    hx = CAM_R00 * dcx + CAM_R01 * dcy + CAM_R02 * dcz;
    hy = CAM_R10 * dcx + CAM_R11 * dcy + CAM_R12 * dcz;
    hz = CAM_R20 * dcx + CAM_R21 * dcy + CAM_R22 * dcz;

    result->dx = (int16)(hx * 32767.0f);
    result->dy = (int16)(hy * 32767.0f);
    result->dz = (int16)(hz * 32767.0f);
}

// 清空本帧视觉输出（对外报 N=0）
static void clear_target_result(image_result_t *result)
{
    result->target_count = 0;
    result->centroid_u   = 0.0f;
    result->centroid_v   = 0.0f;
    result->width        = 0;
    result->brightness   = 0;
    result->dx           = 0;
    result->dy           = 0;
    result->dz           = 0;
    result->is_clipping  = 0;
}

// 填入命中目标的质心、等效宽度、峰值亮度、截断标志，并解算方向向量
static void fill_target_result(const blob_t *b, float u, float v, uint8 is_clipping, image_result_t *result)
{
    result->target_count = 1;
    result->centroid_u   = u;
    result->centroid_v   = v;
    result->width        = camera_isqrt(b->area);
    result->brightness   = b->peak;
    result->is_clipping  = is_clipping;
    camera_project_direction(result);
}

// 冷启动搜索：找到候选则切到 DETECTING（confirm=1，本帧报 N=0），否则切回 LOST
static void try_cold_start(void)
{
    float u = 0.0f, v = 0.0f;
    int16 best = find_best_cold_blob(&u, &v);

    if(best >= 0)
    {
        cam_track_u       = u;
        cam_track_v       = v;
        cam_track_max_row = blobs[best].max_row;
        cam_confirm_count = 1;
        cam_miss_count    = 0;
        cam_state         = CAM_STATE_DETECTING;
    }
    else
    {
        cam_confirm_count = 0;
        cam_miss_count    = 0;
        cam_state         = CAM_STATE_LOST;
    }
}

// 加工一帧图像：ROI 二值化 -> 连通域提取 -> 状态机更新 -> 方向解算
void camera_process_image(const uint8 (*image)[MT9V03X_W], image_result_t *result)
{
    int16 best = -1;
    float u = 0.0f, v = 0.0f;

    camera_binarize(image);
    camera_find_blobs(image);
    clear_target_result(result);

    // ---- LOST：冷启动选优，命中进入 DETECTING（第 1 帧对外报 N=0）----
    if(cam_state == CAM_STATE_LOST)
    {
        try_cold_start();
    }

    // ---- DETECTING：第 2 帧近距确认（28px），确认达标后转 TRACKING/CLIPPING 并输出 ----
    else if(cam_state == CAM_STATE_DETECTING)
    {
        best = find_nearest_blob(cam_track_u, cam_track_v, TRACK_BASE_GATE_PX, &u, &v);
        if(best >= 0)
        {
            cam_track_u       = u;
            cam_track_v       = v;
            cam_track_max_row = blobs[best].max_row;
            cam_confirm_count++;
            cam_miss_count    = 0;

            if(cam_confirm_count >= LOCK_CONFIRM_FRAMES)
            {
                cam_state = (cam_track_max_row >= CLIP_ENTER_ROW) ? CAM_STATE_CLIPPING : CAM_STATE_TRACKING;
                fill_target_result(&blobs[best], u, v, (cam_state == CAM_STATE_CLIPPING) ? 1 : 0, result);
            }
        }
        else
        {
            // 未确认通过，回 LOST 并当帧重新冷启动（对外报 N=0）
            try_cold_start();
        }
    }

    // ---- TRACKING：按 28*(miss+1) 门限跟踪，触底进 CLIPPING，丢帧容错 miss<=2 ----
    else if(cam_state == CAM_STATE_TRACKING)
    {
        float gate = TRACK_BASE_GATE_PX * (float)(cam_miss_count + 1);
        best = find_nearest_blob(cam_track_u, cam_track_v, gate, &u, &v);
        if(best >= 0)
        {
            cam_track_u       = u;
            cam_track_v       = v;
            cam_track_max_row = blobs[best].max_row;
            cam_miss_count    = 0;

            if(cam_track_max_row >= CLIP_ENTER_ROW)
            {
                cam_state = CAM_STATE_CLIPPING;
            }
            fill_target_result(&blobs[best], u, v, (cam_state == CAM_STATE_CLIPPING) ? 1 : 0, result);
        }
        else
        {
            // 丢帧期对外报 N=0；miss>2 或底边>=114 立刻回 LOST 并当帧冷启动
            cam_miss_count++;
            if(cam_miss_count > TRACK_MAX_MISS || cam_track_max_row >= TRACK_BLIND_ROW)
            {
                try_cold_start();
            }
        }
    }

    // ---- CLIPPING：触底横向跟踪（|du|<=35px, max_row>=110），<=115 回 TRACKING，丢失回 LOST ----
    else
    {
        best = find_clipping_blob(cam_track_u, &u, &v);
        if(best >= 0)
        {
            cam_track_u       = u;
            cam_track_v       = v;
            cam_track_max_row = blobs[best].max_row;
            cam_miss_count    = 0;

            if(cam_track_max_row <= CLIP_EXIT_ROW)
            {
                cam_state = CAM_STATE_TRACKING;
            }
            fill_target_result(&blobs[best], u, v, (cam_state == CAM_STATE_CLIPPING) ? 1 : 0, result);
        }
        else
        {
            // 触底丢目标：直接回 LOST 并当帧冷启动（对外报 N=0）
            try_cold_start();
        }
    }
}
