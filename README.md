# 珠走玉盘 · 视觉端工程

第 22 届全国大学生智能汽车竞赛「珠走玉盘」组 · 视觉端开发记录。

球形机器人：透明球壳内为滚动驱动主体（壳内主控），顶部磁吸头部安装摄像头 + IMU（逐飞 IMU660RC / ST LSM6DSV16X），
负责识别 850nm 红外信标，并把视线方向与帧间 IMU 增量整理成 29 字节帧，以 60Hz 通过无线单向发送给壳内主控。

## 目录结构

- `user/`：主程序 `main.c` 与中断 `isr.c`
- `code/`：`camera`（取流 + 时间基准 + 帧序号 + 视觉状态机）、`imu`（IMU660RC 1000Hz + 校准 + FIFO 积分）、`wireless`（29 字节组帧发送）、`app`（公共配置与标定参数）
- `backup/`：逐飞库例程原始文件备份
- `mdk/`、`iar/`：Keil MDK / IAR 工程文件

## 整体数据流

```text
[时间基准]
  GPT_TIM_1 (1MHz 硬件自由运行定时器，1us/tick，71.5min 自然回绕)
        │
        ▼
[采集与帧同步 · 60fps]
  MT9V034 (188x120, 850nm 滤光片)
    └─► CSI DMA 双缓冲 ──► CSI_IRQHandler
                             ├─► 写时间戳 camera_timestamp_us / 帧间隔 camera_frame_dt_us
                             └─► __DMB() ──► 递增帧序号 camera_frame_seq++
                                    │
                                    ▼ (主循环检测 camera_get_frame_seq() != last_seq)
  seqlock 拷贝 (seq_before == seq_after + __DMB()) ──► 私有缓冲 frame_image + 配套时间戳 main_frame_ts_us
        │
        ├─► [紧贴拷帧立刻读 IMU · 1000Hz]
        │     逐飞 IMU660RC (LSM6DSV16X, SPI4: C23/C22/C21/C20)
        │       ├─► 陀螺 1000Hz HAODR (回读校验) ──► 上电判静零偏校准 (均值<=5°/s 且 峰峰值<=3°/s)
        │       │     └─► Smart FIFO (Stream 模式，512 条，回读校验；断线0xFF/溢出0x48/积压>100保护)
        │       │           ├─► [待接入硬件飞线] 相机 VSY -> INT2 硬件 DEN 打标切分
        │       │           └─► 读空 FIFO -> 去零偏 -> 乘 IMU_R 映射至头部 FLU 系 -> 积分得 Δρ/Δθ/Δψ
        │       │               -> 0.01°/LSB 量化 + ±15°(±1500 LSB) 截断
        │       └─► 加速度 1000Hz HAODR + LPF2 ──► 每帧读一次 -> 算三轴模值 ‖f‖ (1 mg/LSB)
        │
        └─► [视觉处理与状态机]
              ROI [12, 119] 从底向上(119→12)二值化 & 8 邻域连通域 (blobs[64])
                ──► 公共合法性过滤：面积(冷启动 4~6000 / 跟踪 4~10000)、peak>=180、
                    完整大斑(area>=80 & max_row<119)形状过滤(填充率>=0.45, 长宽比 0.4~4.5)、
                    前置去畸变有效半径 r²<=1.59²
                ──► 三态(LOST / DETECTING / TRACKING) + 极简 CLIPPING 状态机
                      · LOST      : 优先 peak>=220 再选面积最大 -> 进 DETECTING (本帧 N=0)
                      · DETECTING : 连续 2 帧、门限 28px 确认 -> 进 TRACKING / CLIPPING
                      · TRACKING  : 门限 28*(miss+1)，容错 miss<=2 (丢帧期 N=0)；
                                    miss>2 或底边>=114 回 LOST 并当帧冷启动；底边==119 进 CLIPPING
                      · CLIPPING  : 横向 |du|<=35px (max_row>=110)，<=115 防抖回 TRACKING，丢目标回 LOST
                ──► 去畸变(8次迭代) + 内参反投影 -> 乘 15°名义俯角 R_cam2head -> int16 量化 (dx,dy,dz)
        │
        ▼
[组装状态位 & 29 字节组帧 -> wireless_tx_frame[29]]
  status: bit0 NO_TARGET | bit1 IMU_FAIL | bit2 OVEREXP(暂缓) | bit3 CLIPPING
  帧头(2) | 帧号(2) | main_frame_ts_us(4) | 目标数(1) | dx/dy/dz(6) | 宽度(2) | 亮度(1)
  | Δρ/Δθ/Δψ(6) | ‖f‖(2) | 状态位(1) | CRC16-CCITT-FALSE(2)
    └─► [待接入无线硬件] 无线串口单向发送给壳内主控
    └─► (可选) DEBUG_VISUAL=1 时最后通过调试串口发 frame_image 给逐飞助手
```

## 近期开发步骤（2026-12-26 ~ 2027-01-02）

1. **微秒时钟 + CSI 中断打点（2026-12-26）**：
   - 将 `camera.c` 中会每 7.16 秒非自然回绕的 `DWT->CYCCNT / 600` 替换为 RT1064 硬件定时器 `GPT_TIM_1`（75MHz/75 = 精确 1µs，自由运行模式）。
   - 将帧时间戳打点移入 `isr.c` 的 `CSI_IRQHandler()`，仅在单缓冲 DMA 完成时记录 `camera_timestamp_us` 并更新帧间隔 `camera_frame_dt_us`（60fps 下约 `16667 µs`）。
2. **IMU660RC 1000Hz + 校准 + Smart FIFO 及帧序号加固（2026-12-26 ~ 2026-12-27）**：
   - `code/imu.c`：复用逐飞 `imu660rc_init(IMU660RC_QUARTERNION_DISABLE)`（最多重试 3 次），切到 **HAODR Set 1 精确 1000Hz** 并回读校验 `HAODR_CFG`/`CTRL2`/`FIFO_CTRL4`；上电静止零偏校准（100 点，最多 3 轮，要求均值 ≤ 5°/s 且峰峰值 ≤ 3°/s，未通过时保持 0 零偏降级运行不锁死 IMU，新增观察变量 `imu_calib_ok`）；开启仅陀螺 1000Hz 的 Stream 模式 Smart FIFO，增加 SPI 断线全 `0xFF` 拦截与溢出(`0x48`)/积压(`>100`)清空保护。
   - `code/camera.h/.c` + `user/src/main.c`：新增全局递增帧序号 `camera_frame_seq`（`__DMB()` 屏障保证先写时间戳再增序号），主循环通过 `last_seq` 判新帧并以 `seq_before == seq_after + __DMB()` 拷出私有缓冲 `frame_image` 和配套时间戳 `main_frame_ts_us`。
3. **纯软件三模块闭环升级（2027-01-02）**：
   - **模块 1（`app.h` + `camera.h/.c`）**：接入 15° 向下俯角名义 `CAM_R00..R22`；二值化与连通域改为只扫 ROI `[12, 119]` 且从底向上（`119 → 12`）；前置 `r² <= 1.59²` 有效半径与完整大斑形状过滤；升级为「三态（`LOST / DETECTING / TRACKING`）+ 极简 `CLIPPING`」状态机并暴露 Watch 观察变量；新增 `STATUS_CLIPPING (0x08)`；将 `IMU_DELTA_MAX_LSB` 从 `500` (±5°) 放宽到 `1500` (±15°)。
   - **模块 2（`wireless.h/.c`）**：`wireless_send_frame()` 新增 `timestamp_us` 形参并补齐 `frame[4..7]` 小端时间戳填充，暴露全局缓冲 `wireless_tx_frame[29]` 便于 Watch 核对（底层无线发送继续留 TODO）。
   - **模块 3（`main.c`）**：调整主循环顺序为「拷帧 → 立刻调 `imu_get_delta()` → 图像处理 → 组装 `status` → 4 参组帧 → 调试图传」，接通 `STATUS_NO_TARGET`、`STATUS_IMU_FAIL` 与 `STATUS_CLIPPING`（`STATUS_OVEREXP` 判据暂缓）。

## 上板验收要点

### 1. 微秒时钟 + CSI 中断打点 + 帧序号拷贝
- 接好总钻风摄像头，Keil Build 烧录后在 Watch 窗口观察：
  1. `camera_timestamp_us` / `main_frame_ts_us`：持续单调递增，运行超过 10 秒无 7.16s 回绕跳零；
  2. `camera_frame_dt_us`：稳定在约 `16667` 左右（60fps），抖动远小于 `1000`（1ms）；
  3. `camera_frame_seq`：以约 60/s 持续递增。

### 2. IMU660RC 1000Hz + 零偏校准 + Smart FIFO
- 逐飞 IMU660RC 按默认 SPI4 接线（`SCK:C23 / MOSI:C22 / MISO:C21 / CS:C20`，`3.3V / GND`），平放桌面通电，**上电前 0.2 秒保持静止**：
  1. `imu_ready == 1` 且 `imu_calib_ok == 1`；
  2. `imu_acc_norm_mg`：平放静止稳定在 `1000` 左右（±30 内正常）；
  3. **将 `app.h` 中 `DEBUG_VISUAL` 设为 `0` 跑满 60fps**（`DEBUG_VISUAL = 1` 时图传阻塞约 2 秒会触发 FIFO 溢出清理）：
     - `imu_fifo_count` 稳定在 `16 ~ 17`；
     - 静止时 `imu_gyro_dps[0..2]` 接近 `0.0`，水平旋转 90° 看 `imu_total_deg[2]` 是否接近 `±90°`。

### 3. 视觉状态机 + 29 字节组帧与状态位（`DEBUG_VISUAL = 0`）
- Watch 观察 `cam_state`、`cam_track_u/v`、`cam_track_max_row`、`cam_confirm_count`、`cam_miss_count`、`wireless_tx_frame[0..28]`：
  1. 遮挡/无灯时 `cam_state == 0 (LOST)`，`wireless_tx_frame[8] == 0`，`wireless_tx_frame[26]` 含 `0x01 (STATUS_NO_TARGET)`；
  2. 信标进入视野后经 `DETECTING (1)` 连续 2 帧确认进入 `TRACKING (2)`，第 1 帧对外仍为 `N = 0`，第 2 帧起 `N = 1` 且 `dx/dy/dz` 方向符号正确（光心附近 `dx > 0, dz < 0` 对应 15° 俯角）；
  3. 信标移动到画面最底行（`cam_track_max_row == 119`）时切入 `CLIPPING (3)`，`wireless_tx_frame[26]` 置位 `0x08 (STATUS_CLIPPING)`；底边退回 `<= 115` 时回 `TRACKING`；
  4. 核对 `wireless_tx_frame[0..1] == 0x5A 0xA5`、`[4..7]` 小端等于 `main_frame_ts_us`、`[27..28]` 与外部 CRC16-CCITT-FALSE 一致。

## 当前项目缺陷与不足

1. **硬件帧同步（FSYNC / DEN）尚未接入**：当前 IMU 靠主循环拷帧后立刻读空 FIFO，尚未把相机 `VSY` 飞线到 IMU `INT2` 做硬件 `DEN` 打标切分；此外 `CSI_IRQHandler` 打点时刻为整帧 DMA 完成时刻，与真实曝光中点存在固定读出延迟，待后续在延迟链中标定扣除。
2. **无线发送底层未接入且存在 RTS 阻塞风险**：`wireless_init()` 与发送调用仍为 TODO；逐飞 `wireless_uart_send_buffer()` 发送前会轮询 `RTS (D26)`（默认上拉），硬件未接 RTS 或模块忙时单次最多阻塞 100ms，无线模块到位接入时必须处理流控策略。
3. **过曝状态位判据暂缓**：`STATUS_OVEREXP (bit2)` 本轮未写死判据，待对着真信标实测亮度分布后再拍板。
4. **状态机两项已知待实测/收口细节**：
   - `MAX_BLOB_AREA_COLD (6000)` 与 `MAX_BLOB_AREA_TRACK (10000)` 之间存在重捕空洞（约对应距离 <19cm 的极近大斑），待实车拿真信标贴近球体测出最大面积后决定是否统一上限；
   - 主循环按 `camera_get_frame_seq() != last_seq` 触发，暂未将多帧跳帧差值 `seq_diff` 计入状态机（正常 60fps 下 `seq_diff == 1` 无影响，若后续有偶发长阻塞可补跳帧复位）。
5. **`isr.c` 存在例程残留中断**：`LPUART4`（GNSS/FlexIO）、`GPIO2`（ToF）、`GPIO3`（原例程 IMU660RC INT2 中断）等无关代码尚未清理；后续接 `VSY → INT2` 前须确认断开原 `D1` 冲突并清理中断。
6. **坐标系与现场视觉参数尚未实机标定**：`CAM_R00..R22` 当前为名义 15° 俯角（未含小安装误差），`IMU_R00..R22` 为恒等矩阵，光心杆臂 `(dx, dy, dz)` 未测；二值化阈值（128）、面积/峰值/形状阈值与曝光时间（250）均为初值，待真信标现场调定。
7. **调试开关未关闭 & 待整机编译验收**：`app.h` 中 `DEBUG_VISUAL` 当前为 `1`（正式跑车及验证 60fps 状态机/IMU 时必须置 `0`）；本轮三模块代码待 Keil MDK 实机编译烧录及转台/假斑/旋转定量验收。

## 当前进度（2027-01-02）

视觉与时钟链路：

- [x] 取流：逐飞库 MT9V034 驱动封装（188×120 @ 60fps）
- [x] 统一微秒时钟（`GPT_TIM_1` 1µs 自由运行）+ `CSI_IRQHandler` 帧中断打点 + 帧序号 seqlock 拷贝（`frame_image` / `main_frame_ts_us`）
- [x] ROI `[12, 119]` 从底向上二值化 + 8 邻域连通域（BFS + 显式栈）
- [x] 公共合法性过滤（面积 + 峰值亮度 + 完整大斑形状过滤 + `r² <= 1.59²` 前置）
- [x] 三态（`LOST / DETECTING / TRACKING`）+ 极简 `CLIPPING` 状态机与 Watch 观察变量
- [x] 亮度加权亚像素质心、√面积宽度、峰值亮度
- [x] 去畸变 + 内参反投影 + 15° 名义俯角 `R_cam2head` + int16 量化
- [x] 调试图传（`DEBUG_VISUAL`，逐飞助手 + 调试串口，正式跑车关闭）
- [x] 29 字节组帧 + `frame[4..7]` 配套时间戳 + `status`（bit0/bit1/bit3）+ CRC16

IMU 与系统联调：

- [x] IMU660RC（LSM6DSV16X）1000Hz HAODR（回读校验）+ 判静零偏校准 + Smart FIFO 陀螺积分（断线/溢出保护）与 `‖f‖` + ±15° 截断
- [x] 主循环调序（拷帧后立刻读 IMU，再做图像处理与组帧）
- [ ] 过曝状态位 `STATUS_OVEREXP (bit2)` 判据拍板
- [ ] 接 FSYNC（相机 `VSY` → IMU `INT2`），开启芯片硬件 `DEN` 打标并在 FIFO 中按硬件标记精准切分
- [ ] 清理 `isr.c` 无关中断
- [ ] 无线发送底层接入（`wireless_init` / 发送调用 + RTS 阻塞策略，待无线模块到位）
- [ ] 装车外参标定（`R_cam2head` 小误差微调、`IMU_R` 朝向映射、光心杆臂）与真信标现场调参验收

## 编译状态

- 2026-12-19 Keil MDK V6.24：0 Error, 0 Warning，生成 `qiu.axf`（2027-01-02 纯软件三模块升级待实机编译验收）

## 相机标定（标定 v3：目前最好的一版，r=1.59 数值反解通过）

- 方法：OpenCV 5.1.0 张正友法，35 个视图
- 分辨率：188×120
- 内参：fx=64.043605，fy=64.050966，cx=92.484898，cy=55.104513
- 畸变（plumb_bob）：k1=0.180307052，k2=-0.178718846，p1=0.001006421，p2=-0.001085279，k3=0.037538325
- 标定质量：总 RMS≈0.23465px，平均单视图误差≈0.23157px，coverage≈0.69785
- 去畸变保护：UNDIST_MAX_R=1.59；r≤1.59 约覆盖 97.88% 整数像素，最大回代残差约 0.0715px；
  0.25px 亚像素网格约覆盖 97.85%，float32 最大残差约 0.0797px，无点超过 0.1px；
  真实角度精度和安装外参仍需独立验收
- R_cam2head：已按 15° 向下名义俯角写入 `app.h`，安装角小误差待外参实测标定
- 旧标定 v1、v2 已替换，历史记录见 DEVLOG
