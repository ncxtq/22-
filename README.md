# 珠走玉盘 · 视觉端工程

第 22 届全国大学生智能汽车竞赛「珠走玉盘」组 · 视觉端开发记录。

球形机器人：透明球壳内为滚动驱动主体（壳内主控），顶部磁吸头部安装摄像头 + IMU（逐飞 IMU660RC / ST LSM6DSV16X），
负责识别 850nm 红外信标，并把视线方向与帧间 IMU 增量整理成 29 字节帧，以 60Hz 通过无线单向发送给壳内主控。

## 目录结构

- `user/`：主程序 `main.c` 与中断 `isr.c`
- `code/`：`camera`（取流 + 时间基准 + 帧序号 + 图像加工）、`imu`（IMU660RC 1000Hz + 校准 + FIFO 积分）、`wireless`（29 字节组帧发送）、`app`（公共配置与标定参数）
- `backup/`：逐飞库例程原始文件备份
- `mdk/`、`iar/`：Keil MDK / IAR 工程文件

## 整体数据流

```text
[时间基准]
  GPT_TIM_1 (1MHz 硬件自由运行定时器，1us/tick，71.5min 自然回绕)
        │
        ▼
[视觉链路 · 60fps]
  MT9V034 (188x120, 850nm 滤光片)
    └─► CSI DMA 双缓冲 ──► CSI_IRQHandler
                             ├─► 写时间戳 camera_timestamp_us / 帧间隔 camera_frame_dt_us
                             └─► __DMB() ──► 递增帧序号 camera_frame_seq++
                                    │
                                    ▼ (主循环检测 camera_get_frame_seq() != last_seq)
  seqlock 拷贝 (seq_before == seq_after + __DMB()) ──► 私有缓冲 frame_image + 配套时间戳 main_frame_ts_us
    ──► 固定阈值二值化 (IMG_THRESHOLD) ──► 8 邻域连通域 (blobs[64]) ──► 面积/峰值亮度过滤
    ──► 亮度加权亚像素质心 (u,v) + 等效宽度 √面积 + 峰值亮度
    ──► 有效半径保护 (r <= UNDIST_MAX_R) ──► 去畸变(8次迭代) + 内参反投影 (d_cam)
    ──► 乘 R_cam2head (d_head) ──► int16 量化 (dx, dy, dz)

[惯导链路 · 1000Hz]
  逐飞 IMU660RC (LSM6DSV16X, SPI4: C23/C22/C21/C20)
    ├─► 陀螺仪 1000Hz HAODR (回读校验) ──► 上电判静零偏校准 (均值<=5°/s 且 峰峰值<=3°/s)
    │     └─► 芯片内置 Smart FIFO (Stream 模式，512 条缓存，回读校验)
    │           ├─► 断线拦截 (0xFF) + 溢出(0x48)/积压(>100条)清陈旧缓冲
    │           ├─► [下一步接入] 相机 VSY -> INT2 硬件 DEN 打标，按硬件标记切分帧间积分
    │           └─► 读空 FIFO -> 去零偏 -> 乘 IMU_R 映射至头部 FLU 系 -> 积分得 Δρ/Δθ/Δψ
    │               -> 0.01°/LSB 量化 + ±5°(±500 LSB) 截断
    └─► 加速度计 1000Hz HAODR + LPF2 ──► 每帧读一次 -> 算三轴模值 ‖f‖ (1 mg/LSB)

[汇总发帧 · 29 字节]
  帧头(2) | 帧号(2) | 时间戳(4) | 目标数(1) | dx/dy/dz(6) | 宽度(2) | 亮度(1)
  | Δρ/Δθ/Δψ(6) | ‖f‖(2) | 状态位(1) | CRC16-CCITT-FALSE(2)
    └─► 无线串口单向发送给壳内主控
```

## 近期开发步骤（2026-12-26 ~ 2026-12-27）

1. **第 1 步（微秒硬件时钟 + CSI 中断打点）**：
   - 将 `camera.c` 中会每 7.16 秒非自然回绕的 `DWT->CYCCNT / 600` 替换为 RT1064 硬件定时器 `GPT_TIM_1`（75MHz/75 = 精确 1µs，自由运行模式）。
   - 将帧时间戳打点移入 `isr.c` 的 `CSI_IRQHandler()`，仅在单缓冲 DMA 完成时记录 `camera_timestamp_us` 并更新帧间隔 `camera_frame_dt_us`（60fps 下约 `16667 µs`）。
2. **第 2 步（IMU660RC 1000Hz + 零偏校准 + Smart FIFO 读取）**：
   - 在 `app.h` 中新增 IMU 参数（`IMU_CALIB_SAMPLES = 100`、`IMU_DT_S = 0.001f`、`IMU_DELTA_MAX_LSB = 500`）与 3×3 头部系轴映射矩阵 `IMU_R00..R22`（桌面调通阶段默认恒等阵）。
   - 在 `imu.h/.c` 中复用逐飞 `imu660rc_init(IMU660RC_QUARTERNION_DISABLE)` 完成 SPI4 初始化与自检，不改库切到 **HAODR Set 1 精确 1000Hz**，开启仅陀螺仪 1000Hz 写入的 **Smart FIFO（Stream 模式）**，每帧读取积分量化（±5° 截断）并计算加速度模值 `‖f‖`（mg）。
3. **第 2 步防御加固（2026-12-27，不改逐飞库）**：
   - **`code/imu.c`**：`imu_init()` 增加自检最多 3 次重试，并回读校验 `HAODR_CFG(&0x03==0x01)`、`CTRL2(==0x19)` 和 `FIFO_CTRL4(&0x07==0x06)`；上电零偏校准最多 3 轮，要求三轴均值 ≤ 5°/s 且峰峰值（max−min）≤ 3°/s（新增观察变量 `imu_calib_ok`）；`imu_get_delta()` 拦截 SPI 断线全 `0xFF`，检测瞬时/锁存溢出（`0x48`）或积压超 100 条时清空陈旧 FIFO 并标异常。
   - **`code/camera.h/.c`**：新增全局递增帧序号 `camera_frame_seq` 及 `camera_get_frame_seq()`，在 CSI 中断写完时间戳后经 `__DMB()` 递增。
   - **`user/src/main.c`**：用私有工作缓冲 `frame_image` 替代 `assistant_image`（不额外增内存），靠 `last_seq` 判新帧防吞帧/重复帧，并用 `seq_before == seq_after + __DMB()` 拷出整帧与配套时间戳 `main_frame_ts_us`，将双缓冲风险窗压缩到约 30µs 拷贝期。

## 第 1、2 步上板验收要点

### 第 1 步验收（微秒时钟 + CSI 中断打点 + 帧序号拷贝）
- 接好总钻风摄像头，Keil Build 烧录后在 Watch 窗口观察：
  1. `camera_timestamp_us` / `main_frame_ts_us`：持续单调递增，运行超过 10 秒不会再在 7.16 秒处回绕清零；
  2. `camera_frame_dt_us`：稳定在约 `16667` 左右（60fps），抖动远小于 `1000`（1ms）；
  3. `camera_frame_seq`：以约 60/s 持续递增。

### 第 2 步验收（IMU660RC 1000Hz + 零偏校准 + Smart FIFO）
- 将逐飞 IMU660RC 按默认 SPI4 接线（`SCK:C23 / MOSI:C22 / MISO:C21 / CS:C20`，`3.3V / GND`），平放桌面通电，**上电前 0.2 秒保持静止**完成零偏校准；在 Watch 窗口观察：
  1. `imu_ready == 1` 且 `imu_calib_ok == 1`（SPI4 自检、1000Hz/FIFO 回读校验与静止判静均通过）；
  2. `imu_acc_norm_mg`：平放静止时稳定在 `1000` 左右（±30 内正常）；
  3. **把 `app.h` 中 `DEBUG_VISUAL` 设为 `0` 跑满 60fps**（开启 `DEBUG_VISUAL = 1` 时图传阻塞约 2 秒，会触发 FIFO 溢出保护并清空积压，属于正常保护行为）：
     - `imu_fifo_count` 稳定在 `16 ~ 17`（验证芯片工作在精确 1000Hz）；
     - 静止时 `imu_gyro_dps[0..2]` 接近 `0.0`，桌面水平旋转 90° 看 `imu_total_deg[2]` 是否接近 `±90°`。

## 当前项目缺陷与不足

1. **硬件帧同步（FSYNC / DEN）尚未接入**：当前第 2 步是主循环每帧把 FIFO 全读空积分，尚未把相机 `VSY` 接到 IMU `INT2` 做硬件 `DEN` 打标切分；此外 `CSI_IRQHandler` 打点时刻为整帧 DMA 完成时刻，与真实曝光中点存在固定读出延迟，尚未在延迟链中标定扣除。
2. **29 字节帧字段未接全且状态位恒为 0**：`wireless.c` 中 `frame[4..7]` 时间戳仍为占位 0（待填入 `main_frame_ts_us`）；`main.c` 中 `status` 始终为 `0`，`STATUS_NO_TARGET`、`STATUS_IMU_FAIL`（含 `imu_get_delta()` 返回的异常/截断标志）和 `STATUS_OVEREXP` 均未置位。
3. **图像与 IMU 读取边界尚未硬件绑定**：当前 `main.c` 通过 seqlock 保证 `frame_image` 与 `main_frame_ts_us` 一致，但在 `camera_process_image()` 之后才调用 `imu_get_delta()`；接入第 3 步硬件 `DEN` 后将彻底按 `VSY` 硬件标记对齐，不再受主循环处理耗时影响。
4. **无线发送未接入且存在 RTS 阻塞风险**：`wireless_init()` 与发送调用仍为 TODO；逐飞 `wireless_uart_send_buffer()` 发送前会轮询 `RTS (D26)`（默认上拉），若硬件未接 RTS 或模块忙，每帧会阻塞 100ms 拖垮 60Hz，接入前须核对硬件流控接线或改非阻塞发送。
5. **`isr.c` 存在例程残留中断**：`LPUART4`（GNSS/FlexIO）、`GPIO2`（ToF）、`GPIO3`（原例程 IMU660RC INT2 四元数中断）等无关代码尚未清理；第 3 步接入 `VSY → INT2` 前须确认断开原 `D1` 冲突并清理相关中断。
6. **坐标系与现场视觉参数尚未实机标定**：`IMU_R00..R22` 目前为恒等矩阵，`R_cam2head` 仅为名义轴置换（未含安装角小误差），光心杆臂 `(dx, dy, dz)` 尚未测量；二值化阈值（128）、面积区间（8~2000）、峰值亮度门槛（180）、曝光时间（250）均为初值，待对着真信标现场调定。
7. **抗干扰跟踪仍为第一版**：目前仅按单帧「面积最大 + 峰值决胜」选目标，第二版「最近帧锁定 + 连续 N 帧确认」尚未启用，对瞬态强反光假斑缺少时域抑制。
8. **调试开关未关闭 & 尚未完成真机定量验收**：`app.h` 中 `DEBUG_VISUAL` 当前为 `1`（正式跑车及验证 IMU 60fps FIFO 时必须置 `0`）；第 1、2 步代码待 Keil MDK 实机编译烧录，转台 8 角度误差（< 1.5°）、双信标夹角、1 亮 3 灭假斑抑制及 IMU 旋转对照等指标均待硬件联调验收。

## 当前进度（2026-12-27）

视觉与时钟链路：

- [x] 取流：逐飞库 MT9V034 驱动封装（188×120 @ 60fps）
- [x] 统一微秒时钟（`GPT_TIM_1` 1µs 自由运行）+ `CSI_IRQHandler` 帧中断打点 + 帧序号 seqlock 拷贝（`frame_image` / `main_frame_ts_us`）
- [x] 固定阈值二值化
- [x] 8 邻域连通域（BFS + 显式栈）
- [x] 面积/亮度过滤（面积最大 + 峰值决胜，第一版）
- [x] 亮度加权质心、√面积宽度、峰值亮度
- [x] 去畸变 + 内参反投影 + 乘 R_cam2head + int16 量化
- [x] 去畸变有效半径保护（`UNDIST_MAX_R = 1.59f`，超半径整帧按无目标）
- [x] 调试图传（`DEBUG_VISUAL`，逐飞助手 + 调试串口，正式跑车关闭）
- [x] 29 字节组帧 + CRC16

IMU 与系统联调：

- [x] IMU660RC（LSM6DSV16X）1000Hz HAODR（回读校验）+ 判静零偏校准 + Smart FIFO 陀螺积分（断线/溢出保护）与 `‖f‖` + ±5° 截断
- [ ] **下一步（第 3 步）**：接 FSYNC（相机 `VSY` → IMU `INT2`），开启芯片硬件 `DEN` 打标并在 FIFO 中按硬件标记精准切分帧间积分
- [ ] **第 4 步**：29 字节帧接入 `main_frame_ts_us`（`frame[4..7]`）与 `status` 状态位、清理 `isr.c` 无关中断
- [ ] 无线发送（`wireless_init` / 发送调用，待无线模块接线确认）
- [ ] 最近帧锁定 + 连续 N 帧确认（第二版）
- [ ] 外参安装角标定（`R_cam2head` 与 `IMU_R` 装车后标定）

## 编译状态

- 2026-12-19 Keil MDK V6.24：0 Error, 0 Warning，生成 `qiu.axf`（2026-12-27 步进更新待实机编译验收）

## 相机标定（标定 v3：目前最好的一版，r=1.59 数值反解通过）

- 方法：OpenCV 5.1.0 张正友法，35 个视图
- 分辨率：188×120
- 内参：fx=64.043605，fy=64.050966，cx=92.484898，cy=55.104513
- 畸变（plumb_bob）：k1=0.180307052，k2=-0.178718846，p1=0.001006421，p2=-0.001085279，k3=0.037538325
- 标定质量：总 RMS≈0.23465px，平均单视图误差≈0.23157px，coverage≈0.69785
- 去畸变保护：UNDIST_MAX_R=1.59；r≤1.59 约覆盖 97.88% 整数像素，最大回代残差约 0.0715px；
  0.25px 亚像素网格约覆盖 97.85%，float32 最大残差约 0.0797px，无点超过 0.1px；
  真实角度精度和安装外参仍需独立验收
- R_cam2head：已接入名义轴置换 d_head=(z, -x, -y)，安装角小误差待外参标定
- 旧标定 v1、v2 已替换，历史记录见 DEVLOG
