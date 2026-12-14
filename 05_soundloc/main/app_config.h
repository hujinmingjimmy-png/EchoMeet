/*
 * 05_soundloc - 全局配置
 * 硬件: ESP32-S3-Zero + 4x ICS-43434 + BMI270
 *
 * 引脚分配总览（S3-Zero 只有 24 个可用 IO，注意避开下列“雷区”）:
 *   GPIO0   BOOT 键 / strapping        -> 不用
 *   GPIO3   strapping(JTAG_SEL)        -> 不用（复位电平会影响 USB-JTAG）
 *   GPIO19/20 USB D-/D+               -> 不用
 *   GPIO43/44 UART0 TX/RX             -> 不用
 *   GPIO21  板载 WS2812                -> 不用
 *   GPIO45  strapping(VDD_SPI 3.3V)    -> 绝对不要外接上拉
 *   GPIO33~37 未引出（Octal PSRAM 保留）
 */
#pragma once

/* 打开后每行状态末尾附带 6 对 TDOA(µs/conf)，用于排查方向异常；正常使用可注释掉 */
#define TDOA_DEBUG              1

/* ============================ 麦克风 / I2S ============================ */
/* 4 颗麦：M0/M1 在 SD_A(GPIO11)，M2/M3 在 SD_B(GPIO10)。
 * 只想用两颗时把它改成 2 即可，其它代码不用动（几何参数会自动切换）。
 *
 * 新增的 M2/M3 接法：
 *   M2: SD -> GPIO10, LR -> GND, VDD -> 3V3, GND -> GND
 *   M3: SD -> GPIO10, LR -> 3V3, VDD -> 3V3, GND -> GND
 *   BCLK(GPIO13) / WS(GPIO12) 和 M0/M1 共用，直接并到同一根线上。 */
#ifndef MIC_NUM
#define MIC_NUM                 4           /* 2 = 只用 SD_A；4 = SD_A + SD_B */
#endif                                      /* PC 上跑 4 麦自测时用 -DMIC_NUM=4 覆盖 */
#define MIC_HAS_PORT_B          (MIC_NUM > 2)
#define MIC_SAMPLE_RATE         16000       /* 采样率 Hz */
#define MIC_BLOCK_FRAMES        256         /* 每次 DMA 读取帧数 (16 ms) */
#define MIC_WINDOW_FRAMES       1024        /* DOA 分析窗长 (64 ms, 频点更多 -> TDOA 更准) */
#define MIC_HOP_BLOCKS          2           /* 每 N 个 block 跑一次 DOA (2 -> 32 ms 一次, 50% 重叠) */

/* 引脚：BCLK/WS 由 I2S0 主设备输出，I2S1 从设备在同一组线上接收。
 * 每条 SD 线上挂 2 颗 ICS-43434：LR 接 GND 的占左声道，接 VDD 的占右声道。
 */
#define PIN_I2S_BCLK            13
#define PIN_I2S_WS              12
#define PIN_I2S_SD_A            11          /* I2S0: M0(LR=GND) + M1(LR=VDD) */
#define PIN_I2S_SD_B            10          /* I2S1: M2(LR=GND) + M3(LR=VDD) */

/* ============================ BMI270 (I2C) ============================ */
#define PIN_IMU_SDA             9
#define PIN_IMU_SCL             8
#define PIN_IMU_INT1            7           /* data-ready 中断 */
#define PIN_IMU_INT2            6           /* 预留 */
#define IMU_I2C_ADDR            0x68        /* SDO 接地；若接 VDD 改成 0x69 */
#define IMU_I2C_HZ              100000      /* 杜邦线长/无外部上拉时 400k 会丢包，先用 100k */
#define IMU_ODR_HZ              400

/* ============================ 阵列几何 ============================
 * 设备坐标系: +x = 右, +y = 正前方, +z = 上
 * 单位 mm，原点取阵列中心。改结构以后只需要改这里。
 *
 * MIC_NUM = 2 : 两颗麦左右摆，沿 x 轴。只能测出"声音在左右轴上的分量"，
 *     前后是对称的（az 与 180°-az 分不开），要靠陀螺仪转头来解。
 *     间距越大角度越准：±60 mm（共 120 mm）是个折中，按你实际摆放填。
 *
 * MIC_NUM = 4 : 当前实际布局（2026-12-15 00:52 用户确认并附照片）
 *     M0 左   GND  -> (-30,   0, 0)
 *     M1 右   3V3  -> (+30,   0, 0)      左右间距 60 mm
 *     M2 上方 GND  -> (  0,   0, +60)   <- SD_B 左声道，中点正上方 60 mm
 *     M3 前方 3V3  -> (  0, +60,  0)   <- SD_B 右声道，中点正前方 60 mm
 *     最长基线为 M2-M3 斜边 sqrt(60^2+60^2) ≈ 84.9 mm。
 *     （照片显示：左/右麦在蓝色盒子上沿，顶端麦在白色三角纸顶点，
 *       前方麦贴在一只白色小方盒正面、位置偏低一些。）
 *
 * 换回 50 mm 扁四面体时，把这段换回：
 *   {-25,-14.434,0}, {25,-14.434,0}, {0,28.868,0}, {0,0,20}
 * 并把下面频带改成 300..3400。
 */
#if MIC_NUM == 2
#define MIC_POS_MM_INIT  { {-30.0f, 0.0f, 0.0f},   /* M0 左 */ \
                           { 30.0f, 0.0f, 0.0f} }  /* M1 右 */
#else
#define MIC_POS_MM_INIT  { {-30.0f, 0.0f, 0.0f},     /* M0 左 (LR=GND) */ \
                           { 30.0f, 0.0f, 0.0f},     /* M1 右 (LR=3V3) */ \
                           {  0.0f, 0.0f, 60.0f},    /* M2 上方 (LR=GND) */ \
                           {  0.0f, 60.0f, 0.0f} }   /* M3 前方 (LR=3V3) */
#endif

/* ============================ DOA 参数 ============================ */
#define SOUND_SPEED_MPS         343.0f      /* 20 度干空气 */
/* 分析频带。上限必须低于无空间混叠频率 c/(2×间距)，否则方向会随机跳：
 *   当前 4 麦最长基线 M2-M3 ≈ 84.9 mm -> 343/(2*0.0849) ≈ 2020 Hz
 *   取 300..1800 Hz：比旧的 400..1300 多 70% 频点，TDOA 精度明显提升
 *   2 麦间距 60 mm -> 343/(2*0.06) ≈ 2858 Hz -> 同样可用 1800
 *   若换成 50 mm 底面四面体 -> 343/(2*0.05) ≈ 3430 Hz -> 可取 300..3000 */
#define DOA_FMIN_HZ             300.0f
#define DOA_FMAX_HZ             1800.0f
#define DOA_PAIR_CONF_MIN       0.25f       /* 单对 TDOA 可用门限 */
#define DOA_RESID_MM_OK         15.0f       /* LS 残差良好门限 (mm) */
#define DOA_EVENT_RMS_DB        -40.0f      /* 电平超过它才当成"有声音"打事件行（安静环境约 -50） */
#define DOA_EVENT_CONF_MIN      0.45f       /* 事件行的置信度门限 */
#define DOA_HISTORY_MS          60000       /* 峰值保持时间 */
/* 近场球面波精修：声源离阵列较近（20~60cm）时把 TDOA 模型从平面波换成球面波。
 * 默认关闭：实测在 25cm 附近偶尔收敛到退化近点，反而让个别帧跳变；
 * 主用的远场模型（加长窗+宽频带+鲁棒剔除）精度已经很好。想试可改成 1。 */
#ifndef DOA_NEARFIELD
#define DOA_NEARFIELD           0
#endif
/* 只有满足 ①解出的距离 <= 0.8m ②球面波残差比平面波小 40% 以上 才采用近场解，
 * 避免远场/高噪声时被球面模型过拟合，反而把精度拖差。 */
#define DOA_NEARFIELD_MAX_RANGE_M   0.8f
#define DOA_NEARFIELD_RESID_RATIO   0.6f

/* 跨通道帧偏移补偿（单位：采样）。
 * 正常情况下为 0：I2S1 先使能、I2S0 后使能，两条链路从同一组 WS 帧开始计时。
 * 如果日志里 residual 一直很大而 conf 很高，说明两路帧没对齐，
 * 可以在这里试 ±64（1 帧）或 ±128（2 帧）。
 */
#define I2S_TRIM_SAMPLES        0

/* ============================ BMI270 轴映射 ============================
 * 把芯片坐标映射到设备坐标 (+x 右 / +y 前 / +z 上)。
 * BMI270 丝印正放、器件坐标 +x 向右、+y 向前时，直通即可。
 * 如果你的板子是竖装或其他朝向，改下面的矩阵行即可。
 */
#define IMU_AXIS_MAP  { { 1.0f, 0.0f, 0.0f }, \
                        { 0.0f, 1.0f, 0.0f }, \
                        { 0.0f, 0.0f, 1.0f } }
