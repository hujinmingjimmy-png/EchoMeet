/*
 * 05_soundloc —— 麦克风声源定位 + BMI270 姿态
 *
 * 硬件: ESP32-S3-Zero (Waveshare) + ICS-43434 x MIC_NUM + BMI270
 *
 * 当前配置 (MIC_NUM = 2): 只用 SD_A 上的一对麦
 *   GPIO13 <- I2S BCLK   两颗麦共用
 *   GPIO12 <- I2S WS     两颗麦共用
 *   GPIO11 <- I2S SD_A   M0(LR=GND) + M1(LR=VDD)  -> 左右各一颗
 *   GPIO9  <-> BMI270 SDA
 *   GPIO8  <-> BMI270 SCL
 *
 * 以后补齐 4 路时（app_config.h 里把 MIC_NUM 改成 4）再加:
 *   GPIO10 <- I2S SD_B   M2(LR=GND) + M3(LR=VDD)
 *
 * 串口 115200，每 200 ms 一行状态；有声音时额外打一行 [SOUND]。
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "attitude.h"
#include "doa.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"
#include "mic_array.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_timer.h"

#define RAD2DEG  57.295779513082f
#define NPAIR    DOA_PAIR_NUM

static const char *TAG = "main";

/* ----------------------- 采集 -> DOA 流水线 ----------------------- */

static int32_t s_win[MIC_NUM][MIC_WINDOW_FRAMES];
static const int32_t *s_win_ptr[MIC_NUM];   /* 每通道一行的指针表，传给 doa_process */
static int s_fill;                          /* 已灌入的采样数 */
static int s_block_cnt;

static volatile int64_t s_last_imu_us;      /* 最近一次 IMU 采样时间，自检用 */
static volatile uint32_t s_imu_cnt;

typedef struct {
    doa_result_t r;
    float world_dir[3];
    float world_az_deg;
    float world_el_deg;
    float roll, pitch, yaw;
    bool  valid;
    int64_t t_us;
} estimate_t;

static estimate_t s_est;
static portMUX_TYPE s_est_mux = portMUX_INITIALIZER_UNLOCKED;

/* 方向输出的时间中值滤波：最近几帧有效方向逐分量取中值再归一化，
 * 去掉单帧跳变（反射/瞬时干扰造成的离群方向）。关闭可把 DIR_HIST 改成 1。 */
#define DIR_HIST  5
static float s_dir_hist[DIR_HIST][3];
static int   s_dir_cnt;
static int   s_dir_pos;
static int64_t s_dir_t_us;

static inline float max_rms_db(const doa_result_t *r)
{
    float m = r->rms_db[0];
    for (int c = 1; c < MIC_NUM; c++) {
        if (r->rms_db[c] > m) {
            m = r->rms_db[c];
        }
    }
    return m;
}

/* 参与求解的配对数量 */
static inline int pair_count(uint8_t mask)
{
    int n = 0;
    for (int p = 0; p < NPAIR; p++) {
        if (mask & (uint8_t)(1u << p)) {
            n++;
        }
    }
    return n;
}

/* 把 az/el 变成人能直接读的方位短语，例如 "左前 35° (仰角 +8°)"。
 * az 正前 0°、右为正、左为负；返回的角度是偏离正前的水平夹角。 */
static const char *az_sector(float az)
{
    if (az >= -22.5f && az < 22.5f) {
        return "正前";
    }
    if (az >= 22.5f && az < 67.5f) {
        return "右前";
    }
    if (az >= 67.5f && az < 112.5f) {
        return "正右";
    }
    if (az >= 112.5f && az < 157.5f) {
        return "右后";
    }
    if (az >= 157.5f || az < -157.5f) {
        return "正后";
    }
    if (az >= -157.5f && az < -112.5f) {
        return "左后";
    }
    if (az >= -112.5f && az < -67.5f) {
        return "正左";
    }
    return "左前";
}

static void dir_text(float az, float el, char *buf, size_t n)
{
    const int a = (int)lroundf(fabsf(az));
    const int e = (int)lroundf(el);
    snprintf(buf, n, "%s %d° (仰角 %+d°)", az_sector(az), a, e);
}

static void publish(const estimate_t *e)
{
    portENTER_CRITICAL(&s_est_mux);
    s_est = *e;
    portEXIT_CRITICAL(&s_est_mux);
}

static void on_mic_block(const int32_t *const ch[MIC_NUM], int frames)
{
    /* 滑动窗口 */
    for (int c = 0; c < MIC_NUM; c++) {
        memmove(&s_win[c][0], &s_win[c][frames],
                (size_t)(MIC_WINDOW_FRAMES - frames) * sizeof(int32_t));
        memcpy(&s_win[c][MIC_WINDOW_FRAMES - frames], ch[c],
               (size_t)frames * sizeof(int32_t));
    }
    if (s_fill < MIC_WINDOW_FRAMES) {
        s_fill += frames;
    }
    if (s_fill < MIC_WINDOW_FRAMES) {
        return;
    }
    s_block_cnt++;
    if ((s_block_cnt % MIC_HOP_BLOCKS) != 0) {
        return;
    }

    estimate_t e;
    memset(&e, 0, sizeof(e));
    doa_process(s_win_ptr, &e.r);
    e.t_us = esp_timer_get_time();

    if (e.r.valid && e.r.conf >= DOA_DISPLAY_CONF_MIN) {
        if (e.t_us - s_dir_t_us > 300000) {
            s_dir_cnt = 0;              /* 声音中断较久，丢弃旧历史 */
        }
        s_dir_t_us = e.t_us;
        for (int k = 0; k < 3; k++) {
            s_dir_hist[s_dir_pos][k] = e.r.dir[k];
        }
        s_dir_pos = (s_dir_pos + 1) % DIR_HIST;
        if (s_dir_cnt < DIR_HIST) {
            s_dir_cnt++;
        }
        if (s_dir_cnt >= 3 && DIR_HIST > 1) {
            for (int k = 0; k < 3; k++) {
                float v[DIR_HIST];
                for (int h = 0; h < s_dir_cnt; h++) {
                    const int idx = (s_dir_pos - s_dir_cnt + h + DIR_HIST) % DIR_HIST;
                    v[h] = s_dir_hist[idx][k];
                }
                for (int a = 1; a < s_dir_cnt; a++) {
                    const float t = v[a];
                    int b = a - 1;
                    while (b >= 0 && v[b] > t) {
                        v[b + 1] = v[b];
                        b--;
                    }
                    v[b + 1] = t;
                }
                e.r.dir[k] = v[s_dir_cnt / 2];
            }
            const float nrm = sqrtf(e.r.dir[0] * e.r.dir[0] + e.r.dir[1] * e.r.dir[1] +
                                    e.r.dir[2] * e.r.dir[2]);
            if (nrm > 1e-6f) {
                for (int k = 0; k < 3; k++) {
                    e.r.dir[k] /= nrm;
                }
            }
            e.r.az_deg = atan2f(e.r.dir[0], e.r.dir[1]) * RAD2DEG;
            e.r.mirror_az_deg = 180.0f - e.r.az_deg;
            float uz = e.r.dir[2];
            if (uz > 1.0f) {
                uz = 1.0f;
            }
            if (uz < -1.0f) {
                uz = -1.0f;
            }
            e.r.el_deg = asinf(uz) * RAD2DEG;
        }
    }

    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    attitude_get_euler(&roll, &pitch, &yaw);
    e.roll = roll;
    e.pitch = pitch;
    e.yaw = yaw;
    attitude_body_to_world(e.r.dir, e.world_dir);
    e.world_az_deg = atan2f(e.world_dir[0], e.world_dir[1]) * RAD2DEG;
    e.world_el_deg = asinf(e.world_dir[2] > 1.0f ? 1.0f
                           : (e.world_dir[2] < -1.0f ? -1.0f : e.world_dir[2])) * RAD2DEG;
    e.valid = e.r.valid && e.r.conf > DOA_DISPLAY_CONF_MIN &&
              max_rms_db(&e.r) > DOA_DISPLAY_RMS_DB;
#if MIC_NUM > 2
    if (pair_count(e.r.pair_mask) < DOA_MIN_PAIRS) {
        e.valid = false;
    }
#endif

    publish(&e);

    /* 声音事件：电平够 + 方向可信 */
    static int64_t t_last_evt;
    bool evt_ok = e.r.valid && e.r.conf > DOA_EVENT_CONF_MIN &&
                  max_rms_db(&e.r) > DOA_EVENT_RMS_DB &&
                  (MIC_NUM <= 2 || pair_count(e.r.pair_mask) >= DOA_MIN_PAIRS);
    if (evt_ok &&
        (e.t_us - t_last_evt) > 200000) {
        t_last_evt = e.t_us;
#if MIC_NUM == 2
        char dirbuf[64];
        dir_text(e.r.az_deg, e.r.el_deg, dirbuf, sizeof(dirbuf));
        printf("[SOUND] az=%+4d el=%+4d conf=%3d%%  世界系 az=%+4d"
               "  (镜像 %+4d = 前后分不开)  方位: %s\n",
               (int)lroundf(e.r.az_deg), (int)lroundf(e.r.el_deg),
               (int)lroundf(e.r.conf * 100.0f),
               (int)lroundf(e.world_az_deg), (int)lroundf(e.r.mirror_az_deg), dirbuf);
#else
        char dirbuf[64], wdirbuf[64];
        dir_text(e.r.az_deg, e.r.el_deg, dirbuf, sizeof(dirbuf));
        dir_text(e.world_az_deg, e.world_el_deg, wdirbuf, sizeof(wdirbuf));
        printf("[SOUND] 方位: %s  conf=%3d%% resid=%4dmm  (az=%+4d el=%+4d)  世界系: %s\n",
               dirbuf, (int)lroundf(e.r.conf * 100.0f), (int)lroundf(e.r.resid_mm),
               (int)lroundf(e.r.az_deg), (int)lroundf(e.r.el_deg), wdirbuf);
#endif
    }
}

/* ----------------------- IMU -> 姿态 ----------------------- */

static void on_imu(const imu_sample_t *s)
{
    static int64_t t_prev;
    s_last_imu_us = s->t_us;
    s_imu_cnt++;
    float dt = (t_prev > 0) ? (float)(s->t_us - t_prev) * 1e-6f : (1.0f / (float)IMU_ODR_HZ);
    t_prev = s->t_us;
    if (dt <= 0.0f || dt > 0.1f) {
        dt = 1.0f / (float)IMU_ODR_HZ;
    }
    attitude_update(s->acc, s->gyr, dt);
}

/* ----------------------- 状态打印 ----------------------- */

/* 全部用整型输出，避免依赖 %f 的新库配置 */
static void print_line(void)
{
    estimate_t e;
    portENTER_CRITICAL(&s_est_mux);
    e = s_est;
    portEXIT_CRITICAL(&s_est_mux);

    char rms[48];
    char dirbuf[64];
    int n = 0;
    rms[0] = '\0';
    dirbuf[0] = '\0';
    for (int c = 0; c < MIC_NUM && n < (int)sizeof(rms) - 6; c++) {
        n += snprintf(rms + n, sizeof(rms) - (size_t)n, " %3ld",
                      (long)lroundf(e.r.rms_db[c]));
    }

    if (e.valid) {
        dir_text(e.r.az_deg, e.r.el_deg, dirbuf, sizeof(dirbuf));
    }
    printf("%8ld ms | 方位 %s | az %+4ld el %+4ld | conf %3ld%% res %3ld mm | %s %d/%d | rms%s | yaw %+5ld",
           (long)(e.t_us / 1000),
           e.valid ? dirbuf : "--",
           (long)lroundf(e.r.az_deg), (long)lroundf(e.r.el_deg),
           (long)lroundf(e.r.conf * 100.0f), (long)lroundf(e.r.resid_mm),
           e.valid ? "OK" : "--", pair_count(e.r.pair_mask), NPAIR,
           rms, (long)lroundf(e.yaw));

#ifdef TDOA_DEBUG
    printf(" | TDOA");
    for (int p = 0; p < NPAIR; p++) {
        if (e.r.pair_mask & (uint8_t)(1u << p)) {
            printf(" %d~%d=%+.1f/%.2f", doa_pair_idx[p][0], doa_pair_idx[p][1],
                   (double)e.r.tdoa_us[p], (double)e.r.pair_conf[p]);
        }
    }
#endif

#if MIC_NUM == 2
    if (e.r.valid) {
        printf(" | 镜像 %+4ld", (long)lroundf(e.r.mirror_az_deg));
    }
#endif
    printf("\n");
}

/* ----------------------- 启动自检（只跑一次） -----------------------
 * 目的：把"是不是真的能测"这件事在串口上一句话说清楚，
 * 免得你对着满屏数字猜。判据只有三条：
 *   1) 每路都有交流分量（麦在动）
 *   2) 各路之间相关系数高（收到的是同一个声源）
 *   3) IMU 有数据（姿态参考在跑）
 */
static void self_check(void)
{
    const int W = MIC_WINDOW_FRAMES;
    double dc[MIC_NUM], ac[MIC_NUM];
    int32_t lo[MIC_NUM], hi[MIC_NUM];

    printf("\n---------------- 启动自检 ----------------\n");

    int floating = 0;
    for (int c = 0; c < MIC_NUM; c++) {
        lo[c] = hi[c] = s_win[c][0];
        double sum = 0.0;
        for (int i = 0; i < W; i++) {
            const int32_t v = s_win[c][i];
            if (v < lo[c]) lo[c] = v;
            if (v > hi[c]) hi[c] = v;
            sum += (double)v;
        }
        dc[c] = sum / (double)W;
        double s2 = 0.0;
        for (int i = 0; i < W; i++) {
            const double d = (double)s_win[c][i] - dc[c];
            s2 += d * d;
        }
        ac[c] = sqrt(s2 / (double)W);

        const float dbfs = 20.0f * log10f((float)(ac[c] / 8388608.0) + 1e-9f);
        /* ICS-43434 本身直流偏置就能到满量程 30%，不能用直流大小判断；
         * 正常房间里交流有效值总有几万（-30~-50 dBFS），
         * 交流 < 2000（约 -72 dBFS）就是这一路没数据：
         * 悬空会是"大直流 + AC≈0"，没接 SD 线则是恒 -1（AC=0, 直流=-1），两者都要报。 */
        const bool dead = (ac[c] < 2000.0);
        printf("  M%d: 峰峰 %8ld ~ %8ld  直流 %9.0f  AC %8.0f (%5.1f dBFS)%s\n",
               c, (long)lo[c], (long)hi[c], dc[c], ac[c], (double)dbfs,
               dead ? "  <- 疑似悬空" : "");
        if (dead) {
            floating++;
        }
    }

    /* 直接用真正跑的那套 DOA 跑一次，比另写一个相关统计更可信 */
    doa_result_t r;
    doa_process(s_win_ptr, &r);
    for (int p = 0; p < NPAIR; p++) {
        printf("  TDOA M%d~M%d = %+8.1f us (conf %.2f) -> %.1f mm 声程差\n",
               doa_pair_idx[p][0], doa_pair_idx[p][1],
               (double)r.tdoa_us[p], (double)r.pair_conf[p],
               (double)(r.tdoa_us[p] * 1e-6f * SOUND_SPEED_MPS * 1000.0f));
    }
    if (r.valid) {
        char dirbuf[64];
        dir_text(r.az_deg, r.el_deg, dirbuf, sizeof(dirbuf));
        printf("  本次解: %s  (az %+.1f  el %+.1f  conf %.2f)\n",
               dirbuf, (double)r.az_deg, (double)r.el_deg, (double)r.conf);
    }

    /* 结论 */
    if (floating == MIC_NUM) {
        printf("  [X] %d 路都没有信号 -> 数据线上没有麦克风在驱动。\n", MIC_NUM);
        printf("      检查: VDD=3V3 / GND / SCK=GPIO%d / WS=GPIO%d / SD_A=GPIO%d%s, 以及 LR 脚有没有悬空\n",
               PIN_I2S_BCLK, PIN_I2S_WS, PIN_I2S_SD_A,
               MIC_HAS_PORT_B ? " / SD_B=GPIO10" : "");
    } else if (floating > 0) {
        printf("  [!] 有 %d 路没有信号（上面标了 <- 的那几路）\n", floating);
    } else {
        printf("  [OK] %d 路麦克风都在输出声音\n", MIC_NUM);
    }

    if (r.valid && r.pair_conf[0] >= 0.5f) {
        printf("  [OK] 两路是同一个声音源（GCC-PHAT 置信度 %.2f）\n", (double)r.pair_conf[0]);
    } else {
        printf("  [!] 两路相干性偏低 (conf %.2f): 让手机外放白噪声再复位一次；\n"
               "      如果一直上不去, 检查同一条 SD 线上两颗麦的 LR 脚是不是一个接 GND、一个接 3V3\n",
               (double)r.pair_conf[0]);
    }

    const int64_t now = esp_timer_get_time();
    if (s_imu_cnt > 10 && now - s_last_imu_us < 200000) {
        printf("  [OK] BMI270 在出数 (%lu 个样本)\n", (unsigned long)s_imu_cnt);
    } else {
        printf("  [!] BMI270 没有数据: 目前姿态按 (0,0,0) 处理, 只影响「世界系」那几列\n");
    }
    printf("------------------------------------------\n");
}

/* ----------------------- 使用说明（启动时打印一次） ----------------------- */
static void print_guide(void)
{
    printf("\n================ 怎么测 ================\n");
    printf(" 1) 串口 115200。每 200 ms 一行: az 是水平角, 正前方 0, 右为正, 左为负\n");
    printf("    方括号里的「方位」就是可读版: 例如 左前 35° = 正前方往左偏 35°\n");
    printf(" 2) 拿手机外放白噪声/音乐, 在阵列正前方左右各 45 度范围内慢慢移动\n");
    printf("    串口 az 应该跟着变: 声音偏左 -> az 为负, 偏右 -> 正\n");
#if MIC_NUM == 2
    printf(" 3) 两颗麦是左右横排, 只能定左右: 正前方(0) 和正后方(180) 显示一样\n");
    printf("    行尾的「镜像」就是另一半可能值; 想彻底解掉前后模糊, 得加 M2/M3 上 4 麦\n");
#else
    printf(" 3) 4 麦是三维阵列, az/el 都解, 没有镜像模糊\n");
#endif
    printf(" 4) [SOUND] 行是「检测到声音」的瞬时结果, 安静时不会刷屏\n");
    printf("========================================\n\n");
}

/* ----------------------- 入口 ----------------------- */

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    printf("\n");
    printf("=========================================\n");
    printf(" 05_soundloc  %d x ICS-43434 + BMI270\n", MIC_NUM);
    printf("-----------------------------------------\n");
    printf(" I2S : BCLK=GPIO%d  WS=GPIO%d  SD_A=GPIO%d (M0/M1)\n",
           PIN_I2S_BCLK, PIN_I2S_WS, PIN_I2S_SD_A);
#if MIC_HAS_PORT_B
    printf("       SD_B=GPIO%d (M2/M3)\n", PIN_I2S_SD_B);
#endif
    printf(" IMU : SDA=GPIO%d SCL=GPIO%d addr=0x%02X\n",
           PIN_IMU_SDA, PIN_IMU_SCL, IMU_I2C_ADDR);
    printf(" 阵列: ");
    for (int c = 0; c < MIC_NUM; c++) {
        printf("M%d ", c);
    }
    printf("\n");
    printf("=========================================\n");

    doa_init();
    doa_set_smoothing(DOA_SMOOTH_FRAMES);
    attitude_init();
    ESP_LOGI(TAG, "doa/attitude 初始化完成");

    /* 把每行采样窗的地址做成指针表（doa_process 需要 int32_t* ch[MIC_NUM]，
     * 直接强转二维数组会把样本值当成指针用 -> LoadProhibited） */
    for (int c = 0; c < MIC_NUM; c++) {
        s_win_ptr[c] = s_win[c];
    }

    err = imu_init(on_imu);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "IMU 初始化失败 (%s)，测向仍然可用，但没有姿态参考", esp_err_to_name(err));
    }

    err = mic_array_init(on_mic_block);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "麦克风初始化失败: %s", esp_err_to_name(err));
    }
    fflush(stdout);

    print_guide();

    bool checked = false;
    int tick = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200));
        print_line();

        /* 启动后 400 ms 左右声卡已经灌满一窗，跑一次自检 */
        if (!checked && s_fill >= MIC_WINDOW_FRAMES && ++tick >= 2) {
            checked = true;
            self_check();
            fflush(stdout);
        }

        /* 2 秒没收到音频块 -> 时钟或数据线有问题，免得对着死寂的串口发呆 */
        static int64_t t_last_check;
        const int64_t now = esp_timer_get_time();
        if (now - t_last_check > 2000000) {
            t_last_check = now;
            const int64_t lb = mic_array_last_block_us();
            if (lb == 0 || now - lb > 2000000) {
                ESP_LOGW(TAG, "音频无数据：检查 BCLK(GPIO%d)/WS(GPIO%d)/SD_A(GPIO%d) 接线",
                         PIN_I2S_BCLK, PIN_I2S_WS, PIN_I2S_SD_A);
            }
        }
    }
}
