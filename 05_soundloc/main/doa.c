#include "doa.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "fft.h"

#define TWO_PI_F  6.283185307179586f
#define N         MIC_WINDOW_FRAMES
#define NB        (N / 2 + 1)
#define FS        ((float)MIC_SAMPLE_RATE)
#define ADC_FULL  (8388608.0f)          /* 24bit 满量程 */

static const char *TAG = "doa";

#if MIC_NUM == 2
const uint8_t doa_pair_idx[DOA_PAIR_NUM][2] = {
    {0, 1}
};
#else
const uint8_t doa_pair_idx[DOA_PAIR_NUM][2] = {
    {0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}
};
#endif

static float s_pos[MIC_NUM][3];         /* 阵列坐标 (m) */
static float s_trim[MIC_NUM];           /* 每通道帧偏移补偿 (采样, 可分数) */
static float s_hann[N];
static int   s_klo, s_khi;              /* 分析频带 bin */
static int   s_maxlag;                  /* GCC 搜索窗口 (采样) */
static float s_pair_max_s[DOA_PAIR_NUM]; /* 每对最大物理声程差时间 (s) */

/* TDOA 时间中值滤波历史（帧数 1 = 关闭；由主程序 doa_set_smoothing 打开） */
#define TDOA_HIST_MAX 7
static int   s_smooth_n = 1;
static float s_thist_us[DOA_PAIR_NUM][TDOA_HIST_MAX];
static uint8_t s_thist_n[DOA_PAIR_NUM];
static uint8_t s_thist_pos[DOA_PAIR_NUM];

static float s_re[MIC_NUM][N];          /* 各通道频谱 */
static float s_im[MIC_NUM][N];
static float s_cr[N], s_ci[N];          /* PHAT 互谱 / IFFT 工作区 */
static float s_ir[N], s_ii[N];

/* ------------------------------------------------------------------ */

static inline int lag_idx(int lag)
{
    lag %= N;
    if (lag < 0) {
        lag += N;
    }
    return lag;
}

void doa_init(void)
{
    const float pos_mm[MIC_NUM][3] = MIC_POS_MM_INIT;
    for (int c = 0; c < MIC_NUM; c++) {
        for (int k = 0; k < 3; k++) {
            s_pos[c][k] = pos_mm[c][k] * 0.001f;
        }
        s_trim[c] = 0;
    }
    /* 跨通道帧偏移：同一根 SD 线上的两只麦克风共用一个 I2S 通道，
     * 另一条线上的一对共用另一个通道，两个通道之间可能有整数帧偏移。 */
#if MIC_HAS_PORT_B
    s_trim[2] = (float)I2S_TRIM_SAMPLES;
    s_trim[3] = (float)I2S_TRIM_SAMPLES;
#endif

    for (int i = 0; i < N; i++) {
        s_hann[i] = 0.5f - 0.5f * cosf(TWO_PI_F * (float)i / (float)(N - 1));
    }
    fft_init(N);

    s_klo = (int)ceilf(DOA_FMIN_HZ * (float)N / FS);
    s_khi = (int)floorf(DOA_FMAX_HZ * (float)N / FS);
    if (s_klo < 1) {
        s_klo = 1;
    }
    if (s_khi > NB - 2) {
        s_khi = NB - 2;
    }

    /* 搜索窗口按几何上限 + 余量确定（最大间距 / 声速 * 采样率） */
    float dmax = 0.0f;
    for (int a = 0; a < MIC_NUM; a++) {
        for (int b = a + 1; b < MIC_NUM; b++) {
            float dx = s_pos[a][0] - s_pos[b][0];
            float dy = s_pos[a][1] - s_pos[b][1];
            float dz = s_pos[a][2] - s_pos[b][2];
            float d = sqrtf(dx * dx + dy * dy + dz * dz);
            if (d > dmax) {
                dmax = d;
            }
        }
    }
    s_maxlag = (int)ceilf(dmax / SOUND_SPEED_MPS * FS) + 2;
    if (s_maxlag < 2) {
        s_maxlag = 2;
    }
    if (s_maxlag > N / 4) {
        s_maxlag = N / 4;
    }

    /* 每对的物理上界：|τ_ij| <= |r_i - r_j| / c。
     * 超过它只可能是反射峰、周期模糊或几何填错，直接丢弃这一对。 */
    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        const int a = doa_pair_idx[p][0], b = doa_pair_idx[p][1];
        const float dx = s_pos[a][0] - s_pos[b][0];
        const float dy = s_pos[a][1] - s_pos[b][1];
        const float dz = s_pos[a][2] - s_pos[b][2];
        s_pair_max_s[p] = sqrtf(dx * dx + dy * dy + dz * dz) / SOUND_SPEED_MPS;
    }

    ESP_LOGI(TAG, "阵列最大间距 %.1f mm, 搜索窗口 ±%d 采样, 频带 bin %d..%d (%d 个)",
             dmax * 1000.0f, s_maxlag, s_klo, s_khi, s_khi - s_klo + 1);
    for (int c = 0; c < MIC_NUM; c++) {
        ESP_LOGI(TAG, "  M%d = (%+.1f, %+.1f, %+.1f) mm", c,
                 s_pos[c][0] * 1000.0f, s_pos[c][1] * 1000.0f, s_pos[c][2] * 1000.0f);
    }
}

void doa_set_smoothing(int frames)
{
    if (frames < 1) {
        frames = 1;
    }
    if (frames > TDOA_HIST_MAX) {
        frames = TDOA_HIST_MAX;
    }
    s_smooth_n = frames;
    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        s_thist_n[p] = 0;
        s_thist_pos[p] = 0;
    }
}

/* ------------------------- 单对 GCC-PHAT ------------------------- */

static void pair_tdoa(int i, int j, float *tau_s, float *conf_out)
{
    memset(s_cr, 0, sizeof(s_cr));
    memset(s_ci, 0, sizeof(s_ci));

    /* 互谱 X_i * conj(X_j)，在频带内做 PHAT 归一化 */
    for (int k = s_klo; k <= s_khi; k++) {
        const float ar = s_re[i][k], ai = s_im[i][k];
        const float br = s_re[j][k], bi = s_im[j][k];
        float pr = ar * br + ai * bi;
        float pi = ai * br - ar * bi;
        const float mag = sqrtf(pr * pr + pi * pi);
        if (mag < 1e-12f) {
            continue;
        }
        pr /= mag;
        pi /= mag;
        s_cr[k] = pr;
        s_ci[k] = pi;
        s_cr[N - k] = pr;           /* 共轭对称，IFFT 得到实数相关序列 */
        s_ci[N - k] = -pi;
    }

    memcpy(s_ir, s_cr, sizeof(s_cr));
    memcpy(s_ii, s_ci, sizeof(s_ci));
    fft_run(s_ir, s_ii, true);      /* 逆变换即互相关，r[lag] 在实部 */

    /* 峰值搜索 */
    int best = 0;
    float bestv = -1e9f;
    for (int lag = -s_maxlag; lag <= s_maxlag; lag++) {
        const float v = s_ir[lag_idx(lag)];
        if (v > bestv) {
            bestv = v;
            best = lag;
        }
    }

    /* 噪声底：窗口内除峰顶以外的平均幅值 */
    float sum_abs = 0.0f;
    int cnt = 0;
    for (int lag = -s_maxlag; lag <= s_maxlag; lag++) {
        if (abs(lag - best) <= 1) {
            continue;
        }
        sum_abs += fabsf(s_ir[lag_idx(lag)]);
        cnt++;
    }
    const float floor_v = (cnt > 0) ? (sum_abs / (float)cnt) : 0.0f;

    /* 完全相干时 PHAT 相关峰的幅值只有 2*nb/N（nb = 频带 bin 数），
     * 所以要先按这个理论上限归一化，置信度才有统一的物理含义。 */
    const float nb = (float)(s_khi - s_klo + 1);
    const float peak_max = 2.0f * nb / (float)N;
    const float bv = bestv / peak_max;
    const float fl = floor_v / peak_max;
    float conf = (bv - fl) / (1.0f - fl + 1e-6f);
    if (conf < 0.0f) {
        conf = 0.0f;
    }
    if (conf > 1.0f) {
        conf = 1.0f;
    }

    /* 抛物线插值到亚采样精度 */
    const float y0 = s_ir[lag_idx(best - 1)];
    const float y1 = s_ir[lag_idx(best)];
    const float y2 = s_ir[lag_idx(best + 1)];
    const float denom = y0 - 2.0f * y1 + y2;
    float delta = 0.0f;
    if (fabsf(denom) > 1e-12f) {
        delta = 0.5f * (y0 - y2) / denom;
    }
    if (delta > 0.5f) {
        delta = 0.5f;
    }
    if (delta < -0.5f) {
        delta = -0.5f;
    }
    float tau = (float)best + delta;

    /* 相位斜率精修：φ_k = -2π k τ / N，对 k 做加权最小二乘。
     * 前提是粗估计已经把 2π 周期性解开（|τ| 足够小，几何上恒成立）。 */
    double num = 0.0, den = 0.0;
    for (int k = s_klo; k <= s_khi; k++) {
        const float ar = s_re[i][k], ai = s_im[i][k];
        const float br = s_re[j][k], bi = s_im[j][k];
        const float pr = ar * br + ai * bi;
        const float pi = ai * br - ar * bi;
        const float mag = sqrtf(pr * pr + pi * pi);
        if (mag < 1e-12f) {
            continue;
        }
        const float phi = atan2f(pi, pr);
        const float model = -TWO_PI_F * ((float)k * tau) / (float)N;
        const float d = phi - model;
        const float nwrap = nearbyintf(d / TWO_PI_F);
        const float phiu = phi - nwrap * TWO_PI_F;
        num += (double)mag * (double)k * (double)phiu;
        den += (double)mag * (double)k * (double)k;
    }
    if (den > 1e-6) {
        const float tau_ref = (float)(-((double)N / (double)TWO_PI_F) * num / den);
        if (fabsf(tau_ref - tau) < 1.0f &&
            fabsf(tau_ref) <= (float)s_maxlag + 0.5f) {
            tau = tau_ref;
        } else {
            conf *= 0.5f;           /* 相位与相关峰不一致/超出搜索窗，降权 */
        }
    }

    /* 扣掉已知的通道帧偏移 */
    tau -= (s_trim[i] - s_trim[j]);

    /* 注意符号：r(k) = IFFT{X_i·conj(X_j)} 的峰位是 δ = t_i - t_j
     * （i 比 j 晚到 δ>0）。对外约定是 τ_ij = t_j - t_i（>0 表示 i 早到），
     * 所以这里要取负。之前 4 麦自测里合成信号把延迟方向也写反了，
     * 两个错误互相抵消，看上去误差为 0；实际硬件会把方向解成反的。 */
    *tau_s = -tau / FS;
    *conf_out = conf;
}

/* ------------------------- 方向求解 ------------------------- */

static bool solve3x3(const float A[3][3], const float b[3], float x[3])
{
    const float det =
        A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
        A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
        A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    if (fabsf(det) < 1e-24f) {
        return false;
    }
    for (int col = 0; col < 3; col++) {
        float Mm[3][3];
        memcpy(Mm, A, sizeof(Mm));
        for (int r = 0; r < 3; r++) {
            Mm[r][col] = b[r];
        }
        const float d =
            Mm[0][0] * (Mm[1][1] * Mm[2][2] - Mm[1][2] * Mm[2][1]) -
            Mm[0][1] * (Mm[1][0] * Mm[2][2] - Mm[1][2] * Mm[2][0]) +
            Mm[0][2] * (Mm[1][0] * Mm[2][1] - Mm[1][1] * Mm[2][0]);
        x[col] = d / det;
    }
    return true;
}

/* 平面波模型 u·(r_i - r_j) = c·τ_ij 的加权最小二乘解，u 归一化为单位向量 */
static bool ls_solve_unit(const doa_result_t *r, uint8_t mask, float dir[3], int *used_out)
{
    float M[3][3] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
    float v[3] = {0.0f, 0.0f, 0.0f};
    int used = 0;

    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        if ((mask & (uint8_t)(1u << p)) == 0) {
            continue;
        }
        const int a = doa_pair_idx[p][0], b = doa_pair_idx[p][1];
        float A[3];
        for (int k = 0; k < 3; k++) {
            A[k] = s_pos[a][k] - s_pos[b][k];
        }
        const float rhs = SOUND_SPEED_MPS * r->tdoa_us[p] * 1e-6f;
        const float w = r->pair_conf[p] * r->pair_conf[p];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                M[i][j] += w * A[i] * A[j];
            }
            v[i] += w * A[i] * rhs;
        }
        used++;
    }
    *used_out = used;
    if (used < 3) {
        return false;
    }

    /* 轻微正则化：共面阵列的 z 行为 0，靠它保证可解（解出 uz≈0） */
    const float tr = M[0][0] + M[1][1] + M[2][2];
    const float lam = 1e-3f * tr + 1e-12f;
    M[0][0] += lam;
    M[1][1] += lam;
    M[2][2] += lam;

    float u[3];
    if (!solve3x3(M, v, u)) {
        return false;
    }
    float norm = sqrtf(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    if (norm < 1e-6f || norm > 5.0f) {
        return false;
    }
    for (int k = 0; k < 3; k++) {
        dir[k] = u[k] / norm;
    }
    return true;
}

/* 拟合 TDOA 向量的整体尺度增益 g（最小化 Σw(g·A·dir - cτ)²）。
 * 几何略有偏差或声源较近时 TDOA 可能整体偏大/偏小，方向仍然是对的；
 * 若按单位平面波硬算残差会把置信度压得很低，这里允许一个整体增益 g。 */
static float plane_gain(const doa_result_t *r, uint8_t mask, const float dir[3])
{
    double num = 0.0, den = 0.0;
    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        if ((mask & (uint8_t)(1u << p)) == 0) {
            continue;
        }
        const int a = doa_pair_idx[p][0], b = doa_pair_idx[p][1];
        float pred = 0.0f;
        for (int k = 0; k < 3; k++) {
            pred += (s_pos[a][k] - s_pos[b][k]) * dir[k];
        }
        const double rhs = (double)SOUND_SPEED_MPS * (double)r->tdoa_us[p] * 1e-6;
        const double w = (double)r->pair_conf[p] * (double)r->pair_conf[p];
        num += w * (double)pred * rhs;
        den += w * (double)pred * (double)pred;
    }
    if (den < 1e-18) {
        return 1.0f;
    }
    const double g = num / den;
    if (g < 0.4 || g > 2.5) {
        return 1.0f;
    }
    return (float)g;
}

/* 平面波模型的加权 RMS 残差 (mm)，带整体尺度增益 g */
static float plane_resid_mm(const doa_result_t *r, uint8_t mask, const float dir[3])
{
    float res2 = 0.0f, wsum = 0.0f;
    const float g = plane_gain(r, mask, dir);
    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        if ((mask & (uint8_t)(1u << p)) == 0) {
            continue;
        }
        const int a = doa_pair_idx[p][0], b = doa_pair_idx[p][1];
        float A[3];
        for (int k = 0; k < 3; k++) {
            A[k] = s_pos[a][k] - s_pos[b][k];
        }
        const float rhs = SOUND_SPEED_MPS * r->tdoa_us[p] * 1e-6f;
        const float w = r->pair_conf[p] * r->pair_conf[p];
        const float rv = g * (A[0] * dir[0] + A[1] * dir[1] + A[2] * dir[2]) - rhs;
        res2 += w * rv * rv;
        wsum += w;
    }
    return sqrtf(res2 / (wsum + 1e-9f)) * 1000.0f;
}

/* 近场精修：球面波模型下 |s-r_i| 的差而不是平面波投影。
 * 以远场方向 ±0.5m 处为初值做 Gauss-Newton 解声源位置 s（3 个未知数），
 * 方向取 s/|s|。近场（20~50cm）时能修正距离差曲率带来的几度偏差；
 * 远场时 s 会收敛到远处，方向与远场解基本一致。失败则返回 false。 */
#if DOA_NEARFIELD
static bool refine_nearfield(const doa_result_t *r, uint8_t mask, const float u0[3],
                             float dir_out[3], float *resid_mm_out, float *range_out)
{
    const float c = SOUND_SPEED_MPS;
    float s[3] = {u0[0] * 0.5f, u0[1] * 0.5f, u0[2] * 0.5f};

    for (int it = 0; it < 12; it++) {
        float M[3][3] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
        float g[3] = {0.0f, 0.0f, 0.0f};
        for (int p = 0; p < DOA_PAIR_NUM; p++) {
            if ((mask & (uint8_t)(1u << p)) == 0) {
                continue;
            }
            const int a = doa_pair_idx[p][0], b = doa_pair_idx[p][1];
            float da[3], db[3];
            for (int k = 0; k < 3; k++) {
                da[k] = s[k] - s_pos[a][k];
                db[k] = s[k] - s_pos[b][k];
            }
            const float la = sqrtf(da[0] * da[0] + da[1] * da[1] + da[2] * da[2]) + 1e-9f;
            const float lb = sqrtf(db[0] * db[0] + db[1] * db[1] + db[2] * db[2]) + 1e-9f;
            /* τ_ij = (|s-r_j| - |s-r_i|)/c */
            const float f = (lb - la) - c * r->tdoa_us[p] * 1e-6f;
            float J[3];
            for (int k = 0; k < 3; k++) {
                J[k] = db[k] / lb - da[k] / la;
            }
            const float w = r->pair_conf[p] * r->pair_conf[p];
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    M[i][j] += w * J[i] * J[j];
                }
                g[i] += w * J[i] * f;
            }
        }
        const float tr = M[0][0] + M[1][1] + M[2][2];
        const float lam = 1e-9f * tr + 1e-15f;
        M[0][0] += lam;
        M[1][1] += lam;
        M[2][2] += lam;
        const float rhs3[3] = {-g[0], -g[1], -g[2]};
        float ds[3];
        if (!solve3x3(M, rhs3, ds)) {
            return false;
        }
        s[0] += ds[0];
        s[1] += ds[1];
        s[2] += ds[2];
        float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
        if (n < 0.05f) {
            const float k = 0.05f / (n + 1e-9f);
            s[0] *= k; s[1] *= k; s[2] *= k;
        } else if (n > 10.0f) {
            const float k = 10.0f / n;
            s[0] *= k; s[1] *= k; s[2] *= k;
        }
        if (fabsf(ds[0]) + fabsf(ds[1]) + fabsf(ds[2]) < 1e-5f) {
            break;
        }
    }
    const float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    if (!(n > 1e-6f) || n > 1e6f) {
        return false;
    }
    const float dir[3] = {s[0] / n, s[1] / n, s[2] / n};
    if (u0[0] * dir[0] + u0[1] * dir[1] + u0[2] * dir[2] < 0.5f) {
        return false;               /* 与远场解偏太远，认为没收敛，放弃 */
    }

    float res2 = 0.0f, wsum = 0.0f;
    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        if ((mask & (uint8_t)(1u << p)) == 0) {
            continue;
        }
        const int a = doa_pair_idx[p][0], b = doa_pair_idx[p][1];
        float da[3], db[3];
        for (int k = 0; k < 3; k++) {
            da[k] = s[k] - s_pos[a][k];
            db[k] = s[k] - s_pos[b][k];
        }
        const float la = sqrtf(da[0] * da[0] + da[1] * da[1] + da[2] * da[2]) + 1e-9f;
        const float lb = sqrtf(db[0] * db[0] + db[1] * db[1] + db[2] * db[2]) + 1e-9f;
        const float f = (lb - la) - c * r->tdoa_us[p] * 1e-6f;
        const float w = r->pair_conf[p] * r->pair_conf[p];
        res2 += w * f * f;
        wsum += w;
    }
    *resid_mm_out = sqrtf(res2 / (wsum + 1e-9f)) * 1000.0f;
    *range_out = n;
    memcpy(dir_out, dir, sizeof(dir));
    return true;
}
#endif

void doa_process(const int32_t *const ch[MIC_NUM], doa_result_t *out)
{
    memset(out, 0, sizeof(*out));

    /* 1. 各通道预处理 + FFT */
    for (int c = 0; c < MIC_NUM; c++) {
        const int32_t *x = ch[c];
        double sum = 0.0;
        for (int i = 0; i < N; i++) {
            sum += (double)x[i];
        }
        const float mean = (float)(sum / (double)N);
        double sum2 = 0.0;
        for (int i = 0; i < N; i++) {
            const float v = (float)x[i] - mean;
            sum2 += (double)v * (double)v;
            s_re[c][i] = v * s_hann[i];
            s_im[c][i] = 0.0f;
        }
        fft_run(s_re[c], s_im[c], false);

        const float rms = sqrtf((float)(sum2 / (double)N)) / ADC_FULL;
        out->rms_db[c] = 20.0f * log10f(rms + 1e-9f);
    }

    /* 2. 六对 TDOA */
    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        float tau = 0.0f, conf = 0.0f;
        pair_tdoa(doa_pair_idx[p][0], doa_pair_idx[p][1], &tau, &conf);
        if (fabsf(tau) > s_pair_max_s[p] * 1.02f + 5e-6f) {
            conf = 0.0f;            /* 超出物理上界：这一对作废 */
        }
        out->tdoa_us[p] = tau * 1e6f;
        out->pair_conf[p] = conf;
        if (conf >= DOA_PAIR_CONF_MIN) {
            out->pair_mask |= (uint8_t)(1u << p);
        }
    }

    /* 2b. TDOA 时间中值滤波（4 麦）。有效对不足 3 对视为静音/丢帧，清历史。 */
#if MIC_NUM > 2
    if (s_smooth_n > 1) {
        int nv = 0;
        for (int p = 0; p < DOA_PAIR_NUM; p++) {
            if (out->pair_mask & (uint8_t)(1u << p)) {
                nv++;
            }
        }
        if (nv < 3) {
            for (int p = 0; p < DOA_PAIR_NUM; p++) {
                s_thist_n[p] = 0;
                s_thist_pos[p] = 0;
            }
        } else {
            for (int p = 0; p < DOA_PAIR_NUM; p++) {
                if ((out->pair_mask & (uint8_t)(1u << p)) == 0) {
                    continue;
                }
                s_thist_us[p][s_thist_pos[p]] = out->tdoa_us[p];
                s_thist_pos[p] = (uint8_t)((s_thist_pos[p] + 1) % s_smooth_n);
                if (s_thist_n[p] < (uint8_t)s_smooth_n) {
                    s_thist_n[p]++;
                }
                const int n = s_thist_n[p];
                float v[TDOA_HIST_MAX];
                for (int k = 0; k < n; k++) {
                    v[k] = s_thist_us[p][k];
                }
                for (int a = 1; a < n; a++) {
                    const float t = v[a];
                    int b = a - 1;
                    while (b >= 0 && v[b] > t) {
                        v[b + 1] = v[b];
                        b--;
                    }
                    v[b + 1] = t;
                }
                out->tdoa_us[p] = (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
            }
        }
    }
#endif

#if MIC_NUM == 2
    /* ---- 两麦：只有一个 TDOA，只能定出"沿阵轴的分量" ----
     * u 与阵轴 n 的内积 = c·τ01 / |r0-r1|；另一维在前后之间对称，
     * 所以这里把解放在前半球，并标记 ambiguous，同时给出镜像角。 */
    if ((out->pair_mask & 1u) == 0) {
        out->valid = false;
        return;
    }

    float nx = s_pos[0][0] - s_pos[1][0];
    float ny = s_pos[0][1] - s_pos[1][1];
    float nz = s_pos[0][2] - s_pos[1][2];
    const float dlen = sqrtf(nx * nx + ny * ny + nz * nz);
    if (dlen < 1e-6f) {
        out->valid = false;
        return;
    }
    nx /= dlen;
    ny /= dlen;
    nz /= dlen;

    float proj = SOUND_SPEED_MPS * out->tdoa_us[0] * 1e-6f / dlen;
    if (proj > 1.0f) {
        proj = 1.0f;
    }
    if (proj < -1.0f) {
        proj = -1.0f;
    }

    /* 找一个与阵轴垂直、朝向"前方"的单位向量 f，用来补出可解平面内的分量 */
    float fx = 0.0f, fy = 1.0f, fz = 0.0f;
    const float fn = fx * nx + fy * ny + fz * nz;
    fx -= fn * nx;
    fy -= fn * ny;
    fz -= fn * nz;
    float flen = sqrtf(fx * fx + fy * fy + fz * fz);
    if (flen < 1e-3f) {                     /* 阵轴就是 y 轴时退化成 z 轴 */
        fx = 0.0f;
        fy = 0.0f;
        fz = 1.0f;
        flen = 1.0f;
    }
    const float side = sqrtf(fmaxf(0.0f, 1.0f - proj * proj)) / flen;

    out->dir[0] = proj * nx + side * fx;
    out->dir[1] = proj * ny + side * fy;
    out->dir[2] = proj * nz + side * fz;
    out->resid_mm = 0.0f;                   /* 单对无残差概念 */
    out->conf = out->pair_conf[0];
    out->valid = true;
#else
    /* 3. 加权最小二乘解 u（单位向量）：u·(r_i - r_j) = c·τ_ij */
    uint8_t mask = out->pair_mask;
    int used = 0;
    if (!ls_solve_unit(out, mask, out->dir, &used)) {
        out->valid = false;
        return;
    }

    /* 3b. 鲁棒剔除：残差明显大于其他配对的离群对，去掉后重解（最多剔 2 对） */
    for (int pass = 0; pass < 2 && used >= 4; pass++) {
        float res2 = 0.0f, wsum = 0.0f, worst_r = 0.0f;
        int worst_p = -1;
        const float gsc = plane_gain(out, mask, out->dir);
        for (int p = 0; p < DOA_PAIR_NUM; p++) {
            if ((mask & (uint8_t)(1u << p)) == 0) {
                continue;
            }
            const int a = doa_pair_idx[p][0], b = doa_pair_idx[p][1];
            float A[3];
            for (int k = 0; k < 3; k++) {
                A[k] = s_pos[a][k] - s_pos[b][k];
            }
            const float rhs = SOUND_SPEED_MPS * out->tdoa_us[p] * 1e-6f;
            const float rv = fabsf(gsc * (A[0] * out->dir[0] + A[1] * out->dir[1] +
                                          A[2] * out->dir[2]) - rhs);
            const float w = out->pair_conf[p] * out->pair_conf[p];
            res2 += w * rv * rv;
            wsum += w;
            if (rv > worst_r) {
                worst_r = rv;
                worst_p = p;
            }
        }
        const float rms = sqrtf(res2 / (wsum + 1e-12f));
        if (worst_p < 0 || worst_r < DOA_RESID_MM_OK * 0.001f || worst_r < 2.0f * rms) {
            break;
        }
        const uint8_t m2 = mask & (uint8_t)~(1u << worst_p);
        float d2[3];
        int u2 = 0;
        if (!ls_solve_unit(out, m2, d2, &u2) || u2 < 3) {
            break;
        }
        if (plane_resid_mm(out, m2, d2) >= rms * 1000.0f * 0.97f) {
            break;
        }
        mask = m2;
        used = u2;
        memcpy(out->dir, d2, sizeof(d2));
    }
    out->pair_mask = mask;

    /* 3c. 近场球面波精修（失败则保留远场解） */
    float resid_mm = plane_resid_mm(out, mask, out->dir);
#if DOA_NEARFIELD
    float dir_nf[3], resid_nf = 0.0f, range_nf = 0.0f;
    const bool nf_ok = refine_nearfield(out, mask, out->dir, dir_nf, &resid_nf, &range_nf);
#ifdef DOA_DEBUG_NF
    extern int printf(const char *, ...);
    printf("  [nf] plane=%.2fmm ok=%d range=%.3fm nfres=%.2fmm far=(%.3f %.3f %.3f) nf=(%.3f %.3f %.3f) mask=%02x\n",
           (double)resid_mm, (int)nf_ok, (double)range_nf, (double)resid_nf,
           (double)out->dir[0], (double)out->dir[1], (double)out->dir[2],
           (double)dir_nf[0], (double)dir_nf[1], (double)dir_nf[2], (unsigned)mask);
#endif
    if (nf_ok &&
        range_nf <= DOA_NEARFIELD_MAX_RANGE_M &&
        resid_nf <= DOA_NEARFIELD_RESID_RATIO * resid_mm) {
        memcpy(out->dir, dir_nf, sizeof(dir_nf));
        resid_mm = resid_nf;
    }
#endif
    out->resid_mm = resid_mm;

    /* 4. 残差 → 置信度 */
    float conf_sum = 0.0f;
    for (int p = 0; p < DOA_PAIR_NUM; p++) {
        if (mask & (uint8_t)(1u << p)) {
            conf_sum += out->pair_conf[p];
        }
    }
    const float fit = 1.0f / (1.0f + (out->resid_mm / DOA_RESID_MM_OK) * (out->resid_mm / DOA_RESID_MM_OK));
    out->conf = (conf_sum / (float)used) * fit;
    out->valid = true;

#endif

    out->az_deg = atan2f(out->dir[0], out->dir[1]) * 57.2957795f;
    /* 两麦阵只能定出阵轴分量：前半球解与它的镜像解同样成立 */
    out->ambiguous = (MIC_NUM == 2);
    out->mirror_az_deg = 180.0f - out->az_deg;
    float uz = out->dir[2];
    if (uz > 1.0f) {
        uz = 1.0f;
    }
    if (uz < -1.0f) {
        uz = -1.0f;
    }
    out->el_deg = asinf(uz) * 57.2957795f;
}
