/* 4 麦克风 TDOA 测向 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DOA_PAIR_NUM  (MIC_NUM * (MIC_NUM - 1) / 2)

/* 麦克风配对顺序：2 路 -> (0,1)；4 路 -> (0,1)(0,2)(0,3)(1,2)(1,3)(2,3) */
/* 参与 TDOA 的麦克风对；doa.c 里定义，测试代码也用它打印 */
extern const uint8_t doa_pair_idx[DOA_PAIR_NUM][2];

typedef struct {
    bool     valid;                       /* 本次结果是否可信 */
    bool     ambiguous;                   /* true = 有镜像解（2 麦时前后分不开） */
    float    mirror_az_deg;               /* 镜像解的方位角（2 麦时 = 180 - az） */
    float    dir[3];                      /* 设备坐标单位向量，x 右 / y 前 / z 上 */
    float    az_deg;                      /* 水平角，正前方为 0，右为正 */
    float    el_deg;                      /* 俯仰角，向上为正 */
    float    conf;                        /* 0..1 综合置信度 */
    float    resid_mm;                    /* 最小二乘残差 (mm) */
    float    tdoa_us[DOA_PAIR_NUM];       /* TDOA (us)，已扣除通道偏移；>0 表示 pair[0] 比 pair[1] 早到 */
    float    pair_conf[DOA_PAIR_NUM];     /* 每对 GCC-PHAT 置信度 */
    uint8_t  pair_mask;                   /* 参与求解的配对位图 */
    float    rms_db[MIC_NUM];             /* 各通道电平 dBFS */
} doa_result_t;

void doa_init(void);
/* 开启 TDOA 时间中值滤波（帧数 1..7，1=关闭）。固件用；PC 主机自测不调用即保持原样。 */
void doa_set_smoothing(int frames);

/* ch[c] 指向第 c 个麦克风的 MIC_WINDOW_FRAMES 个 24bit 左对齐样本 */
void doa_process(const int32_t *const ch[MIC_NUM], doa_result_t *out);

#ifdef __cplusplus
}
#endif
