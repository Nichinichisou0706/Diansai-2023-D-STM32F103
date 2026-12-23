#include "iqdemod.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

/* 序列缓冲上限: 8192/8 = 1024 个 I/Q 点, 留余量 */
#define SEQ_MAX  1030
static float env_buf[SEQ_MAX];   /* 包络序列 A[n]=sqrt(I^2+Q^2) */
static float frq_buf[SEQ_MAX];   /* 瞬时相位差序列(rad/sample), 供 FM 鉴频 */
static float frq_gate[SEQ_MAX];  /* 门控后频率序列: 只含有载波(env高)的样本, 区分ASK/FSK */

/* ---- DAC 解调输出缓冲区 ----
 * IQ_Analyze 判决后填充, main.c 读取后通过 DACOUT 输出。
 * iq_dac_len=0 表示无输出(CW/无信号)。 */
u16 iq_dac_buf[SEQ_MAX];
u16 iq_dac_len = 0;

/* DAC 填充用的中间保存区: 在 AM/FM 支路销毁 env/frq 之前保存原始数据 */
static u16  dac_env_save[SEQ_MAX];   /* env_buf 缩放为 12-bit */
static float dac_frq_save[SEQ_MAX];  /* frq_buf 原始浮点副本 */
static u16  dac_frq_save_len;        /* frq 数据长度(num-1) */

/* 候选调制频率(题目规定 F ∈ {1,2,3,4,5}kHz) */
static const float F_CAND[] = {1000.0f, 2000.0f, 3000.0f, 4000.0f, 5000.0f};
#define F_CAND_NUM  (sizeof(F_CAND)/sizeof(F_CAND[0]))

/**
 * @brief  从原始 GPIOC->IDR 重组 12bit 数字量
 */
static u16 raw_to_code(u16 idr)
{
    return (u16)(idr & 0x00FF) | (u16)((idr >> 2) & 0x0F00);
}

/**
 * @brief  广义 Goertzel: 求序列在归一化角频率 w 处的单频谱线幅度 |X|
 * @note   窄带相干累加, 抗噪远优于 RMS。返回 |X|(未除 N)。
 */
static float goertzel_mag(const float *x, s32 N, float w)
{
    float coeff = 2.0f * cosf(w);
    float s0, s1 = 0.0f, s2 = 0.0f;
    float re, im;
    s32 i;

    for (i = 0; i < N; i++)
    {
        s0 = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    re = s1 - s2 * cosf(w);
    im = s2 * sinf(w);
    return sqrtf(re * re + im * im);
}

/* 窗函数表(按实际长度即时生成, 与序列共用最大长度) */
static float win_buf[SEQ_MAX];

/**
 * @brief  生成长度 N 的 Hamming 窗到 win_buf, 返回相干增益 CG=mean(win)
 * @note   Hamming: w[n]=0.54-0.46*cos(2*pi*n/(N-1))。
 *         与 Hann 相比: 第一旁瓣抑制更好(-43dB vs -32dB),
 *         边缘不归零(最小值 0.08), 保留更多有效数据,
 *         对包络谱纯度估计更精确, 利于 AM vs ASK 区分。
 *         用实际累加的 CG(而非理论 0.54), 补偿更精确。
 */
static float gen_hamming(s32 N)
{
    s32 i;
    float sum = 0.0f;
    if (N <= 1) { win_buf[0] = 1.0f; return 1.0f; }
    for (i = 0; i < N; i++)
    {
        win_buf[i] = 0.54f - 0.46f * cosf(2.0f * M_PI * i / (N - 1));
        sum += win_buf[i];
    }
    return sum / (float)N;
}

/**
 * @brief  就地对 x[] 加 Hamming 窗(win_buf 须已由 gen_hamming 生成同长度)
 */
static void apply_hamming(float *x, s32 N)
{
    s32 i;
    for (i = 0; i < N; i++) x[i] *= win_buf[i];
}

/**
 * @brief  去直流并返回均值; 就地修改 x[] 为交流分量
 */
static float remove_dc(float *x, s32 N)
{
    float s = 0.0f, dc;
    s32 i;
    for (i = 0; i < N; i++) s += x[i];
    dc = s / N;
    for (i = 0; i < N; i++) x[i] -= dc;
    return dc;
}

/**
 * @brief  求序列总能量 sum(x^2)(用于谱纯度分母, 应在加窗前调用)
 */
static float total_power(const float *x, s32 N)
{
    float s = 0.0f;
    s32 i;
    for (i = 0; i < N; i++) s += x[i] * x[i];
    return s;
}

/**
 * @brief  在 5 个候选频率上 Goertzel 取最强谱线
 * @param  x   : 已去直流的交流序列
 * @param  N   : 长度
 * @param  fenv: 序列采样率
 * @param  pf  : 输出最强频率 Hz
 * @retval 最强谱线幅度 |X|
 */
static float scan_cand(const float *x, s32 N, float fenv, float *pf)
{
    float best = 0.0f, bf = 0.0f;
    u32 ci;
    for (ci = 0; ci < F_CAND_NUM; ci++)
    {
        float w = 2.0f * M_PI * F_CAND[ci] / fenv;
        float m = goertzel_mag(x, N, w);
        if (m > best) { best = m; bf = F_CAND[ci]; }
    }
    *pf = bf;
    return best;
}

/* ============================================================
 * 键控(2ASK/2FSK)检测辅助函数
 * 通用设计: 双电平分析 + 边沿码速率估计, 2PSK 亦可复用码速率框架。
 * ============================================================ */

/* 双电平分析结果 */
typedef struct
{
    float lo;        /* 低电平均值 */
    float hi;        /* 高电平均值 */
    float sep;       /* 分离度 = (hi-lo)/内部抖动RMS, 越大越像方波 */
    float thr;       /* 二值化阈值 = (hi+lo)/2 */
    float mid_ratio; /* 中间带(过渡区)点占比: 方波极低, 正弦高 */
    float bal;       /* 电平平衡度 = min(nlo,nhi)/N: 双电平方波≈0.5,
                      * 单电平+稀疏尖峰(如2PSK的频率序列)≈0(极不平衡) */
} bilevel_t;

/**
 * @brief  双电平分析: 判断序列 x 是否为"双电平方波", 并求两电平与分离度
 * @note   算法: 以 均值 为初始阈值做一次 K-means(2类)迭代若干轮, 得 lo/hi;
 *         再算各点到所属电平的残差 RMS(电平内抖动), 分离度 sep=(hi-lo)/抖动。
 *         键控方波 sep 高; AM/FM 正弦是连续分布, sep 低。
 */
static void analyze_bilevel(const float *x, s32 N, bilevel_t *bl)
{
    float lo, hi, thr, mean = 0.0f;
    s32 i, it;

    for (i = 0; i < N; i++) mean += x[i];
    mean /= N;
    thr = mean;

    /* K-means(k=2) 迭代 8 轮, 收敛出两电平中心 */
    lo = mean; hi = mean;
    for (it = 0; it < 8; it++)
    {
        float slo = 0, shi = 0; s32 nlo = 0, nhi = 0;
        for (i = 0; i < N; i++)
        {
            if (x[i] < thr) { slo += x[i]; nlo++; }
            else            { shi += x[i]; nhi++; }
        }
        lo = nlo ? slo / nlo : mean;
        hi = nhi ? shi / nhi : mean;
        thr = 0.5f * (lo + hi);
    }

    /* 电平内抖动 RMS: 各点到所属电平中心的残差 */
    {
        float ss = 0.0f, d;
        for (i = 0; i < N; i++)
        {
            d = (x[i] < thr) ? (x[i] - lo) : (x[i] - hi);
            ss += d * d;
        }
        {
            float jit = sqrtf(ss / (float)N);
            bl->sep = (jit > 1e-6f) ? ((hi - lo) / jit) : 0.0f;
        }
    }

    /* 中间带占比: 落在 [lo+0.25*(hi-lo), hi-0.25*(hi-lo)] 内的点比例。
     * 方波跳变快、极少停在过渡区 -> 占比低(<0.15);
     * 正弦(AM/FM)在中间连续经过 -> 占比高(>0.3)。
     * 这是区分"方波 vs 正弦"最本质的判据, 弥补 sep 在大 ma/mf 时可能偏高的不足。 */
    {
        float span = hi - lo;
        float band_lo = lo + 0.25f * span;
        float band_hi = hi - 0.25f * span;
        s32   nmid = 0;
        for (i = 0; i < N; i++)
            if (x[i] > band_lo && x[i] < band_hi) nmid++;
        bl->mid_ratio = (float)nmid / (float)N;
    }

    /* 电平平衡度 = min(低电平点数, 高电平点数) / N。
     * 2FSK: 两载频各占约一半 -> bal≈0.5(平衡);
     * 2PSK 的频率序列: 大部分平坦(一个电平) + 稀疏±π尖峰(另一电平) -> bal≈0(极不平衡)。
     * 用它把 2PSK 挡在 2FSK 判据之外。 */
    {
        s32 nlo = 0, nhi = 0;
        for (i = 0; i < N; i++)
            if (x[i] < thr) nlo++; else nhi++;
        bl->bal = (float)((nlo < nhi) ? nlo : nhi) / (float)N;
    }

    bl->lo = lo; bl->hi = hi; bl->thr = thr;
}

/**
 * @brief  由二值化边沿估计码元速率 Rc, 并吸附到候选 {6,8,10}kbps
 * @param  x    : 待二值化序列
 * @param  N    : 长度
 * @param  thr  : 二值化阈值
 * @param  fenv : 序列采样率 Hz
 * @retval 吸附后的 Rc(bps); 若边沿不足返回 0
 * @note   随机 NRZ 码必含孤立单码元, 故相邻边沿的"最小间隔"≈码元宽 Tb。
 *         用较稳健的"较短间隔分位"估 Tb, 再吸附到最近候选档。
 *         此函数对 2ASK/2FSK/2PSK 通用(传入各自的判决序列即可)。
 */
static float estimate_rc(const float *x, s32 N, float thr, float fenv)
{
    s32 i, prev_edge = -1, ng = 0;
    s32 gaps[256];
    s32 last = (x[0] >= thr) ? 1 : 0;

    /* 收集相邻边沿间隔(单位: 采样点), 同时过滤掉 2FSK 频率跳变伪边沿:
     * IQ 窗跨符号边界时, frq 值落在两电平中间, 二值化时产生一对仅隔 1 点的
     * 伪跳变(gap≈1), 会污染低分位统计。10k bps 下最小合法 gap=20, 取 8
     * (约半个 IQ 窗)作为过滤下限, 安全避开所有伪边沿。 */
    for (i = 1; i < N; i++)
    {
        s32 b = (x[i] >= thr) ? 1 : 0;
        if (b != last)
        {
            s32 gap = (prev_edge >= 0) ? (i - prev_edge) : -1;
            if (gap >= 8 && ng < 256)      /* 滤掉 <8 的伪间隙 */
                gaps[ng++] = gap;
            else if (gap >= 1)
                continue;                  /* 伪间隙: 保留 prev_edge 不更新, 合并到下一次 */
            prev_edge = i;
            last = b;
        }
    }
    if (ng < 3) return 0.0f;    /* 边沿太少, 无法可靠估计 */

    /* 取间隔的中位数(50% 分位)作为单码元宽 Tb 的估计。
     * 随机码 gap 服从几何分布: P(1Tb)=0.5, P(2Tb)=0.25, P(3Tb)=0.125...
     * => 中位数恰好落在 1Tb, 既不被高端长连码(2Tb/3Tb)拉高, 也不被
     * 低端抖动噪声污染 —— 这是关键。原先用 20% 分位, 小频偏 2FSK 两载频
     * 电平差小、相位噪声使其在阈值附近频繁抖动, 产生大量 8~20 的短交叉
     * (过了 <8 过滤), 20% 分位落进这片抖动 -> rc_raw 偏大 -> 误判 10k。
     * 中位数容忍近 50% 的低端噪声, 远比 20% 分位鲁棒。 */
    {
        /* 简单选择排序求第 k 小(ng<=256, 可接受) */
        s32 a, b, tmp;
        for (a = 0; a < ng - 1; a++)
            for (b = a + 1; b < ng; b++)
                if (gaps[b] < gaps[a]) { tmp = gaps[a]; gaps[a] = gaps[b]; gaps[b] = tmp; }

        {
            s32 kidx = ng / 2;                 /* 50% 分位(中位数) */
            if (kidx >= ng) kidx = ng - 1;     /* 防御: ng 可能很小(连码过长) */
            float tb = (float)gaps[kidx];      /* 码元宽, 采样点 */
            float rc_raw = fenv / tb;          /* 原始码速率 bps */

            /* 吸附到最近候选 {6,8,10}kbps */
            float cand[3]; float best; s32 j, bi;
            cand[0] = RC_CAND_HZ_0; cand[1] = RC_CAND_HZ_1; cand[2] = RC_CAND_HZ_2;
            bi = 0; best = 1e30f;
            for (j = 0; j < 3; j++)
            {
                float dd = rc_raw - cand[j]; if (dd < 0) dd = -dd;
                if (dd < best) { best = dd; bi = j; }
            }
            return cand[bi];
        }
    }
}

/**
 * @brief  包络恒定性: 变异系数 CV = std/mean
 * @note   CV 小 -> 恒包络(CW/FM/2FSK/2PSK); CV 大 -> AM/2ASK。
 */
static float envelope_cv(const float *env, s32 N)
{
    float mean = 0.0f, var = 0.0f, d;
    s32 i;
    for (i = 0; i < N; i++) mean += env[i];
    mean /= N;
    if (mean < 1e-6f) return 1e9f;
    for (i = 0; i < N; i++) { d = env[i] - mean; var += d * d; }
    var /= N;
    return sqrtf(var) / mean;
}

/**
 * @brief  2PSK 检测: 恒包络下, 检测 frq 的 ±π 相位尖峰, 重建码序列估 Rc
 * @param  frq  : 瞬时相位差序列(rad/sample)
 * @param  N    : 长度
 * @param  fenv : 序列采样率 Hz
 * @param  p_rc : 输出码速率(吸附候选后)
 * @retval 检测到的相位尖峰数; 0 表示不是 2PSK
 * @note   原理: 2PSK 相位平时平坦, 仅在码元跳变处出现 |Δφ|≈π 的尖峰。
 *         先去 frq 偏置(残余载频/漂移), 再找超过 PSK_SPIKE_MIN 的尖峰,
 *         每个尖峰=一次码元翻转。用尖峰位置间隔估码元宽 -> Rc。
 *         尖峰是宽带脉冲, 与 FM(相位平滑正弦)、CW(无跳变)截然不同。
 */
static s32 psk_detect(const float *frq, s32 N, float fenv, float *p_rc)
{
    float bias = 0.0f;
    s32 i, cnt = 0, prev = -1, ng = 0;
    s32 gaps[256];

    *p_rc = 0.0f;
    if (N < 16) return 0;

    /* frq 偏置 = 均值(残余载频折叠 + 漂移); 尖峰是相对偏置的突跳 */
    for (i = 0; i < N; i++) bias += frq[i];
    bias /= N;

    /* 找相位尖峰: |frq-bias| 超过门限, 且需回落(避免同一跳变重复计数) */
    {
        s32 armed = 1;
        for (i = 0; i < N; i++)
        {
            float dev = frq[i] - bias;
            if (dev < 0) dev = -dev;
            if (armed && dev > PSK_SPIKE_MIN)
            {
                cnt++;
                if (prev >= 0 && ng < 256) gaps[ng++] = i - prev;
                prev = i;
                armed = 0;                 /* 触发后暂停, 等回落 */
            }
            else if (!armed && dev < PSK_SPIKE_MIN * 0.5f)
            {
                armed = 1;                 /* 回落, 可再次触发 */
            }
        }
    }

    if (cnt < PSK_SPIKE_CNT_MIN) return 0;   /* 尖峰太少, 不是 2PSK */

    /* 用尖峰间隔的较小分位估码元宽 Tb, 吸附候选码速率(复用同款逻辑) */
    if (ng >= 3)
    {
        s32 a, b, tmp;
        for (a = 0; a < ng - 1; a++)
            for (b = a + 1; b < ng; b++)
                if (gaps[b] < gaps[a]) { tmp = gaps[a]; gaps[a] = gaps[b]; gaps[b] = tmp; }
        {
            float tb = (float)gaps[ng / 5];
            float rc_raw = fenv / tb;
            float cand[3]; float best; s32 j, bi;
            cand[0] = RC_CAND_HZ_0; cand[1] = RC_CAND_HZ_1; cand[2] = RC_CAND_HZ_2;
            bi = 0; best = 1e30f;
            for (j = 0; j < 3; j++)
            {
                float dd = rc_raw - cand[j]; if (dd < 0) dd = -dd;
                if (dd < best) { best = dd; bi = j; }
            }
            *p_rc = cand[bi];
        }
    }
    return cnt;
}

/**
 * @brief  正交解调主函数: I/Q -> 包络(AM/2ASK) + 瞬时频率(FM/2FSK/2PSK) -> 判型
 */
void IQ_Analyze(const u16 *raw, u16 n, mod_result_t *res)
{
    s32 i, k;
    s32 mean, acc;
    u16 num = 0;              /* I/Q 点数 */
    float prevI = 0.0f, prevQ = 0.0f;
    float fenv;
    float env_dc;
    float am_mag, am_f, ma;
    float ma_raw = 0.0f;      /* 未加经验补偿的 ma, 专用于"包络是否平坦"守卫 */
    float fm_mag, fm_f, df_max, mf;
    float am_purity = 0.0f, fm_purity = 0.0f;   /* 谱纯度: 单频功率/总交流功率 */
    /* 键控检测变量 */
    bilevel_t env_bl, frq_bl;         /* 包络/瞬时频率的双电平分析 */
    float env_rc = 0.0f, frq_rc = 0.0f;
    int   is_ask = 0, is_fsk = 0;
    /* 2PSK 检测变量 */
    float env_cv = 1e9f;              /* 包络变异系数(恒包络守卫) */
    float psk_rc = 0.0f;              /* 2PSK 码速率 */
    s32   psk_spikes = 0;             /* 相位尖峰数 */
    int   is_psk = 0;

    /* 结果字段先清零, 保证任何分支都不残留旧值 */
    res->type = MOD_CW;
    res->ma = 0.0f;  res->mf = 0.0f;  res->df_max = 0.0f;
    res->freq = 0.0f;  res->rc = 0.0f;  res->fsk_h = 0.0f;
    res->sig_lvl = 0.0f;  res->env_num = 0;
    res->dbg_mf = 0.0f;  res->dbg_df = 0.0f;
    res->dbg_fm_pur = 0.0f;  res->dbg_ma_raw = 0.0f;

    /* ---- 1. 去直流(整段均值, 消 ADC 偏置) ---- */
    acc = 0;
    for (i = 0; i < n; i++) acc += raw_to_code(raw[i]);
    mean = (s32)(acc / n);

    /* ---- 1b. 输入信号强度检测: 去直流后码值 RMS ----
     * 空载时仅噪声(RMS 极小), 低于门限直接判"无信号", 不再解调,
     * 从根本上避免空载时 ma/mf 随机跳变、屏幕乱显示。 */
    {
        float sq = 0.0f, d;
        for (i = 0; i < n; i++)
        {
            d = (float)((s32)raw_to_code(raw[i]) - mean);
            sq += d * d;
        }
        res->sig_lvl = sqrtf(sq / (float)n);
        if (res->sig_lvl < IQ_SIGNAL_MIN)
        {
            res->type = MOD_NONE;    /* 无信号 */
            return;
        }
    }

    /* ---- 2. 逐窗 Fs/4 正交解调, 同时得包络与相邻窗相位差 ----
     * 每窗(IQ_LP_WIN 点)做 Fs/4 单bin DFT 得复数(I,Q):
     *   env[m] = |I+jQ|                     -> AM 用
     *   frq[m] = arg((I+jQ)*conj(prev))     -> FM 用(瞬时频率∝相位差)
     * 相位基准锁定绝对样点相位(i 为 8 的倍数, i&3==0), 全程相干,
     * 相邻窗相位差仅由载波偏离 Fs/4 及 FM 频偏引起。 */
    for (i = 0; i + IQ_LP_WIN <= n; i += IQ_ENV_DECIM)
    {
        s32 I = 0, Q = 0, x;
        float fI, fQ;
        for (k = 0; k < IQ_LP_WIN; k++)
        {
            x = (s32)raw_to_code(raw[i + k]) - mean;
            switch ((i + k) & 3)
            {
                case 0: I += x;  break;   /* cos:+1  -sin: 0 */
                case 1: Q -= x;  break;   /* cos: 0  -sin:-1 */
                case 2: I -= x;  break;   /* cos:-1  -sin: 0 */
                case 3: Q += x;  break;   /* cos: 0  -sin:+1 */
            }
        }
        fI = (float)I;  fQ = (float)Q;

        if (num < SEQ_MAX)
        {
            env_buf[num] = sqrtf(fI * fI + fQ * fQ);
            if (num > 0)
            {
                /* 相位差 = arg((I+jQ) * conj(prevI+jprevQ)) */
                float dot   = prevI * fI + prevQ * fQ;
                float cross = prevI * fQ - prevQ * fI;
                frq_buf[num - 1] = atan2f(cross, dot);   /* rad/sample */
            }
            num++;
        }
        prevI = fI;  prevQ = fQ;
    }
    res->env_num = num;

    if (num < 32)            /* 数据不足 -> 无信号 */
    {
        res->type = MOD_NONE;
        return;
    }

    fenv = IQ_FS_HZ / (float)IQ_ENV_DECIM;   /* 序列采样率 = 200kHz */

    /* ---- 2a. 载波集中度二次判据(空载检测, 抗噪声穿透 RMS 门限) ----
     * 原理: 真实 2MHz 载波欠采样精确折叠到 Fs/4, 被 8点相干DFT 集中,
     *       包络均值 env_mean ≈ (N/2)*A = 4A (N=8, A为载波峰值);
     *       原始 RMS ≈ A/√2 = 0.707A。
     *   => 载波: env_mean/(N/2)/RMS ≈ 4A/4/0.707A = 1.41;
     *      噪声无法在 Fs/4 集中, 该比值 ≈ 0.6。
     * 取门限 1.0, 干净拦掉冲过 RMS 门限的空载噪声, 对真实信号无影响。 */
    {
        float env_sum = 0.0f;
        float conc;
        for (i = 0; i < (s32)num; i++) env_sum += env_buf[i];
        conc = (res->sig_lvl > 1e-6f)
             ? ((env_sum / (float)num) / (IQ_LP_WIN * 0.5f) / res->sig_lvl)
             : 0.0f;
        if (conc < IQ_CARRIER_CONC_MIN)
        {
            res->type = MOD_NONE;
            return;
        }
    }

    /* ---- 2b. 2PSK 检测(必须在 AM/FM 支路销毁 frq_buf 之前!) ----
     * 放在键控(ASK/FSK)之前: PSK 判据(相位尖峰)比 ASK 判据(包络双电平)更特异,
     * 2PSK 相位翻转会在包络上产生瞬间凹坑, 可能被 ASK 判据误抓;
     * 先检出 PSK 相位尖峰, 后续 ASK 加上 !is_psk 反向守卫即可杜绝此类误判。
     *
     * 判据: frq_buf 出现足够多的 ±π 相位尖峰(码元跳变), 用尖峰间隔估 Rc。
     * FM 相位是平滑正弦(无尖峰)、CW 无跳变、AM/2ASK frq 平坦, 均不会误入。 */
    env_cv = envelope_cv(env_buf, (s32)num);
    if (!is_fsk && env_cv < PSK_ENV_CV_MAX)
    {
        psk_spikes = psk_detect(frq_buf, (s32)num - 1, fenv, &psk_rc);
        if (psk_spikes >= PSK_SPIKE_CNT_MIN && psk_rc > 0.0f)
            is_psk = 1;
    }

    /* ---- 2c. 键控检测(必须在 AM/FM 支路之前!) ----
     * AM/FM 支路会 remove_dc+apply_hamming 就地销毁 env_buf/frq_buf,
     * 而键控检测需要未经破坏的原始序列, 故在此先做。
     *
     * 【核心方法: 包络门控】区分 2ASK/2FSK 的本质:
     *   2ASK 只有一个载频(幅度在变) -> 有载波时瞬时频率是"单电平";
     *   2FSK 有两个载频(幅度不变)   -> 瞬时频率是"双电平"。
     * 但 2ASK 熄灭段 frq 是纯噪声, 会污染判断。故先用包络门控:
     * 只保留 env>=hi*ENV_GATE_RATIO(有载波)的 frq 样本到 frq_gate[],
     * 在这个"干净"序列上判单/双电平, 从根本分开 ASK/FSK。 */
    analyze_bilevel(env_buf, (s32)num, &env_bl);

    /* 构建门控频率序列: 只收有载波段的 frq */
    {
        s32 fnum = (s32)num - 1;
        float gate_th = env_bl.hi * ENV_GATE_RATIO;
        s32 ng = 0;
        for (i = 0; i < fnum; i++)
        {
            /* env_buf[i] 与 frq_buf[i] 同相位对齐(frq 是 i 到 i+1 的相位差) */
            if (env_buf[i] >= gate_th) frq_gate[ng++] = frq_buf[i];
        }

        /* 有效样本足够才做键控判据。门控双电平结果存入 frq_bl,
         * 供后面判决区算移频键控系数 h(两载频差)。 */
        if (ng >= (s32)(num * GATE_VALID_RATIO) && ng >= 16)
        {
            analyze_bilevel(frq_gate, ng, &frq_bl);

            /* 2FSK 判据: 门控后频率是干净双电平方波(分离度高 + 中间带占比低
             * + 两电平平衡)。
             * 2ASK 门控后频率是单电平(有载波段只有一个频率), 分离度低 -> 不满足。
             * 大mf 的 FM 频率是正弦(mid_ratio 高) -> 也不满足。
             * 2PSK 门控后频率是"平坦+稀疏±π尖峰"(bal≈0, 极不平衡) -> 被 bal 判据挡出。 */
            if (frq_bl.sep >= KEY_SEP_THRESHOLD &&
                frq_bl.mid_ratio < KEY_MIDRATIO_MAX &&
                frq_bl.bal >= FSK_BAL_MIN)
            {
                is_fsk = 1;
                frq_rc = estimate_rc(frq_gate, ng, frq_bl.thr, fenv);
            }
        }
    }

    /* 2ASK 判据: 非 2FSK 且非 2PSK 前提下, 包络是方波 且 低电平≈0(熄灭态)。
     * mid_ratio 把 大ma 的 AM(包络正弦, 中间点多)排除在外。
     * !is_psk 反向守卫: 2PSK 相位翻转产生的包络凹坑也可能被误判为 ASK,
     * 已由前置 PSK 检测排除。 */
    if (!is_fsk && !is_psk &&
        env_bl.sep >= KEY_SEP_THRESHOLD &&
        env_bl.mid_ratio < KEY_MIDRATIO_MAX &&
        env_bl.hi > 1e-6f &&
        (env_bl.lo / env_bl.hi) < ASK_LOWHIGH_RATIO)
    {
        is_ask = 1;
        env_rc = estimate_rc(env_buf, (s32)num, env_bl.thr, fenv);
    }

    /* ---- DAC 数据保存(在 AM/FM 支路销毁 env/frq 之前!) ----
     * env_buf/frq_buf 即将被 remove_dc + window 就地修改,
     * 在此保存 DAC 输出就绪的副本:
     *   - dac_env_save: env 缩放至 12-bit (AM/2ASK 用)
     *   - dac_frq_save: frq 原始浮点副本 (FM/2FSK/2PSK 用) */
    {
        s32 di;
        s32 fnum_dac = (s32)num - 1;

        /* 保存 env: 线性缩放(AM) 或 二进制(2ASK) */
        {
            float env_max = 0.0f;
            for (di = 0; di < (s32)num; di++) {
                if (env_buf[di] > env_max) env_max = env_buf[di];
            }
            if (env_max < 1.0f) env_max = 1.0f;

            if (is_ask) {
                /* 2ASK: 二进制序列, 门限 = K-means 两电平中点 */
                float thr = env_bl.thr;
                for (di = 0; di < (s32)num; di++) {
                    dac_env_save[di] = (env_buf[di] >= thr) ? 4095 : 0;
                }
            } else {
                /* AM/CW: 线性缩放到 0~4095 */
                for (di = 0; di < (s32)num; di++) {
                    float v = env_buf[di] * 4095.0f / env_max;
                    if (v > 4095.0f) v = 4095.0f;
                    if (v < 0.0f)    v = 0.0f;
                    dac_env_save[di] = (u16)v;
                }
            }
        }

        /* 保存 frq: 原始浮点副本 */
        for (di = 0; di < fnum_dac; di++) {
            dac_frq_save[di] = frq_buf[di];
        }
        dac_frq_save_len = (u16)fnum_dac;
    }

    /* ---- 3. AM 支路: 包络交流的谱线 -> ma ----
     * 流程: 去直流 -> 加 Hamming 窗(抑制谱线泄漏) -> Goertzel。
     * 加窗后主瓣幅度被压低, 除以相干增益 cg 还原, 消除扇贝损失导致的 ma 偏小。 */
    {
        float cg = gen_hamming((s32)num);
        float pw_tot;
        env_dc = remove_dc(env_buf, num);
        pw_tot = total_power(env_buf, (s32)num);       /* 加窗前算总交流功率 */
        apply_hamming(env_buf, (s32)num);
        am_mag = scan_cand(env_buf, num, fenv, &am_f);
        ma = (env_dc > 1e-6f && cg > 1e-6f)
             ? (2.0f * am_mag / ((float)num * env_dc * cg)) : 0.0f;
        ma_raw = ma;   /* 先留未补偿值: 补偿只为 AM 幅度读数服务, 不能参与"包络平坦"判断 */
        ma += 0.15f;   /* 经验补偿: IQ_LP_WIN=8 包络估计的系统性偏低 */
        if (ma > 1.5f) ma = 1.5f;
        /* 谱纯度 = 单频功率 / 总交流功率。单频功率 ~ (am_mag/cg 还原)的能量,
         * 单bin正弦: 时域能量 = 2*|X_norm|^2 / ... 这里用比值形式, 常数被吸收:
         * 正弦时 (am_mag/cg)^2*2/num^2 * num ... 简化为经验比值, 门限区分纯度足够。 */
        {
            float amp = (cg > 1e-6f) ? (am_mag / cg) : 0.0f;   /* 还原窗增益后的谱线 */
            float pw_bin = 2.0f * amp * amp / (float)num;       /* 该单频的时域功率 */
            am_purity = (pw_tot > 1e-6f) ? (pw_bin / pw_tot) : 0.0f;
        }
    }

    /* ---- 4. FM 支路: 瞬时频率交流的谱线 -> df_max, mf ----
     * frq_buf 单位 rad/sample, 同样 去直流 -> 加 Hamming 窗 -> Goertzel。
     * 谱线幅度 |X| 对应相位摆幅 amp_rad = 2|X|/(N*cg), 除 cg 还原窗增益;
     * 换算频偏 df_max = amp_rad * fenv/(2*pi)。 */
    {
        s32 fnum = (s32)num - 1;
        float cg = gen_hamming(fnum);
        float pw_tot;
        remove_dc(frq_buf, fnum);
        pw_tot = total_power(frq_buf, fnum);           /* 加窗前算总交流功率 */
        apply_hamming(frq_buf, fnum);
        fm_mag = scan_cand(frq_buf, fnum, fenv, &fm_f);
        {
            float amp_rad = (cg > 1e-6f)
                          ? (2.0f * fm_mag / ((float)fnum * cg)) : 0.0f;
            df_max = amp_rad * fenv / (2.0f * M_PI);        /* 频偏 Hz */
        }
        mf = (fm_f > 1.0f) ? (df_max / fm_f) : 0.0f;
        /* 谱纯度: 单频功率占总交流功率之比, 拦掉空载噪声(纯度低)误判 FM */
        {
            float amp = (cg > 1e-6f) ? (fm_mag / cg) : 0.0f;
            float pw_bin = 2.0f * amp * amp / (float)fnum;
            fm_purity = (pw_tot > 1e-6f) ? (pw_bin / pw_tot) : 0.0f;
        }

        /* 判决诊断: 无条件记录, 使被判成 CW 时也能读到这几个实测值 */
        res->dbg_mf     = mf;
        res->dbg_df     = df_max;
        res->dbg_fm_pur = fm_purity;
        res->dbg_ma_raw = ma_raw;
    }

    /* ---- 5. 分层判决 ----
     * 优先级: 2FSK > 2PSK > AM(高纯度) > 2ASK > FM > AM > CW。
     * 2PSK 放在 2ASK 之前: PSK 的相位尖峰判据比 ASK 的包络双电平更特异,
     * 2PSK 相位翻转在包络上产生的凹坑可能骗过 ASK 判据, PSK 先判可杜绝此类误判。
     * AM(高纯度) 放在 2ASK 之前: 大 ma 的 AM 包络可能被 ASK 判据误抓,
     * 若包络谱纯度高(单频正弦), 优先判 AM, 防止误判为 2ASK。
     * 键控用"双电平方波"特征, 与 AM/FM 的"正弦起伏"正交, 互不干扰,
     * 原有 AM/FM/CW 逻辑原样作为回退分支保留。
     *
     * 2ASK/2FSK 还要求 估出的 Rc 有效(>0), 否则说明边沿混乱, 不认键控,
     * 回退到 AM/FM/CW —— 这样保证原有信号判断绝不被误伤。 */
    if (is_fsk && frq_rc > 0.0f)
    {
        res->type = MOD_2FSK;
        res->rc   = frq_rc;
        /* 移频键控系数 h = |fc1-fc0| / Rc。
         * 两载频差 = 瞬时频率两电平之差(rad/sample -> Hz)。 */
        {
            float dfreq = (frq_bl.hi - frq_bl.lo) * fenv / (2.0f * M_PI);
            if (dfreq < 0) dfreq = -dfreq;
            res->fsk_h = (frq_rc > 1.0f) ? (dfreq / frq_rc) : 0.0f;
        }
    }
    else if (is_psk)
    {
        /* 2PSK: 恒包络 + 相位 ±π 尖峰。放在 2ASK 之前:
         * PSK 相位尖峰判据比 ASK 包络双电平更特异,
         * 2PSK 相位翻转凹坑可能骗过 ASK 判据, PSK 先判可杜绝此类误判。 */
        res->type = MOD_2PSK;
        res->rc   = psk_rc;
    }
    else if (ma >= IQ_MA_THRESHOLD && ma <= 1.2f && am_purity >= AM_GUARD_PURITY_MIN)
    {
        /* AM 反向守卫(放在 2ASK 之前): 大 ma 的 AM 包络接近 0 的底部
         * 可能被 2ASK 判据误抓为"熄灭态"。若包络谱纯度高(单频正弦),
         * 且 ma≤1.2(真 AM 不可能超过1), 优先判 AM。
         * 随机 ASK 包络是宽带谱(purity<0.3); 交替码 ASK 方波
         * 基频纯度≈0.81<0.85, 均不会误入此分支。 */
        res->type = MOD_AM;
        res->freq = am_f;
        res->ma   = ma;
    }
    else if (is_ask && env_rc > 0.0f)
    {
        res->type = MOD_2ASK;
        res->rc   = env_rc;
    }
    /* 恒包络守卫用 ma_raw(未加 0.15 补偿)。若用补偿后的 ma, 由于补偿量
     * 恰等于 IQ_MA_THRESHOLD(0.15), FM 的恒包络(ma_raw≈0)加完必然 >=0.15,
     * 该条件恒为假 -> FM 永远进不来, 最终掉到 else 被判成 CW。 */
    /* FM 判据(依实测数据标定):
     *   mf         >= 0.30   实测 FM=1.00/1.99, CW=0.02, 区分干净
     *   ma_raw     <  0.15   恒包络守卫, 实测 FM=0.01/0.02
     *   fm_purity  >= 0.08   FM 专用纯度门限, 实测 FM=0.12/0.23, CW=0.00
     *
     * 已撤销"绝对频偏 df_max >= 1.2kHz"这条并列判据: 实测 CW 的 df_max
     * 也高达 1995Hz(平坦噪声里 scan_cand 仍会挑出最大谱线, 反推出假频偏),
     * 该判据对 CW 会误触发, 之前只是被过严的纯度门限挡住而未暴露。
     * 现在纯度门限放宽, 必须移除它, 否则 CW 会被判成 FM。
     * mf 用的是同一个 df_max, 但除以 F 后 CW 只有 0.02 —— 因为 CW 的
     * 假谱线落在候选高端且分布随机, 相对量纲下自然被压低, 故 mf 可靠。 */
    else if (mf >= IQ_MF_THRESHOLD &&
             ma_raw < IQ_MA_THRESHOLD && fm_purity >= IQ_FM_PURITY_MIN)
    {
        res->type   = MOD_FM;
        res->freq   = fm_f;
        res->df_max = df_max;
        res->mf     = mf;
    }
    else if (ma >= IQ_MA_THRESHOLD && am_purity >= IQ_PURITY_MIN)
    {
        res->type = MOD_AM;
        res->freq = am_f;
        res->ma   = ma;
    }
    else
    {
        res->type = MOD_CW;      /* 幅度、频率都平坦 */
    }

    /* ---- 6. 填充 DAC 输出缓冲区 ----
     * 根据最终判决类型, 从已保存的数据中选取对应波形。
     * AM/FM: 线性波形; 2ASK/2FSK/2PSK: 二进制序列。
     * CW/无信号: iq_dac_len=0, 不输出。 */
    {
        s32 di;
        iq_dac_len = 0;

        if (res->type == MOD_AM)
        {
            /* AM: 线性包络 */
            for (di = 0; di < (s32)num; di++) iq_dac_buf[di] = dac_env_save[di];
            iq_dac_len = (u16)num;
        }
        else if (res->type == MOD_FM)
        {
            /* FM: 瞬时频率, 居中缩放至 0~4095(中心 2048) */
            float fmax = 0.0f;
            for (di = 0; di < (s32)dac_frq_save_len; di++) {
                float a = dac_frq_save[di];
                if (a < 0) a = -a;
                if (a > fmax) fmax = a;
            }
            if (fmax < 1e-6f) fmax = 1.0f;
            for (di = 0; di < (s32)dac_frq_save_len; di++) {
                float v = dac_frq_save[di] / fmax * 2047.0f + 2048.0f;
                if (v > 4095.0f) v = 4095.0f;
                if (v < 0.0f)    v = 0.0f;
                iq_dac_buf[di] = (u16)v;
            }
            iq_dac_len = dac_frq_save_len;
        }
        else if (res->type == MOD_2ASK)
        {
            /* 2ASK: 二进制包络(已在保存时二值化) */
            for (di = 0; di < (s32)num; di++) iq_dac_buf[di] = dac_env_save[di];
            iq_dac_len = (u16)num;
        }
        else if (res->type == MOD_2FSK)
        {
            /* 2FSK: frq 二值化(用门控双电平中点做阈值) */
            float frq_thr = frq_bl.thr;
            for (di = 0; di < (s32)dac_frq_save_len; di++) {
                iq_dac_buf[di] = (dac_frq_save[di] >= frq_thr) ? 4095 : 0;
            }
            iq_dac_len = dac_frq_save_len;
        }
        else if (res->type == MOD_2PSK)
        {
            /* 2PSK: 相位尖峰触发翻转, 重建二进制 NRZ 序列 */
            float bias = 0.0f;
            s32 state = 0;
            for (di = 0; di < (s32)dac_frq_save_len; di++) bias += dac_frq_save[di];
            bias /= dac_frq_save_len;
            {
                s32 armed = 1;
                for (di = 0; di < (s32)dac_frq_save_len; di++) {
                    float dev = dac_frq_save[di] - bias;
                    if (dev < 0) dev = -dev;
                    if (armed && dev > PSK_SPIKE_MIN) {
                        state = !state;
                        armed = 0;
                    } else if (!armed && dev < PSK_SPIKE_MIN * 0.5f) {
                        armed = 1;
                    }
                    iq_dac_buf[di] = state ? 4095 : 0;
                }
            }
            iq_dac_len = dac_frq_save_len;
        }
        /* MOD_CW / MOD_NONE: iq_dac_len 保持 0, 不输出 */
    }
}
