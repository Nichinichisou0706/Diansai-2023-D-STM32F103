#ifndef __IQDEMOD_H
#define __IQDEMOD_H
#include "sys.h"

/* ============================================================
 * 数字正交解调 (I/Q) - AM/CW 识别与调幅系数估计
 * ------------------------------------------------------------
 * 原理:
 *   AD9220 以 Fs=1.6MHz 欠采样 2MHz 已调波, 载波折叠到
 *   fIF = 2MHz mod 1.6MHz = 400kHz = Fs/4。
 *   落在 Fs/4 上, 数字本振退化为 {1,0,-1,0} / {0,-1,0,1},
 *   混频只需取符号, 无需乘法:
 *      I[n] = x[n]*cos(pi*n/2)   (n%4: +x,0,-x,0)
 *      Q[n] = -x[n]*sin(pi*n/2)  (n%4: 0,-x,0,+x)
 *   低通(滑动平均)后 A[n]=sqrt(I^2+Q^2) 即包络。
 *   ma = (Emax-Emin)/(Emax+Emin)。
 * ============================================================ */

/* 识别结果类型 */
typedef enum
{
    MOD_CW = 0,   /* 连续载波(未调制) */
    MOD_AM,       /* 调幅 */
    MOD_FM,       /* 调频 */
    MOD_2ASK,     /* 二进制幅度键控 */
    MOD_2FSK,     /* 二进制频移键控 */
    MOD_2PSK,     /* 二进制相移键控(预留, 本轮暂未实现) */
    MOD_NONE      /* 无信号(输入过低) */
} mod_type_t;

/* 分析结果 */
typedef struct
{
    mod_type_t type;    /* 波形类型 */
    float      ma;      /* 调幅系数(仅 AM 有效) */
    float      mf;      /* 调频系数 mf = df_max/F (仅 FM 有效) */
    float      df_max;  /* 最大频偏 Hz (仅 FM 有效) */
    float      freq;    /* 调制信号频率 F, Hz (AM/FM 有效) */
    float      rc;      /* 码元速率 Rc, bps (2ASK/2FSK/2PSK 有效) */
    float      fsk_h;   /* 2FSK 移频键控系数 h=|fc1-fc0|/Rc (仅 2FSK 有效) */
    float      sig_lvl; /* 输入信号强度(去直流后码值RMS), 调试/标定用 */
    u16        env_num; /* 包络点数(调试用) */
    /* ---- FM/CW 判决诊断: 无论最终判成什么, 这几项都填实测值 ----
     * 用于定位"小频偏 FM 被判成 CW"到底是哪个判据没过。 */
    float      dbg_mf;        /* 实测 mf (= df_max/F)        门限 IQ_MF_THRESHOLD */
    float      dbg_df;        /* 实测 df_max, Hz             (不再单独设门限)     */
    float      dbg_fm_pur;    /* 实测 frq 谱纯度             门限 IQ_FM_PURITY_MIN */
    float      dbg_ma_raw;    /* 实测未补偿 ma(恒包络守卫)   须 < IQ_MA_THRESHOLD */
} mod_result_t;

/* 候选码元速率(题目规定 Rc ∈ {6,8,10}kbps) */
#define RC_CAND_HZ_0    6000.0f
#define RC_CAND_HZ_1    8000.0f
#define RC_CAND_HZ_2    10000.0f

/* 采样率, 由 ad9220 采集引擎决定(72MHz/45) */
#define IQ_FS_HZ        1600000.0f

/* I/Q 相干积分窗长(点): 每窗做一次 Fs/4 单bin DFT 得复数 I/Q。
 * 窗越短 -> I/Q 带宽越宽 -> 能容纳越大的 FM 频偏(避免相位/包络失真);
 * 窗越长 -> 单点噪声越小。取 8(=2个Fs/4周期, 带宽约±88kHz),
 * 足以覆盖 FM 最大频偏(mf=5,F=5k => df_max=25kHz), AM 抗噪靠 Goertzel 全段平均。 */
#define IQ_LP_WIN       8

/* 窗步进(点), 非重叠: 8192/8 = 1024 个 I/Q 点。
 * 包络/瞬时频率采样率 Fenv = Fs/IQ_ENV_DECIM = 200kHz。 */
#define IQ_ENV_DECIM    8

/* AM/CW 判别门限: 包络调制度 ma 小于此值认为幅度无起伏 */
#define IQ_MA_THRESHOLD 0.15f

/* FM 判别门限: 调频系数 mf 大于此值认为有调频。
 * 题目 FM 的 mf=1~5, 而 CW/AM 的瞬时频率平坦(mf≈0)。
 * [已下调 0.5 -> 0.30] mf 由 Goertzel 谱线反推, IQ_LP_WIN=8 窗短导致
 * 谱线幅度系统性偏低(与 AM 需要 +0.15 补偿同源), 频偏越小偏低越明显,
 * 小频偏 FM 的 mf 会掉到 0.5 以下被判成 CW。CW 真实 mf≈0, 降到 0.30
 * 仍有充足余量。 */
#define IQ_MF_THRESHOLD 0.30f

/* FM 专用谱纯度门限: frq 序列的单频功率占总交流功率之比。
 * 通用门限 IQ_PURITY_MIN(0.30) 对 FM 太严 —— 实测:
 *   FM 频偏2k/音1k -> pur=0.23    FM 频偏1k/音1k -> pur=0.12
 *   CW             -> pur=0.00
 * 小频偏时相位摆幅小, frq_buf 中信号成分弱、噪声占比相对高, 纯度被压低,
 * 导致小频偏 FM 过不了 0.30 而掉进 CW 分支。
 * CW 的 0.00 与 FM 最低 0.12 之间有干净间隔, 门限取 0.08:
 * FM 侧留 50% 余量, 距 CW 侧也有充足距离。 */
#define IQ_FM_PURITY_MIN    0.08f

/* 无信号门限: 原始采样去直流后的码值 RMS 低于此值判为"无信号"。
 * [标定阶段] 暂设为 2.0(几乎不拦截), 以便屏幕底部 lvl 行能显示空载/有信号
 * 两种情况的实际 RMS。读到两个数值后, 把门限设到两者中间(留余量偏空载侧)。 */
/* [已下调] 从 60 降到 12: 60 是按 3V 大信号标定的, 对 100mV 小信号太高,
 * 尤其 2ASK 只有一半时间有载波、整体 RMS 更低, 会被误判空载。
 * 降到 12 让 100mV 也能通过, 噪声拦截主要交给"载波集中度"判据(幅度无关)。
 * 空载纯噪声 RMS 一般在 1~8, 门限 12 仍能拦住多数; 剩余靠集中度二次把关。 */
#define IQ_SIGNAL_MIN   12.0f

/* 载波集中度门限(空载检测二次判据, 抗噪声穿透 RMS 门限):
 *   conc = 包络均值 / (IQ_LP_WIN/2) / 原始RMS  (已归一化到幅度量纲)。
 * 真实连续载波折叠到 Fs/4 被相干DFT集中 -> conc≈1.41;
 * 2ASK 只有一半时间有载波, 整段包络均值偏低 -> conc≈0.9;
 * 宽带噪声无法集中 -> conc≈0.6。
 * [已下调至 0.8] 兼顾 2ASK(0.9), 又能拦住噪声(0.6)。 */
#define IQ_CARRIER_CONC_MIN  0.8f

/* 键控双电平分离度门限: 二值化后 (电平间隔)/(电平内抖动RMS) 大于此值,
 * 认为序列是"双电平方波"(键控), 而非连续起伏(AM/FM正弦)。
 * 键控双峰分离度高(>3), AM/FM 正弦是连续分布(<2), 取 3.0 可靠区分。 */
#define KEY_SEP_THRESHOLD   3.0f

/* 2ASK 判据: 包络双电平且低电平接近 0(无载波)。
 * 低/高电平比 小于此值认为存在"熄灭"态 -> 2ASK。 */
#define ASK_LOWHIGH_RATIO   0.5f

/* 包络门控比例: 只在 env >= hi*该比例(有载波)的样本上分析瞬时频率。
 * 用于区分 2ASK/2FSK: 2ASK 熄灭段 frq 是噪声, 门控排除后呈单电平;
 * 2FSK 全程有载波, 门控后仍双电平。取 0.35 —— 足够低以保留 2FSK
 * 因 sinc 响应而包络较弱的那个频率, 又能滤掉 2ASK 的真熄灭段(≈0)。 */
#define ENV_GATE_RATIO      0.35f

/* 门控后有效样本占比下限: 门控通过的点数需 >= 总数*该比例, 否则判据不可靠。 */
#define GATE_VALID_RATIO    0.25f

/* 2FSK 电平平衡度下限: 门控频率双电平中较少的一个需占 >= 此比例。
 * 2FSK 两载频各占约一半(bal≈0.5); 2PSK 频率是"平坦+稀疏尖峰"(bal≈0)。
 * 取 0.2 可把 2PSK 挡在 2FSK 判据之外, 使其落到后面的 2PSK 分支。 */
#define FSK_BAL_MIN         0.20f

/* 中间带占比门限: 双电平序列落在过渡区的点占比 小于此值才认为是"方波"(键控)。
 * 方波过渡快占比低(<0.15), AM/FM 正弦连续经过中间占比高(>0.3)。
 * 这是防止 大ma的AM / 大mf的FM 被误判成键控的关键判据。 */
#define KEY_MIDRATIO_MAX    0.20f

/* 谱纯度门限: 单频功率占总交流功率之比 大于此值才认为是"真正弦调制"。
 * 真 AM/FM 能量集中于单一频点(纯度接近1);
 * 空载噪声能量散布在所有频率(纯度很低, <0.1)。
 * 取 0.3 可拦掉噪声误判成 AM/FM, 而对真信号(纯度高)无影响。 */
#define IQ_PURITY_MIN       0.30f

/* AM 反向守卫纯度门限: 真 AM 包络是纯正弦, 谱纯度≈0.95~1.0;
 * ASK 交替码包络是方波, 基频纯度≈0.81(8/π²);
 * 取 0.85 卡在中间, 只放行正弦包络, 拦住方波包络。
 * 注意: 此门限高于通用 IQ_PURITY_MIN, 专用于 AM vs ASK 区分。 */
#define AM_GUARD_PURITY_MIN 0.85f

/* ---- 2PSK 检测门限 ----
 * 2PSK 独有指纹: 恒定包络 + 瞬时相位差(frq)平时平坦、码元跳变处出现 ±π 尖峰。
 *
 * 包络恒定守卫: 包络变异系数 CV=std/mean 小于此值认为"恒包络",
 * 排除 AM(CV~0.3以上)、2ASK(CV更大)。CW/FM/2FSK/2PSK 均恒包络(<0.15)。 */
#define PSK_ENV_CV_MAX      0.30f

/* 相位尖峰门限: |frq 去偏置后| 超过此值(rad/sample)判为一个相位跳变尖峰。
 * 2PSK 跳变 ±π; 而 FM 最大相位斜率(mf=5,F=5k => 2*pi*25k/200k≈0.79)远小于此。
 * 取 pi/2≈1.57, 只有真 2PSK 的 ±π 跳变能触发, FM/CW 不会。 */
#define PSK_SPIKE_MIN       1.57f

/* 2PSK 尖峰数量下限: 至少这么多个相位尖峰才认 2PSK(对应足够多的码元跳变),
 * 防止偶发噪声尖峰误判。随机码在数据窗内跳变次数远大于此。 */
#define PSK_SPIKE_CNT_MIN   6

/* ---- DAC 解调输出 ----
 * IQ_Analyze 在判决完成后填充此缓冲区, 供 DACOUT 模块输出。
 * iq_dac_len = 0 表示无输出(CW/无信号)。 */
#define IQ_DAC_BUF_MAX  1030
extern u16 iq_dac_buf[IQ_DAC_BUF_MAX];
extern u16 iq_dac_len;

/**
 * @brief  对一段采样数据做正交解调, 识别 AM/CW 并估计 ma、F
 * @param  raw : 原始采样(ad9220_buf, 每点为 GPIOC->IDR 低16位)
 * @param  n   : 采样点数
 * @param  res : 输出结果
 */
void IQ_Analyze(const u16 *raw, u16 n, mod_result_t *res);

#endif
