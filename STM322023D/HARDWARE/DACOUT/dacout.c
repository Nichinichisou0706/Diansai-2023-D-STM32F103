/**
 * dacout.c — PA4(DAC_OUT1) 波形发生器
 * =====================================
 * DAC通道1(PA4) + TIM7_TRGO触发(200kHz) + DMA2_Ch3循环模式。
 *
 * 幅度 248~3848 (避开 DAC 输出缓冲饱和区)
 */
#include "dacout.h"
#include "delay.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_dac.h"
#include "stm32f10x_tim.h"
#include "stm32f10x_dma.h"

#define SAMPLE_RATE  200000UL
#define BUF_MAX      2048       /* 支持到 ~98Hz 整周期 */

static u16 dac_buf[BUF_MAX];
static u16 dac_buf_len;

/* 256 点正弦表, 幅度 ±1800, 中心 2048 (范围 248~3848) */
static const u16 sine_lut[256] = {
    2048, 2092, 2136, 2180, 2224, 2268, 2312, 2355,
    2399, 2442, 2485, 2528, 2570, 2612, 2654, 2695,
    2736, 2777, 2817, 2857, 2896, 2935, 2973, 3010,
    3048, 3084, 3120, 3155, 3189, 3223, 3256, 3289,
    3320, 3351, 3381, 3410, 3439, 3467, 3493, 3519,
    3544, 3568, 3591, 3614, 3635, 3655, 3675, 3693,
    3710, 3727, 3742, 3757, 3770, 3782, 3794, 3804,
    3813, 3821, 3828, 3834, 3839, 3843, 3845, 3847,
    3848, 3847, 3845, 3843, 3839, 3834, 3828, 3821,
    3813, 3804, 3794, 3782, 3770, 3757, 3742, 3727,
    3710, 3693, 3675, 3655, 3635, 3614, 3591, 3568,
    3544, 3519, 3493, 3467, 3439, 3410, 3381, 3351,
    3320, 3289, 3256, 3223, 3189, 3155, 3120, 3084,
    3048, 3010, 2973, 2935, 2896, 2857, 2817, 2777,
    2736, 2695, 2654, 2612, 2570, 2528, 2485, 2442,
    2399, 2355, 2312, 2268, 2224, 2180, 2136, 2092,
    2048, 2003, 1959, 1915, 1871, 1827, 1783, 1740,
    1696, 1653, 1610, 1567, 1525, 1483, 1441, 1400,
    1359, 1318, 1278, 1238, 1199, 1160, 1122, 1085,
    1047, 1011,  975,  940,  906,  872,  839,  806,
     775,  744,  714,  685,  656,  628,  602,  576,
     551,  527,  504,  481,  460,  440,  420,  402,
     385,  368,  353,  338,  325,  313,  301,  291,
     282,  274,  267,  261,  256,  252,  250,  248,
     248,  248,  250,  252,  256,  261,  267,  274,
     282,  291,  301,  313,  325,  338,  353,  368,
     385,  402,  420,  440,  460,  481,  504,  527,
     551,  576,  602,  628,  656,  685,  714,  744,
     775,  806,  839,  872,  906,  940,  975, 1011,
    1047, 1085, 1122, 1160, 1199, 1238, 1278, 1318,
    1359, 1400, 1441, 1483, 1525, 1567, 1610, 1653,
    1696, 1740, 1783, 1827, 1871, 1915, 1959, 2003,
};

/* ==================== 内部函数 ==================== */

static u32 gcd(u32 a, u32 b)
{
    u32 t;
    while (b) { t = b; b = a % b; a = t; }
    return a;
}

/* DDS 填充正弦波, phase_acc 由调用方维护 */
static void FillSineDDS(u32 freq_hz, u16 *buf, u16 len, u32 *phase_acc)
{
    u32 step = (u32)(((unsigned long long)freq_hz << 32) / SAMPLE_RATE);
    u16 i;
    u32 ph = *phase_acc;
    for (i = 0; i < len; i++) {
        buf[i] = sine_lut[(ph >> 24) & 0xFF];
        ph += step;
    }
    *phase_acc = ph;
}

/* 安全停止: 停 TIM7 → 停 DMA (DMAEN 保持置位, 与参考例程一致) */
static void HW_Stop(void)
{
    TIM_Cmd(TIM7, DISABLE);
    DMA_Cmd(DMA2_Channel3, DISABLE);
    DMA_ClearFlag(DMA2_FLAG_TC3);
}

/* 启动: 关 DMA(等确认) → 写地址/长度 → 开 DMA → 开 TIM7
 * 时序完全对齐参考例程 dma_enable(): 关闭后必须轮询 CCR 确认,
 * 否则 CNDTR 写入可能被丢弃, DMA 不搬数据 -> DAC 输出恒定(直线)。 */
static void HW_Start(u16 *buf, u16 len)
{
    DMA2_Channel3->CCR &= ~(u32)1;              /* 关闭 DMA 通道 */
    while (DMA2_Channel3->CCR & 1);             /* 等待确认已关闭 */

    DMA2_Channel3->CMAR  = (u32)buf;
    DMA2_Channel3->CNDTR = len;
    DMA_ClearFlag(DMA2_FLAG_TC3);
    DMA2_Channel3->CCR |= (u32)1;               /* 开启 DMA 通道 */

    TIM_SetCounter(TIM7, 0);
    TIM_Cmd(TIM7, ENABLE);
}

/* ==================== 公开 API ==================== */

void DACOUT_Init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim;
    DMA_InitTypeDef         dma;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_DAC | RCC_APB1Periph_TIM7, ENABLE);
    /* 注意: F103 的 DAC DMA 请求硬连在 DMA2 上, DAC_CH1 -> DMA2_Channel3 */
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA2, ENABLE);
    delay_ms(5);                /* 等 DMA 时钟稳定(对齐参考例程, 缺此延时会配置丢失) */

    /* PA4 模拟输入 (DAC_OUT1) */
    gpio.GPIO_Pin  = GPIO_Pin_4;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    /* 直接写 CR 寄存器(照搬参考例程), 不用 DAC_Init:
     * 之前用库函数配出 CR=0x103D, 其中 TSEL1[2:0]=7 = 软件触发,
     * TIM7 的 TRGO 被忽略 -> DAC 永不被触发 -> 输出直线且不发 DMA 请求。
     * 这里按位构造, 期望 CR = 0x1015:
     *   bit0  EN1    = 1  使能通道1
     *   bit1  BOFF1  = 0  保留输出缓冲(驱动 1k 跟随器需要, 与参考例程相反)
     *   bit2  TEN1   = 1  触发使能
     *   bit3-5 TSEL1 = 2  TIM7_TRGO   (0b010 -> 仅 bit4 置位)
     *   bit6-7 WAVE1 = 0  不用波形发生器
     *   bit12 DMAEN1 = 1  DMA 使能 */
    DAC->CR = 0;
    DAC->CR |= (u32)2 << 3;     /* TSEL1 = 2, TIM7_TRGO 触发 */
    DAC->CR |= (u32)1 << 2;     /* TEN1  = 1, 触发使能        */
    DAC->CR |= (u32)1 << 12;    /* DMAEN1= 1, DMA 使能        */
    DAC->CR |= (u32)1 << 0;     /* EN1   = 1, 使能通道1(最后开) */
    DAC->DHR12R1 = 2048;        /* 初值居中 */

    /* DMA2_Ch3 → DAC DHR12R1, 循环模式 (DAC_CH1 的 DMA 请求在 DMA2_Ch3) */
    DMA_DeInit(DMA2_Channel3);
    dma.DMA_PeripheralBaseAddr = (u32)&DAC->DHR12R1;
    dma.DMA_MemoryBaseAddr     = (u32)dac_buf;
    dma.DMA_DIR                = DMA_DIR_PeripheralDST;
    dma.DMA_BufferSize         = 0;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA2_Channel3, &dma);

    /* TIM7: 72MHz / 360 = 200kHz, update 事件产生 TRGO 触发 DAC */
    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler = 0;
    tim.TIM_Period    = 360 - 1;
    TIM_TimeBaseInit(TIM7, &tim);
    TIM_SelectOutputTrigger(TIM7, TIM_TRGOSource_Update);
}

void DACOUT_OutputSine(u32 freq_hz)
{
    u32 exact, g;
    u32 phase = 0;

    if (freq_hz == 0) { DACOUT_Stop(); return; }

    g     = gcd(freq_hz, SAMPLE_RATE);
    exact = SAMPLE_RATE / g;

    /* 尽量取整周期长度, 上限 BUF_MAX */
    dac_buf_len = (exact <= BUF_MAX) ? (u16)exact : (u16)BUF_MAX;

    FillSineDDS(freq_hz, dac_buf, dac_buf_len, &phase);

    HW_Stop();
    HW_Start(dac_buf, dac_buf_len);
}

/* 播放外部已就绪的 12-bit 波形缓冲(解调结果直出)。
 * buf 必须是长期有效的内存(static/全局): DMA 循环模式会持续读取它,
 * 函数返回后硬件仍在后台从该地址取数, 不能是栈上临时数组。
 * 采样率固定 200kHz = IQ 分析的 fenv, 故原速播放即还原真实时间尺度。 */
void DACOUT_OutputWave(const u16 *buf, u16 len)
{
    if (buf == 0 || len == 0) { DACOUT_Stop(); return; }
    if (len > BUF_MAX) len = BUF_MAX;   /* DMA CNDTR 上限保护 */

    HW_Stop();
    HW_Start((u16 *)buf, len);          /* 直接指向源缓冲, 不复制 */
}

void DACOUT_OutputBinary(u32 sym_rate, u8 mod_type)
{
    u16 sps, syms;
    u16 i, pos_in_sym;
    u8  bit;

    if (sym_rate == 0) { DACOUT_Stop(); return; }

    sps = (u16)(SAMPLE_RATE / sym_rate);
    if (sps < 2)  sps = 2;

    /* 放入尽量多符号 (最少 2 个保证 01 完整) */
    syms = BUF_MAX / sps;
    if (syms < 2) syms = 2;
    if (syms > 4) syms = 4;         /* 4 个符号已经能展示码型   */
    dac_buf_len = sps * syms;
    if (dac_buf_len > BUF_MAX) dac_buf_len = BUF_MAX;

    for (i = 0, pos_in_sym = 0, bit = 0; i < dac_buf_len; i++)
    {
        if (pos_in_sym >= sps) { pos_in_sym = 0; bit = !bit; }
        pos_in_sym++;

        /* 2ASK/2FSK/2PSK 统一输出恢复出的基带码元方波。
         * 解调器的输出是基带码流, 不是已调载波 —— 原来 2FSK/2PSK 输出
         * 双频正弦/相位翻转正弦(即重建的已调信号), 语义上属于调制器输出,
         * 与 2ASK 那一支的基带方波也不一致, 故统一为方波。 */
        switch (mod_type) {
        case 3: /* MOD_2ASK */
        case 4: /* MOD_2FSK */
        case 5: /* MOD_2PSK */
            dac_buf[i] = bit ? 3800 : 296;
            break;
        default:
            dac_buf[i] = 2048;
            break;
        }
    }

    HW_Stop();
    HW_Start(dac_buf, dac_buf_len);
}

void DACOUT_Stop(void)
{
    HW_Stop();
    DAC_SetChannel1Data(DAC_Align_12b_R, 0);
}


