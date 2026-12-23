#include "ad9220.h"
#include "delay.h"

/* 采样缓冲: 存放原始 GPIOC->IDR 低16位, 数据位重组在解调层做 */
u16 ad9220_buf[AD9220_SAMPLE_LEN];

/**
 * @brief  AD9220 引脚初始化
 *         PB0 = CLK(推挽输出), PB1 = OR(上拉输入)
 *         PC0-7, PC10-13 = D0-D11(上拉输入)
 */
void AD9220_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);

    /* PB0 : CLK 采样时钟输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* PC0-7, PC10-13 : D0-D11 数据输入(上拉) */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 |
                                   GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7 |
                                   GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    AD9220_CLK = 0;     /* 时钟初始低电平 */
}

/**
 * @brief  读取一次 AD9220 转换结果
 * @note   AD9220 数据相对时钟有 3 个时钟周期的流水线延迟(pipeline delay)。
 *         这里连续打几拍时钟推进流水线,再读稳定的那一拍数据。
 * @retval 12bit 数字量 0~4095
 */
u16 AD9220_ReadData(void)
{
    uint32_t idr;
    u16 d;
    u8 i;

    /* 打几个时钟推进流水线,消除前几拍无效数据 */
    for (i = 0; i < 4; i++)
    {
        AD9220_CLK = 1;
        __NOP(); __NOP(); __NOP(); __NOP();   /* 保证时钟高电平有足够建立时间 */
        AD9220_CLK = 0;
        __NOP(); __NOP(); __NOP(); __NOP();
    }

    /* 上升沿后数据有效,在时钟高电平期间锁存读取 */
    AD9220_CLK = 1;
    __NOP(); __NOP(); __NOP(); __NOP();
    idr = GPIOC->IDR;                 /* 一次读入整个 GPIOC */
    AD9220_CLK = 0;

    /* 拼接: D0-7 在 bit0-7, D8-11 在 bit10-13 */
    d = (u16)(idr & 0x00FF) | (u16)((idr >> 2) & 0x0F00);
    return d;
}

/**
 * @brief  12bit 数字量转换为模拟电压
 * @param  d : 12bit 数字量 0~4095
 * @retval 电压值,单位 mV,范围 -5000 ~ +5000
 */
float AD9220_CodeToVolt(u16 d)
{
    return (float)d * 10000.0f / 4095.0f - 5000.0f;
}

/* ============================================================
 * 高速块采集引擎: TIM3_CH3(PB0) PWM 作 CLK, TIM3-UP 触发 DMA
 * ------------------------------------------------------------
 * 采样率 Fs = 72MHz / 45 = 1.6MHz
 *   - TIM3 ARR=44 (45分频), CCR3=22 占空比~50% 作 AD9220 时钟
 *   - 每个 update 事件产生一次 DMA 请求(DMA1_Channel3 = TIM3_UP)
 *   - DMA 外设地址 = &GPIOC->IDR, 存储地址 = ad9220_buf, 各16bit
 * ============================================================ */

/**
 * @brief  配置 TIM3 PWM + DMA(初始化但不启动采集)
 * @note   PB0 从普通推挽输出复用为 TIM3_CH3。TIM3_CH3 默认映射即 PB0,
 *         无需 AFIO 重映射。
 */
void AD9220_SampleEngineInit(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef       oc;
    DMA_InitTypeDef         dma;

    /* 时钟: GPIOB(CLK脚), TIM3, DMA1 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* PB0 复用推挽输出 = TIM3_CH3 */
    gpio.GPIO_Pin   = GPIO_Pin_0;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* TIM3 时基: 45分频 -> 1.6MHz update 频率 */
    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Period        = 45 - 1;    /* ARR = 44 */
    tim.TIM_Prescaler     = 0;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &tim);

    /* CH3 PWM2, CCR3 = 22: 关键时序修正!
     * PWM2 模式下 CNT<CCR 输出低, CNT>=CCR 输出高 -> 上升沿在 CNT=22。
     * 而 DMA 由 update 事件(CNT=0/回卷)触发, 距上一个上升沿约 22 个计数
     * (~305ns), AD9220 输出此时已完全稳定, 彻底避开数据翻转沿。
     * (原 PWM1 模式上升沿在 CNT=0, 与 DMA 读取同刻 -> 读到乱码, 已修正) */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM2;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 22;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC3Init(TIM3, &oc);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);

    /* DMA1_Channel3 = TIM3_UP: GPIOC->IDR -> ad9220_buf */
    DMA_DeInit(DMA1_Channel3);
    dma.DMA_PeripheralBaseAddr = (u32)&(GPIOC->IDR);
    dma.DMA_MemoryBaseAddr     = (u32)ad9220_buf;
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;   /* 外设->内存 */
    dma.DMA_BufferSize         = AD9220_SAMPLE_LEN;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Normal;         /* 单次, 采满即停 */
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel3, &dma);

    TIM_DMACmd(TIM3, TIM_DMA_Update, ENABLE);  /* update 事件触发 DMA */
    TIM_Cmd(TIM3, ENABLE);                     /* 启动 PWM(CLK 持续输出) */
}

/**
 * @brief  采集 n 个点, 阻塞直到 DMA 完成
 * @param  buf : 目标缓冲(通常传 ad9220_buf)
 * @param  n   : 采集点数(<= AD9220_SAMPLE_LEN)
 * @note   每次采集重设 DMA 计数并重启, TIM3(CLK) 保持连续运行不停。
 */
void AD9220_CaptureBlock(u16 *buf, u16 n)
{
    DMA_Cmd(DMA1_Channel3, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_TC3);
    DMA1_Channel3->CMAR = (u32)buf;    /* 目标地址 */
    DMA_SetCurrDataCounter(DMA1_Channel3, n);
    DMA_Cmd(DMA1_Channel3, ENABLE);

    /* 等待传输完成 */
    while (DMA_GetFlagStatus(DMA1_FLAG_TC3) == RESET);

    DMA_Cmd(DMA1_Channel3, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_TC3);
}
