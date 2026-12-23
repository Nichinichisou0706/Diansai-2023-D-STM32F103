/*
 * 信号调制识别与参数估计 - 第一阶段: AM / CW 识别 + 调幅系数 ma
 * (STM32F103RCT6 + 1.44 TFT + AD9220)
 *
 * 原理: AD9220 欠采样 2MHz 已调波(Fs=1.6MHz, 载波折叠到 Fs/4=400kHz),
 *       数字正交解调(I/Q)求包络, Goertzel 在候选频点测 F 与 ma。
 *
 * 操作: 上电后每 0.5s 自动识别一次(实时检测); 期间按启动键可立即触发下一轮。
 *
 * 接线:
 *   模块 +5V -> 板子 5V     模块 GND -> 板子 GND
 *   模块 CLK -> PB0(TIM3_CH3 输出 1.6MHz)
 *   模块 D0-D7  -> PC0-PC7    模块 D8-D11 -> PC10-PC13
 */
#include "sys.h"
#include "delay.h"
#include "lcd.h"
#include "stdio.h"
#include "led.h"
#include "ad9220.h"
#include "iqdemod.h"
#include "dacout.h"

#define KEY_START   PAin(0)     /* 启动键 WK_UP, 按下为高 */

/* 启动键初始化: PA0 下拉输入 */
static void Key_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    gpio.GPIO_Pin  = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_IPD;     /* 下拉输入, 空闲为低 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
}

/* 判断两轮识别结果在"屏幕显示"层面是否相同。
 * 仅比较会被显示出来的字段(type + 对应参数, 取整后), 这样:
 *   显示文本没变 -> 跳过重绘, 消除 0.5s 周期刷新的闪烁;
 *   显示文本变了 -> 重绘。 */
static int result_eq(const mod_result_t *a, const mod_result_t *b)
{
    if (a->type != b->type) return 0;
    switch (a->type)
    {
    case MOD_AM:
        if ((int)(a->freq + 0.5f) != (int)(b->freq + 0.5f)) return 0;
        if ((int)(a->ma * 100 + 0.5f) != (int)(b->ma * 100 + 0.5f)) return 0;
        break;
    case MOD_FM:
        if ((int)(a->freq + 0.5f) != (int)(b->freq + 0.5f)) return 0;
        if ((int)(a->mf * 100 + 0.5f) != (int)(b->mf * 100 + 0.5f)) return 0;
        break;
    case MOD_2ASK:
    case MOD_2PSK:
        if ((int)(a->rc + 0.5f) != (int)(b->rc + 0.5f)) return 0;
        break;
    case MOD_2FSK:
        if ((int)(a->rc + 0.5f) != (int)(b->rc + 0.5f)) return 0;
        if ((int)(a->fsk_h * 100 + 0.5f) != (int)(b->fsk_h * 100 + 0.5f)) return 0;
        break;
    default:    /* CW / NONE: 仅看 type, 已相等 */
        break;
    }
    return 1;
}

/* AM 调幅深度纠正表: 平滑 raw(EMA 后的 res.ma, 含 +0.15 补偿) -> 真实 ma。
 * 实测标定(1k 调制音, 5k 差 ±0.02 可忽略):
 *  平滑raw 0.35 0.42 0.52 0.58 0.70 0.78 0.92 1.14
 *  真实    0.30 0.40 0.50 0.60 0.70 0.80 0.90 1.00
 * 加 (0.15,0) 锚点; 分段线性插值; 两端钳位。 */
static const float ma_cal_x[] = {0.15f, 0.35f, 0.42f, 0.52f, 0.58f, 0.70f, 0.78f, 0.92f, 1.14f};
static const float ma_cal_y[] = {0.00f, 0.30f, 0.40f, 0.50f, 0.60f, 0.70f, 0.80f, 0.90f, 1.00f};

static float correct_ma(float x)
{
    u16 i;
    u16 n = sizeof(ma_cal_x) / sizeof(ma_cal_x[0]);
    if (x <= ma_cal_x[0])          return 0.0f;             /* 低于标定范围 -> 0 */
    if (x >= ma_cal_x[n - 1])      return ma_cal_y[n - 1]; /* 高于 -> 钳位 1.0   */
    for (i = 0; i < n - 1; i++)
    {
        if (x < ma_cal_x[i + 1])
        {
            float dx = ma_cal_x[i + 1] - ma_cal_x[i];
            if (dx < 1e-6f) return ma_cal_y[i];
            return ma_cal_y[i] + (ma_cal_y[i + 1] - ma_cal_y[i]) * (x - ma_cal_x[i]) / dx;
        }
    }
    return ma_cal_y[n - 1];
}

int main(void)
{
    mod_result_t res;
    mod_result_t prev;          /* 上一轮结果, 用于"结果变化才重绘", 避免无谓刷新 */
    char buf[32];
    int ma_i, ma_d;             /* ma 整数、小数部分(避免浮点打印) */
    int f_hz;

    /* prev 用一个不可能的 type 标记"未初始化", 强制首轮必刷一次 */
    prev.type = (mod_type_t)0xFF;
    prev.freq = 0.0f; prev.ma = 0.0f; prev.mf = 0.0f;
    prev.rc = 0.0f; prev.fsk_h = 0.0f; prev.df_max = 0.0f;

    /* AM 平滑显示值(标定+EMA 后)。-1 = 未初始化, 下次 AM 出现时强制用新值起算。
     * 跨轮保持(静态), 非AM轮复位。 */
    static float ma_smooth      = -1.0f;   /* EMA 平滑后的 raw */
    static float ma_disp_prev   = -1.0f;   /* 上一轮纠正后的显示值, 用于突变检测 */

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    delay_init();
    LED_GPIO_Init();
    LCD_Init();
    Key_Init();
    AD9220_Init();              /* 先配 GPIO(数据线为输入) */
    AD9220_SampleEngineInit();  /* 再把 PB0 复用为 TIM3 PWM + DMA */
    DACOUT_Init();              /* PA4 DAC_OUT1, 解调波形输出 */

    LCD_BLK = 0;
    LCD_Clear(WHITE);
    LCD_DrawFont_GBK16(8, 0, BLUE, WHITE, "Mod Detect");
    LCD_DrawFont_GBK16(4, 45, BLACK, WHITE, "Monitoring...");
    LED = 0;

    while (1)
    {
        LED = 1;                /* LED 亮: 一轮检测进行中 */

        /* 采集一块数据并做正交解调分析 */
        AD9220_CaptureBlock(ad9220_buf, AD9220_SAMPLE_LEN);
        IQ_Analyze(ad9220_buf, AD9220_SAMPLE_LEN, &res);

        /* DAC 波形输出: 按识别结果重建理想波形(而非直出解调原始数据)。
         * 重建波形干净无解调噪声, 便于观察; 解调数据仍在 iq_dac_buf 里,
         * 需要看真实解调质量时改调 DACOUT_OutputWave(iq_dac_buf, iq_dac_len)。 */
        if (res.type == MOD_AM || res.type == MOD_FM)
            DACOUT_OutputSine((u32)(res.freq + 0.5f));
        else if (res.type == MOD_2ASK || res.type == MOD_2FSK || res.type == MOD_2PSK)
            DACOUT_OutputBinary((u32)(res.rc + 0.5f), res.type);
        else
            DACOUT_Stop();

        /* AM 调幅深度: raw(含+0.15补偿) -> EMA -> 查表纠正 -> 显示。
         * 顺序: 先 EMA 平滑 raw(线性无偏), 再 correct_ma 纠正。
         * 查表基于实测: 平滑 raw 与真实的对应关系, 标定点处精确命中。
         * 突变检测共两道: raw 层 >0.15 直接取新; display 层 >0.15 重置 EMA。 */
        if (res.type == MOD_AM)
        {
            /* ① raw 层 EMA */
            float sm_raw;
            {
                float d = res.ma - ma_smooth;
                if (d < 0.0f) d = -d;
                if (ma_smooth < 0.0f || d > 0.15f)
                    sm_raw = res.ma;
                else
                    sm_raw = 0.33f * res.ma + 0.67f * ma_smooth;
            }

            /* ② 纠正 */
            float display = correct_ma(sm_raw);

            /* ③ display 层突变检测 */
            if (ma_disp_prev >= 0.0f)
            {
                float dd = display - ma_disp_prev;
                if (dd < 0.0f) dd = -dd;
                if (dd > 0.15f)
                {
                    sm_raw  = res.ma;                    /* 重置 raw EMA */
                    display = correct_ma(sm_raw);
                }
            }

            ma_smooth    = sm_raw;
            ma_disp_prev = display;
            res.ma       = display;                      /* 最终纠正+平滑后的值 */
        }
        else
        {
            ma_smooth    = -1.0f;
            ma_disp_prev = -1.0f;                        /* 非AM: 复位 */
        }

        /* ---- 统一显示: 三行固定位置每次全刷, 行尾补空格覆盖旧内容 ----
         * 显示逻辑:
         *   无信号: 第1行 "No Signal", 2/3行清空;
         *   CW    : 第1行 "CW", 2/3行清空;
         *   AM    : 第1行 "AM", 第2行 F, 第3行 ma;
         *   FM    : 第1行 "FM", 第2行 F, 第3行 mf;
         *   2ASK  : 第1行 "2ASK", 第2行 Rc, 第3行清空;
         *   2FSK  : 第1行 "2FSK", 第2行 Rc, 第3行清空。
         * 每次都把三行全写一遍(无关项写全空格), 杜绝波形切换残留。
         * 结果与上一轮不同才重绘(消除周期刷新闪烁), 相同则跳过。 */

        if (!result_eq(&res, &prev))
        {
        /* 空清行字符串 */
        #define CLR_LINE ((u8 *)"              ")

        /* 第1行: 波形类型 */
        if      (res.type == MOD_NONE) sprintf(buf, "No Signal     ");
        else if (res.type == MOD_CW)   sprintf(buf, "Type: CW      ");
        else if (res.type == MOD_AM)   sprintf(buf, "Type: AM      ");
        else if (res.type == MOD_FM)   sprintf(buf, "Type: FM      ");
        else if (res.type == MOD_2ASK) sprintf(buf, "Type: 2ASK    ");
        else if (res.type == MOD_2FSK) sprintf(buf, "Type: 2FSK    ");
        else                           sprintf(buf, "Type: 2PSK    ");
        LCD_DrawFont_GBK16(4, 45, RED, WHITE, (u8 *)buf);

        if (res.type == MOD_CW || res.type == MOD_NONE)
        {
            /* CW / 无信号: 2、3行清空 */
            LCD_DrawFont_GBK16(4, 70, BLACK, WHITE, CLR_LINE);
            LCD_DrawFont_GBK16(4, 95, BLACK, WHITE, CLR_LINE);
        }
        else if (res.type == MOD_2ASK || res.type == MOD_2FSK ||
                 res.type == MOD_2PSK)
        {
            /* 键控: 第2行显示码元速率 Rc */
            int rc = (int)(res.rc + 0.5f);
            sprintf(buf, "Rc = %d bps  ", rc);
            LCD_DrawFont_GBK16(4, 70, BLUE, WHITE, (u8 *)buf);

            /* 2FSK 额外在第3行显示移频键控系数 h */
            if (res.type == MOD_2FSK)
            {
                int h100 = (int)(res.fsk_h * 100 + 0.5f);
                sprintf(buf, "h = %d.%02d     ", h100 / 100, h100 % 100);
                LCD_DrawFont_GBK16(4, 95, BLUE, WHITE, (u8 *)buf);
            }
            else
            {
                LCD_DrawFont_GBK16(4, 95, BLACK, WHITE, CLR_LINE);
            }
        }
        else
        {
            /* AM / FM: 第2行 F, 第3行 ma 或 mf */
            f_hz = (int)(res.freq + 0.5f);
            sprintf(buf, "F = %d Hz    ", f_hz);
            LCD_DrawFont_GBK16(4, 70, BLUE, WHITE, (u8 *)buf);

            if (res.type == MOD_AM)
            {
                int ma100 = (int)(res.ma * 100 + 0.5f);
                ma_i = ma100 / 100;
                ma_d = ma100 % 100;
                sprintf(buf, "ma = %d.%02d    ", ma_i, ma_d);
            }
            else /* MOD_FM */
            {
                int mf100 = (int)(res.mf * 100 + 0.5f);
                ma_i = mf100 / 100;
                ma_d = mf100 % 100;
                sprintf(buf, "mf = %d.%02d    ", ma_i, ma_d);
            }
            LCD_DrawFont_GBK16(4, 95, BLUE, WHITE, (u8 *)buf);
        }

        prev = res;      /* 记录本轮为"上一轮", 供下轮变化判断 */
        } /* end if (!result_eq) */

        LED = 0;
        /* 0.5s 节拍自动检测; 期间按启动键(WK_UP)可立即触发下一轮,
         * 不必等满 0.5s —— 换信号后按一下马上看结果。 */
        {
            u16 wait = 0;
            while (wait < 500)
            {
                if (KEY_START) {            /* 检测到按下, 消抖后提前结束等待 */
                    delay_ms(20);
                    while (KEY_START);      /* 等释放 */
                    delay_ms(20);
                    break;
                }
                delay_ms(10);
                wait += 10;
            }
        }
    }
}
