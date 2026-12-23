#ifndef __AD9220_H
#define __AD9220_H
#include "sys.h"

/* ============================================================
 * AD9220 12bit High-Speed ADC driver  (STM32F103RCT6 / LQFP64)
 * ------------------------------------------------------------
 * Pin mapping (RCT6 has NO PE/PF ports, cannot copy the manual):
 *   CLK  -> PB0   (STM32 output, sample clock to AD9220)
 *   D0   -> PC0
 *   D1   -> PC1
 *   D2   -> PC2
 *   D3   -> PC3
 *   D4   -> PC4
 *   D5   -> PC5
 *   D6   -> PC6
 *   D7   -> PC7
 *   D8   -> PC10   (PC8/PC9 are used by keys, skipped)
 *   D9   -> PC11
 *   D10  -> PC12
 *   D11  -> PC13
 *   OR   -> 不接 (over-range flag, unused)
 *
 * Data layout on GPIOC->IDR:
 *   D0..D7  = IDR bit0..bit7
 *   D8..D11 = IDR bit10..bit13
 *   => D = (IDR & 0x00FF) | ((IDR >> 2) & 0x0F00)
 *
 * Conversion: A(mV) = D/4095.0 * 10000 - 5000   (D = 0..4095)
 * ============================================================ */

/* CLK on PB0 */
#define AD9220_CLK   PBout(0)

/* ---- 高速块采集引擎 ----
 * PB0 = TIM3_CH3 输出 1.6MHz PWM 作 AD9220 采样时钟(72M/45)
 * TIM3 update 事件触发 DMA1_Channel3, 把 GPIOC->IDR 连续搬入缓冲
 * 采样率 Fs = 1.6MHz, 2MHz 载波欠采样折叠到 400kHz = Fs/4 */
#define AD9220_SAMPLE_LEN   8192          /* 采样点数, 约5.12ms */
extern u16 ad9220_buf[AD9220_SAMPLE_LEN]; /* 采样缓冲(u16) */

void  AD9220_Init(void);          /* init GPIO */
u16   AD9220_ReadData(void);      /* 单点软件读取, 保留备用 */
float AD9220_CodeToVolt(u16 d);   /* 12bit code -> mV */

void  AD9220_SampleEngineInit(void);            /* 配 TIM3 PWM + DMA(不启动) */
void  AD9220_CaptureBlock(u16 *buf, u16 n);     /* 采集 n 点, 阻塞到完成 */

#endif
