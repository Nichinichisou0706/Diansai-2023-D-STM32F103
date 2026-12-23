#ifndef __DACOUT_H
#define __DACOUT_H
#include "sys.h"

void DACOUT_Init(void);
void DACOUT_OutputSine(u32 freq_hz);
void DACOUT_OutputBinary(u32 sym_rate, u8 mod_type);
/* 播放外部 12-bit 波形缓冲(解调结果直出), buf 须为 static/全局 */
void DACOUT_OutputWave(const u16 *buf, u16 len);
void DACOUT_Stop(void);

#endif
