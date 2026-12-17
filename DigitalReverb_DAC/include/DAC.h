#ifndef DAC_HELPER_H
#define DAC_HELPER_H
#include "stm32h750xx.h"
#include <stdint.h>

#define DAC_BUF_PAIRS 128U // 64 pairs per half-buffer (~1.33 ms at 48 kHz)
#define DAC_RING_SIZE 512U // Must be a power of 2

/* Called by main loop after reverb processing (24-bit signed mono samples) */
uint32_t DAC_PushSamples(const int32_t *src, uint32_t count);

/* Called by DMA1_Stream0_IRQHandler on HTIF and TCIF */
void DAC_FillBuffer(uint32_t *dst, uint32_t count);

void DAC_Audio_Init(uint32_t tim6_clk_hz, uint32_t sample_rate_hz);

#endif