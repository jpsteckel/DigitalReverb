#include "stm32h750xx.h"
#include <stdint.h>

#define ADC_BUF_PAIRS   128U   // 64 pairs per half-buffer (matches DAC_BUF_SAMPLES / 2)
#define ADC_DMA_WORDS   (ADC_BUF_PAIRS * 2U)

/* Interleaved: [0]=LowGain, [1]=HighGain, [2]=LowGain, [3]=HighGain ... */
__attribute__((section(".dma_buffer"), aligned(32)))
static uint16_t adc_dma_ring[ADC_DMA_WORDS];

void ADC_DualGain_Init(void)
{
    /* 1. Enable Clocks: GPIOA, ADC12, DMA1, D2SRAM1 */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN | RCC_AHB1ENR_DMA1EN;
    RCC->AHB2ENR |= RCC_AHB2ENR_D2SRAM1EN;

    /* 2. Configure PA6 (ADC1_INP3) and PA7 (ADC1_INP7) as Analog (MODER = 11b), No Pull */
    GPIOA->MODER |= (3U << GPIO_MODER_MODE6_Pos) | (3U << GPIO_MODER_MODE7_Pos);
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD6_Msk | GPIO_PUPDR_PUPD7_Msk);

    /* 3. Route DMAMUX1 Channel 1 -> Request 9 (adc1_dma on STM32H750) */
    DMAMUX1_Channel1->CCR = (9U << DMAMUX_CxCR_DMAREQ_ID_Pos);

    /* 4. Configure DMA1_Stream1: 16-bit Periph-to-Memory, Circular, HT + TC IRQs */
    DMA1_Stream1->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream1->CR & DMA_SxCR_EN) {}

    DMA1_Stream1->PAR  = (uint32_t)&ADC1->DR;
    DMA1_Stream1->M0AR = (uint32_t)adc_dma_ring;
    DMA1_Stream1->NDTR = ADC_DMA_WORDS;
    DMA1_Stream1->CR   = (0U << DMA_SxCR_DIR_Pos)   | // Peripheral-to-memory
                         DMA_SxCR_CIRC              | // Circular ping-pong
                         DMA_SxCR_MINC              | // Increment memory address
                         (1U << DMA_SxCR_PSIZE_Pos) | // 16-bit peripheral read
                         (1U << DMA_SxCR_MSIZE_Pos) | // 16-bit memory write
                         (2U << DMA_SxCR_PL_Pos)    | // High priority
                         DMA_SxCR_HTIE              | // Half-transfer IRQ
                         DMA_SxCR_TCIE;               // Transfer-complete IRQ

    NVIC_SetPriority(DMA1_Stream1_IRQn, 3U); // Slightly higher priority than DAC fill
    NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    DMA1_Stream1->CR |= DMA_SxCR_EN;

    /* 5. Wake up ADC1 and enable internal voltage regulator */
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    for (volatile uint32_t d = 0; d < 10000U; d++) { __NOP(); }

    /* Select synchronous AHB clock / 4 (adjust based on HCLK) in common register */
    ADC12_COMMON->CCR = (3U << ADC_CCR_CKMODE_Pos);

    /* 6. Run Single-Ended Offset & Linearity Calibration */
    ADC1->CR &= ~ADC_CR_ADCALDIF;
    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL) {}

    /* 7. Enable ADC1 */
    ADC1->ISR |= ADC_ISR_ADRDY;
    ADC1->CR  |= ADC_CR_ADEN;
    while ((ADC1->ISR & ADC_ISR_ADRDY) == 0U) {}

    /* 8. Configure 16-bit resolution, Circular DMA, TIM6_TRGO Rising Edge (EXTSEL = 13) */
    ADC1->CFGR = (3U << ADC_CFGR_DMNGT_Pos)  | // DMA Circular Mode (11b)
                 (1U << ADC_CFGR_EXTEN_Pos)  | // Hardware trigger rising edge
                 (13U << ADC_CFGR_EXTSEL_Pos); // TIM6_TRGO on STM32H750 (13)

    /* Enable analog input preselection switches (required on STM32H7) */
    ADC1->PCSEL |= (1U << 3U) | (1U << 7U);

    /* Set generous sampling time (64.5 cycles) for both CH3 and CH7 */
    ADC1->SMPR1 |= (5U << ADC_SMPR1_SMP3_Pos) | (5U << ADC_SMPR1_SMP7_Pos);

    /* 9. Regular Sequence: L = 1 (2 conversions), SQ1 = CH3 (Low), SQ2 = CH7 (High) */
    ADC1->SQR1 = (1U << ADC_SQR1_L_Pos)   |
                 (3U << ADC_SQR1_SQ1_Pos) |
                 (7U << ADC_SQR1_SQ2_Pos);

    /* 10. Start regular conversions (waits for TIM6_TRGO edges) */
    ADC1->CR |= ADC_CR_ADSTART;
}

static int32_t offset_low  = 32768; // Ideal 16-bit mid-scale
static int32_t offset_high = 32768;

void ADC_CalibrateOffsets(void)
{
    int64_t sum_l = 0, sum_h = 0;
    const uint32_t n = 256U;
    for (uint32_t i = 0U; i < n; i++) {
        /* Wait for a fresh pair or read after DMA has run for a few ms */
        sum_l += adc_dma_ring[(i % ADC_BUF_PAIRS) * 2U];
        sum_h += adc_dma_ring[(i % ADC_BUF_PAIRS) * 2U + 1U];
    }
    offset_low  = (int32_t)(sum_l / n);
    offset_high = (int32_t)(sum_h / n);
}

/* 16-bit signed half-scale is 32767.
 * Crossfade starts at ~75% of full scale (24576) and completes at ~90% (29491). */
#define HI_FADE_START   24576
#define HI_FADE_END     29491
#define HI_FADE_SPAN    (HI_FADE_END - HI_FADE_START) // 4915

static inline int32_t combine_dual_gain_s24(uint16_t raw_low, uint16_t raw_high)
{
    /* Center both channels around 0 (16-bit signed range ~[-32768, +32767]) */
    int32_t low_s  = (int32_t)raw_low  - offset_low;
    int32_t high_s = (int32_t)raw_high - offset_high;

    /* Scale both into a common 24-bit signed domain ([-8388608, +8388607]):
     *   low_s  * 256 (<< 8) -> maps 16-bit full scale to 24-bit full scale
     *   high_s * 16  (<< 4) -> divides 16x analog gain back down to match low_s */
    int32_t low_24  = low_s  << 8;
    int32_t high_24 = high_s << 4;

    /* Fast path 1: Quiet signal -> pure High-Gain path (+4 ENOB) */
    int32_t abs_hi = (high_s < 0) ? -high_s : high_s;
    if (abs_hi <= HI_FADE_START) {
        return high_24;
    }

    /* Fast path 2: Loud signal -> pure Low-Gain path (no clipping) */
    if (abs_hi >= HI_FADE_END) {
        return low_24;
    }

    /* Transition zone: linear integer crossfade (0..1024 weight) */
    int32_t alpha = ((abs_hi - HI_FADE_START) * 1024) / HI_FADE_SPAN;
    int32_t inv_alpha = 1024 - alpha;

    return (int32_t)(((int64_t)high_24 * inv_alpha + (int64_t)low_24 * alpha) >> 10);
}

/* Helper to process one half-buffer of ADC pairs */
static void process_adc_half_buffer(const uint16_t *src_pairs, uint32_t pair_count)
{
    int32_t out_block[ADC_BUF_PAIRS / 2U];

    for (uint32_t i = 0U; i < pair_count; i++)
    {
        /* 1. Combine Low-Gain and High-Gain into a single 24-bit signed int32_t */
        int32_t dry_s24 = combine_dual_gain_s24(src_pairs[i * 2U], src_pairs[i * 2U + 1U]);

        /* 2. Pass directly into your integer diffusion + FDN reverb chain */
        int32_t wet_s24 = Reverb_ProcessMonoSample_I32(dry_s24);

        out_block[i] = wet_s24;
    }

    /* 3. Push processed block to your DAC ring buffer (or write directly to DAC half-buffer) */
    DAC_PushSamples_I32(out_block, pair_count);
}

void DMA1_Stream1_IRQHandler(void)
{
    uint32_t lisr = DMA1->LISR;

    if (lisr & DMA_LISR_HTIF1) {
        DMA1->LIFCR = DMA_LIFCR_CHTIF1;
        process_adc_half_buffer(&adc_dma_ring[0], ADC_BUF_PAIRS / 2U);
    }

    if (lisr & DMA_LISR_TCIF1) {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1;
        process_adc_half_buffer(&adc_dma_ring[ADC_BUF_PAIRS], ADC_BUF_PAIRS / 2U);
    }
}