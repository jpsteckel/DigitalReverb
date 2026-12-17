#include "DAC.h"
#include "stm32h750xx.h"
#include <stdint.h>

static int32_t dac_out_ring[DAC_RING_SIZE];
static volatile uint32_t dac_ring_write = 0U;
static volatile uint32_t dac_ring_read = 0U;

/* DMA1 can access AXI SRAM (.bss in RAM_D1); D-Cache is disabled in this project */
__attribute__((aligned(32))) static uint32_t dac_dma_ring[DAC_BUF_PAIRS];

/* Fast Xorshift32 PRNG for TPDF dither */
static uint32_t dither_rng = 0x12345678U;
static inline float rand_uniform(void)
{
    dither_rng ^= dither_rng << 13;
    dither_rng ^= dither_rng >> 17;
    dither_rng ^= dither_rng << 5;
    return (float)(dither_rng >> 8) * (1.0f / 16777216.0f); // [0.0f, 1.0f)
}

/* Converts a single 24-bit signed int32_t [-8388608, 8388607] into a 12-bit DAC code [0, 4095] */
static inline uint16_t pack_mono_dac12_dithered(int32_t sample)
{
    /* TPDF dither in [-1.0, +1.0] LSB range */
    float dither = rand_uniform() - rand_uniform();
    float norm = (float)sample * (1.0f / 8388608.0f);

    int32_t code = (int32_t)(norm * 2047.0f + 2048.0f + dither + 0.5f);
    if (code < 0)
        code = 0;
    if (code > 4095)
        code = 4095;

    return (uint16_t)code;
}

/* Called by main loop after reverb processing */
uint32_t DAC_PushSamples(const int32_t *src, uint32_t count)
{
    uint32_t pushed = 0U;
    uint32_t w = dac_ring_write;
    uint32_t r = dac_ring_read;

    while (pushed < count && ((w - r) < DAC_RING_SIZE))
    {
        dac_out_ring[w & (DAC_RING_SIZE - 1U)] = src[pushed++];
        w++;
    }
    __DMB();
    dac_ring_write = w;
    return pushed;
}

/* Called by DMA1_Stream0_IRQHandler on HTIF and TCIF */
void DAC_FillBuffer(uint32_t *dst, uint32_t count)
{
    uint32_t r = dac_ring_read;
    uint32_t w = dac_ring_write;
    uint32_t available = w - r;
    uint32_t to_read = (available < count) ? available : count;

    for (uint32_t i = 0U; i < to_read; i++)
    {
        int32_t sample = dac_out_ring[r & (DAC_RING_SIZE - 1U)];
        r++;
        uint16_t code = pack_mono_dac12_dithered(sample);
        dst[i] = ((uint32_t)code << 16U) | (uint32_t)code;
    }
    __DMB();
    dac_ring_read = r;

    /* Pad any remaining slots with dithered mid-scale silence (0 -> ~2048) on underrun */
    for (uint32_t i = to_read; i < count; i++)
    {
        uint16_t code = pack_mono_dac12_dithered(0);
        dst[i] = ((uint32_t)code << 16U) | (uint32_t)code;
    }
}

void DMA1_Stream0_IRQHandler(void)
{
    uint32_t lisr = DMA1->LISR;

    if (lisr & DMA_LISR_HTIF0)
    {
        DMA1->LIFCR = DMA_LIFCR_CHTIF0;
        /* Fill first half: dac_dma_ring[0 .. (DAC_BUF_PAIRS/2 - 1)] */
        DAC_FillBuffer(&dac_dma_ring[0], DAC_BUF_PAIRS / 2U);
    }

    if (lisr & DMA_LISR_TCIF0)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF0;
        /* Fill second half: dac_dma_ring[(DAC_BUF_PAIRS/2) .. (DAC_BUF_PAIRS - 1)] */
        DAC_FillBuffer(&dac_dma_ring[DAC_BUF_PAIRS / 2U], DAC_BUF_PAIRS / 2U);
    }
}

void DAC_Audio_Init(uint32_t tim6_clk_hz, uint32_t sample_rate_hz)
{
    if (sample_rate_hz == 0U || tim6_clk_hz < sample_rate_hz)
    {
        return;
    }

    dac_ring_write = 0U;
    dac_ring_read = 0U;

    /* 1. Enable Clocks: GPIOA, DAC12, TIM6, DMA1 */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB1LENR |= RCC_APB1LENR_DAC12EN | RCC_APB1LENR_TIM6EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB4ENR;
    (void)RCC->APB1LENR;
    (void)RCC->AHB1ENR;

    /* 2. Configure PA4 (DAC1_OUT1) & PA5 (DAC1_OUT2) as Analog (MODER = 11b), No Pull */
    GPIOA->MODER |= (3U << GPIO_MODER_MODE4_Pos) | (3U << GPIO_MODER_MODE5_Pos);
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD4_Msk | GPIO_PUPDR_PUPD5_Msk);

    /* Pre-fill buffer with mid-scale silence (2048 = 1.65V) */
    for (uint32_t i = 0U; i < DAC_BUF_PAIRS; i++)
    {
        dac_dma_ring[i] = (2048U << 16U) | 2048U;
    }

    /* 3. Configure DMAMUX1 Channel 0 -> Request 67 (dac1_ch1_dma on STM32H750) */
    DMAMUX1_Channel0->CCR = (67U << DMAMUX_CxCR_DMAREQ_ID_Pos);

    /* 4. Configure DMA1_Stream0: Memory-to-Periph, 32-bit, Circular, HT + TC IRQs */
    DMA1_Stream0->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream0->CR & DMA_SxCR_EN)
    {
    }
    DMA1->LIFCR = DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 |
                  DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0;

    DMA1_Stream0->PAR = (uint32_t)&DAC1->DHR12RD;
    DMA1_Stream0->M0AR = (uint32_t)dac_dma_ring;
    DMA1_Stream0->NDTR = DAC_BUF_PAIRS;
    DMA1_Stream0->CR = (1U << DMA_SxCR_DIR_Pos) |   // Memory-to-peripheral
                       DMA_SxCR_CIRC |              // Circular ping-pong mode
                       DMA_SxCR_MINC |              // Increment memory pointer
                       (2U << DMA_SxCR_PSIZE_Pos) | // 32-bit peripheral write
                       (2U << DMA_SxCR_MSIZE_Pos) | // 32-bit memory read
                       (2U << DMA_SxCR_PL_Pos) |    // High priority
                       DMA_SxCR_HTIE |              // Half-transfer interrupt
                       DMA_SxCR_TCIE;               // Transfer-complete interrupt

    NVIC_SetPriority(DMA1_Stream0_IRQn, 4U);
    NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
    NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    DMA1_Stream0->CR |= DMA_SxCR_EN;

    /* 5. Configure DAC1: Normal Mode, Buffer Enabled (000b), Trigger = TIM6_TRGO (TSEL = 5) */
    DAC1->CR = 0U;
    DAC1->SR = DAC_SR_DMAUDR1 | DAC_SR_DMAUDR2;
    DAC1->MCR = 0x00000000U; // Both channels normal mode, output buffer enabled
    DAC1->CR = (5U << DAC_CR_TSEL1_Pos) | DAC_CR_TEN1 | DAC_CR_DMAEN1 |
               (5U << DAC_CR_TSEL2_Pos) | DAC_CR_TEN2;
    DAC1->DHR12RD = (2048U << 16U) | 2048U;

    /* Power on both DAC channels and wait t_WAKEUP (~10 us) */
    DAC1->CR |= DAC_CR_EN1 | DAC_CR_EN2;
    for (volatile uint32_t d = 0; d < 5000U; d++)
    {
        __NOP();
    }

    /* 6. Configure TIM6 to generate TRGO on Update Event at sample_rate_hz */
    uint32_t ticks = (tim6_clk_hz + (sample_rate_hz / 2U)) / sample_rate_hz;
    TIM6->CR1 = 0U;
    TIM6->CR2 = 0U;
    TIM6->PSC = 0U;
    TIM6->ARR = (ticks > 0U) ? (ticks - 1U) : 0U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR2 = (2U << TIM_CR2_MMS_Pos); // MMS = 010b: Update event -> TRGO
    TIM6->CR1 = TIM_CR1_CEN;
}