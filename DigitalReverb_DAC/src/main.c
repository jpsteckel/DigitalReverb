#include "UAC.h"
#include "DAC.h"
#include <stm32h750xx.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

#define ECHO_CHUNK_SAMPLES 128U
#define OUTPUT_STARTUP_PREFILL_SAMPLES 480U

#define DELAY_MS WWDG_CFR_W_4
#define DECAY_GAIN_Q15 31785     /* 0.97 in Q15 fixed-point */
#define FDN_DAMP_ALPHA_Q15 21269 /* 8 kHz one-pole cutoff at 48 kHz sample rate */
#define SAMPLE_RATE 48000U
#define AUDIO_SAMPLE_MAX 8388607
#define AUDIO_SAMPLE_MIN (-8388608)
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define CLOCK_CONFIG_TIMEOUT 1000000U
#define TARGET_CORE_CLOCK_HZ 416000000U

/* ADC - PC2 for room size */
#define ROOM_PIN 2
#define ANALOG_PORT GPIOC
#define ADC_CHANNEL 12 // ADC Channel for PC2
#define ADC_SAMPLES 16 // Number of samples for averaging
#define ADC_MAX_VALUE 4095U
#define ROOM_SIZE_Q12_MIN 2048U
#define ROOM_SIZE_Q12_MAX 4096U
#define ROOM_SIZE_Q12_STEP 64U
#define ROOM_SIZE_STEPS ((ROOM_SIZE_Q12_MAX - ROOM_SIZE_Q12_MIN) / ROOM_SIZE_Q12_STEP)

#define CHANNELS 4U
#define DIFFUSION_STEPS 1U

static volatile uint32_t systick_ms = 0;
static int32_t fdn_lp_state[CHANNELS];

static int32_t saturate_to_s24(int32_t sample)
{
    if (sample > AUDIO_SAMPLE_MAX)
    {
        return AUDIO_SAMPLE_MAX;
    }
    if (sample < AUDIO_SAMPLE_MIN)
    {
        return AUDIO_SAMPLE_MIN;
    }
    return (int32_t)sample;
}

static bool is_prime(uint32_t n)
{
    if (n < 2U)
        return false;
    if ((n & 1U) == 0U)
        return (n == 2U);
    for (uint32_t d = 3U; (d * d) <= n; d += 2U)
    {
        if ((n % d) == 0U)
            return false;
    }
    return true;
}

static uint32_t next_prime(uint32_t n)
{
    if (n <= 2U)
        return 2U;
    if ((n & 1U) == 0U)
        n++;
    while (!is_prime(n))
    {
        n += 2U;
    }
    return n;
}

/* Stored in Flash (.rodata) -> 0 bytes of RAM used */
static const uint8_t DIFF_PERM[DIFFUSION_STEPS][CHANNELS] = {
    {1U, 2U, 3U, 0U}, // Step 0: Rotate left by 1
    {2U, 3U, 0U, 1U}, // Step 1: Swap pairs
    {3U, 0U, 1U, 2U}  // Step 2: Rotate right by 1
};

static const float DIFF_SIGN[DIFFUSION_STEPS][CHANNELS] = {
    {1.0f, -1.0f, 1.0f, -1.0f},
    {1.0f, 1.0f, -1.0f, -1.0f},
    {-1.0f, 1.0f, -1.0f, 1.0f}};

static bool wait_for_clock_value(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    uint32_t timeout = CLOCK_CONFIG_TIMEOUT;
    while ((*reg & mask) != value)
    {
        if (timeout-- == 0U)
        {
            return false;
        }
    }
    return true;
}

static uint32_t room_size_from_adc(uint32_t adc_value)
{
    adc_value = MIN(adc_value, ADC_MAX_VALUE);
    uint32_t step = (adc_value * ROOM_SIZE_STEPS + (ADC_MAX_VALUE / 2U)) / ADC_MAX_VALUE;
    return ROOM_SIZE_Q12_MIN + (step * ROOM_SIZE_Q12_STEP);
}

static bool sys_init(void)
{
    RCC->CR |= RCC_CR_HSION;
    if (!wait_for_clock_value(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY))
    {
        return false;
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_HSI;
    if (!wait_for_clock_value(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_HSI))
    {
        return false;
    }

    /* Keep HCLK at 104 MHz while running the Cortex-M7 core at 416 MHz. */
    RCC->D1CFGR = (RCC->D1CFGR &
                   ~(RCC_D1CFGR_HPRE | RCC_D1CFGR_D1CPRE | RCC_D1CFGR_D1PPRE)) |
                  RCC_D1CFGR_HPRE_DIV4;
    RCC->D2CFGR &= ~(RCC_D2CFGR_D2PPRE1 | RCC_D2CFGR_D2PPRE2);
    RCC->D3CFGR &= ~RCC_D3CFGR_D3PPRE;

    PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS) |
                PWR_D3CR_VOS_1 | PWR_D3CR_VOS_0;
    if (!wait_for_clock_value(&PWR->D3CR, PWR_D3CR_VOSRDY, PWR_D3CR_VOSRDY))
    {
        return false;
    }

    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_1WS;
    (void)FLASH->ACR;

    RCC->CR &= ~RCC_CR_PLL1ON;
    if (!wait_for_clock_value(&RCC->CR, RCC_CR_PLL1RDY, 0U))
    {
        return false;
    }

    RCC->PLLCKSELR = (RCC->PLLCKSELR &
                      ~(RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM1)) |
                     (4U << RCC_PLLCKSELR_DIVM1_Pos);
    RCC->PLLCFGR = (RCC->PLLCFGR &
                    ~(RCC_PLLCFGR_PLL1RGE | RCC_PLLCFGR_PLL1VCOSEL |
                      RCC_PLLCFGR_PLL1FRACEN | RCC_PLLCFGR_DIVQ1EN |
                      RCC_PLLCFGR_DIVR1EN)) |
                   RCC_PLLCFGR_PLL1RGE_3 | RCC_PLLCFGR_DIVP1EN;
    RCC->PLL1DIVR = (51U << RCC_PLL1DIVR_N1_Pos) |
                    (1U << RCC_PLL1DIVR_P1_Pos);
    RCC->PLL1FRACR = 0U;

    RCC->CR |= RCC_CR_PLL1ON;
    if (!wait_for_clock_value(&RCC->CR, RCC_CR_PLL1RDY, RCC_CR_PLL1RDY))
    {
        return false;
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
    if (!wait_for_clock_value(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL1))
    {
        return false;
    }

    SystemCoreClockUpdate();
    if (SystemCoreClock != TARGET_CORE_CLOCK_HZ)
    {
        return false;
    }

    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_ADC3EN;
    ANALOG_PORT->MODER = (ANALOG_PORT->MODER & ~(3U << (ROOM_PIN * 2U))) |
                         (3U << (ROOM_PIN * 2U));
    ANALOG_PORT->PUPDR &= ~(3U << (ROOM_PIN * 2U));

    ADC3_COMMON->CCR = (ADC3_COMMON->CCR & ~ADC_CCR_CKMODE) |
                       ADC_CCR_CKMODE_0 | ADC_CCR_CKMODE_1;
    ADC3->CR = ADC_CR_ADVREGEN;
    for (volatile uint32_t delay = 0U; delay < 10000U; delay++)
    {
    }
    ADC3->CR |= ADC_CR_ADCAL;
    if (!wait_for_clock_value(&ADC3->CR, ADC_CR_ADCAL, 0U))
    {
        return false;
    }

    ADC3->CFGR = (ADC3->CFGR & ~ADC_CFGR_RES) | ADC_CFGR_RES_1;
    ADC3->SQR1 = (ADC3->SQR1 & ~(ADC_SQR1_L | ADC_SQR1_SQ1)) |
                 (ADC_CHANNEL << ADC_SQR1_SQ1_Pos);
    ADC3->SMPR2 = (ADC3->SMPR2 & ~ADC_SMPR2_SMP12) |
                  ADC_SMPR2_SMP12_0 | ADC_SMPR2_SMP12_2;
    ADC3->ISR = ADC_ISR_ADRDY;
    ADC3->CR |= ADC_CR_ADEN;
    if (!wait_for_clock_value(&ADC3->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY))
    {
        return false;
    }

    RCC->APB1LENR |= RCC_APB1LENR_TIM5EN;
    /* TIM5 runs at 104 MHz: 10 kHz counter, 2 Hz update rate. */
    TIM5->CR1 = 0U;
    TIM5->PSC = 10399;
    TIM5->ARR = 19999;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->SR = (uint32_t)~TIM_SR_UIF;
    TIM5->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM5_IRQn, 6U);
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    NVIC_EnableIRQ(TIM5_IRQn);
    TIM5->CR1 = TIM_CR1_CEN;

    return true;
}

static bool sys_fallback_to_hsi(void)
{
    RCC->CR |= RCC_CR_HSION;
    if (!wait_for_clock_value(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY))
    {
        return false;
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_HSI;
    if (!wait_for_clock_value(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_HSI))
    {
        return false;
    }

    RCC->D1CFGR &= ~(RCC_D1CFGR_HPRE | RCC_D1CFGR_D1CPRE | RCC_D1CFGR_D1PPRE);
    RCC->D2CFGR &= ~(RCC_D2CFGR_D2PPRE1 | RCC_D2CFGR_D2PPRE2);
    RCC->D3CFGR &= ~RCC_D3CFGR_D3PPRE;
    SystemCoreClockUpdate();
    return SystemCoreClock == 64000000U;
}

static volatile bool knob_meas_due = false;

void TIM5_IRQHandler(void)
{
    if ((TIM5->SR & TIM_SR_UIF) != 0U)
    {
        TIM5->SR = (uint32_t)~TIM_SR_UIF;
        knob_meas_due = true;
    }
}

int main(void)
{
    uint32_t echo_delay_samples[CHANNELS] = {1447, 1721, 2039, 2417};
    uint16_t diffusion_delay[DIFFUSION_STEPS][CHANNELS] = {
        {71, 107, 139, 173},
        {211, 263, 317, 379},
        {431, 509, 587, 661}};
    static int32_t input_buffer[ECHO_CHUNK_SAMPLES];
    static int32_t output_buffer[ECHO_CHUNK_SAMPLES];
    static int32_t silence_buffer[ECHO_CHUNK_SAMPLES];
    int32_t *echo_ring[CHANNELS] = {NULL};
    uint32_t echo_ring_length[CHANNELS] = {0U};
    uint32_t ring_write[CHANNELS] = {0U};
    int32_t *diffusion_ring[DIFFUSION_STEPS][CHANNELS] = {NULL};
    bool streams_were_active = false;
    bool output_prefilled = false;

    if (!sys_init())
    {
        if (SystemCoreClock == TARGET_CORE_CLOCK_HZ || !sys_fallback_to_hsi())
        {
            return 1;
        }
    }

    /* SETUP */
    for (uint32_t i = 0U; i < CHANNELS; i++)
    {
        echo_ring[i] = malloc(echo_delay_samples[i] * sizeof(*echo_ring[i]));
        if (echo_ring[i] == NULL)
        {
            for (uint32_t j = 0U; j <= i; j++)
            {
                free(echo_ring[j]);
            }
            return 1;
        }
        echo_ring_length[i] = echo_delay_samples[i];

        for (uint32_t j = 0U; j < DIFFUSION_STEPS; j++)
        {
            diffusion_ring[j][i] = malloc(diffusion_delay[j][i] * sizeof(*diffusion_ring[j][i]));
            if (diffusion_ring[j][i] == NULL)
            {
                free(diffusion_ring[j][i]);
                return 1;
            }
        }
        memset(echo_ring[i], 0, echo_delay_samples[i] * sizeof(*echo_ring[i]));

        for (uint32_t j = 0U; j < DIFFUSION_STEPS; j++)
        {
            memset(diffusion_ring[j][i], 0, diffusion_delay[j][i] * sizeof(*diffusion_ring[j][i]));
        }

        ring_write[i] = 0U;
    }

    UAC_Init();
    uint32_t tim6_clk_hz = (SystemCoreClock == TARGET_CORE_CLOCK_HZ)
                               ? (TARGET_CORE_CLOCK_HZ / 4U)
                               : SystemCoreClock;
    DAC_Audio_Init(tim6_clk_hz, SAMPLE_RATE);

    uint32_t last_room_size = 1U << 12;

    while (1)
    {
        if (knob_meas_due)
        {
            knob_meas_due = false;
            uint32_t room_total = 0;
            for (uint32_t i = 0U; i < ADC_SAMPLES; i++)
            {
                ADC3->ISR = ADC_ISR_EOC;
                ADC3->CR |= ADC_CR_ADSTART;
                if (!wait_for_clock_value(&ADC3->ISR, ADC_ISR_EOC, ADC_ISR_EOC))
                {
                    return 1;
                }
                room_total += ADC3->DR;
            }
            uint32_t new_room_size = room_size_from_adc(room_total / ADC_SAMPLES);

            if (new_room_size != last_room_size)
            {
                for (uint32_t ch = 0U; ch < CHANNELS; ch++)
                {
                    echo_ring_length[ch] = next_prime(
                        (uint32_t)(((uint64_t)echo_delay_samples[ch] * new_room_size) >> 12));
                    // Clear full capacity so later length increases cannot expose stale samples.
                    memset(echo_ring[ch], 0,
                           echo_delay_samples[ch] * sizeof(*echo_ring[ch]));
                    ring_write[ch] = 0U;
                }
                memset(fdn_lp_state, 0, sizeof(fdn_lp_state));
                last_room_size = new_room_size;
            }
        }
        if (!UAC_IsStreamActive())
        {
            if (streams_were_active)
            {
                __NOP();
            }
            streams_were_active = false;
            output_prefilled = false;
            __NOP();
            continue;
        }
        streams_were_active = true;

        if (!output_prefilled)
        {
            uint32_t prefilled = 0U;
            while (prefilled < OUTPUT_STARTUP_PREFILL_SAMPLES)
            {
                uint32_t remaining = OUTPUT_STARTUP_PREFILL_SAMPLES - prefilled;
                uint32_t chunk = MIN(remaining, ECHO_CHUNK_SAMPLES);
                uint32_t accepted = UAC_WriteOutputSamples(silence_buffer, chunk);
                if (accepted == 0U)
                {
                    __NOP();
                    continue;
                }
                prefilled += accepted;
            }
            output_prefilled = true;
        }

        uint32_t available = UAC_AvailableInputSamples();
        if (available == 0U)
        {
            __NOP();
            continue;
        }

        uint32_t readable = MIN(available, ECHO_CHUNK_SAMPLES);

        uint32_t read = UAC_ReadInputSamples(input_buffer, readable);
        if (read != 0U)
        {
            uint32_t ring_index[CHANNELS];

            for (uint32_t ch = 0U; ch < CHANNELS; ch++)
            {
                ring_index[ch] = ring_write[ch];
            }

            for (uint32_t i = 0U; i < read; i++)
            {
                int32_t dry = input_buffer[i];

                /* DIFFUSION STEPS - REDUCE NUMBER IF PACKET UNDERFLOW OR LATENCY*/
                static uint32_t diffusion_idx[DIFFUSION_STEPS][CHANNELS];
                int32_t vec[CHANNELS] = {dry, dry, dry, dry};

                for (uint32_t s = 0U; s < DIFFUSION_STEPS; s++)
                {
                    /* In here, put diffusion steps */
                    /* Delay -> invert and shuffle -> Hadamard matrix */

                    /* Delay */
                    int32_t delayed[CHANNELS];
                    for (uint32_t ch = 0U; ch < CHANNELS; ch++)
                    {
                        uint32_t idx = diffusion_idx[s][ch];
                        delayed[ch] = diffusion_ring[s][ch][idx];

                        diffusion_ring[s][ch][idx] = vec[ch];

                        idx++;
                        if (idx == diffusion_delay[s][ch])
                        {
                            idx = 0U;
                        }
                        diffusion_idx[s][ch] = idx;
                    }

                    /* Shuffle and invert */
                    for (uint32_t ch = 0U; ch < CHANNELS; ch++)
                    {
                        uint8_t src_ch = DIFF_PERM[s][ch];
                        vec[ch] = delayed[src_ch] * DIFF_SIGN[s][ch];
                    }

                    /* Hadamard pseudocode
                    out1 = (ch1 + ch2 + ch3 + ch4) >> 2;
                    out2 = (ch1 - ch2 + ch3 - ch4) >> 2;
                    out3 = (ch1 + ch2 - ch3 - ch4) >> 2;
                    out4 = (ch1 - ch2 - ch3 + ch4) >> 2;
                    */

                    int32_t a0 = vec[0] + vec[1];
                    int32_t a1 = vec[0] - vec[1];
                    int32_t a2 = vec[2] + vec[3];
                    int32_t a3 = vec[2] - vec[3];

                    vec[0] = (a0 + a2) >> 2;
                    vec[1] = (a1 + a3) >> 2;
                    vec[2] = (a0 - a2) >> 2;
                    vec[3] = (a1 - a3) >> 2;
                }

                int32_t wet = 0;

                for (uint32_t ch = 0U; ch < CHANNELS; ch++)
                {
                    /* Feedback Delay Network */
                    uint32_t index = ring_index[ch];
                    int32_t delayed = echo_ring[ch][index];

                    int64_t difference = (int64_t)delayed - fdn_lp_state[ch];
                    fdn_lp_state[ch] += (int32_t)((difference * FDN_DAMP_ALPHA_Q15) >> 15);

                    int32_t feedback = (int32_t)(((int64_t)fdn_lp_state[ch] * DECAY_GAIN_Q15) >> 15);

                    echo_ring[ch][index] = saturate_to_s24((int32_t)vec[ch] + feedback);

                    wet += delayed;

                    index++;
                    if (index == echo_ring_length[ch])
                    {
                        index = 0U;
                    }
                    ring_index[ch] = index;
                }

                wet >>= 2U;

                output_buffer[i] = (dry * 4 + wet * 6) >> 2;
            }

            for (uint32_t ch = 0U; ch < CHANNELS; ch++)
            {
                ring_write[ch] = ring_index[ch];
            }

            uint32_t written = 0U;
            while (written < read)
            {
                uint32_t remaining = read - written;
                uint32_t accepted = DAC_PushSamples(
                    &output_buffer[written], remaining);
                if (accepted == 0U)
                {
                    __NOP();
                    continue;
                }
                written += accepted;
            }
        }
        else
        {
            __NOP();
        }
    }

    return 0;
}