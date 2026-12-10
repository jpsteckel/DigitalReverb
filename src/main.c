#include "UAC.h"
#include <stm32h750xx.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

#define ECHO_CHUNK_PAIRS 128U
#define OUTPUT_STARTUP_PREFILL_PAIRS 480U

#define DELAY_MS WWDG_CFR_W_4
#define DECAY_GAIN_Q15 31785 /* 0.97 in Q15 fixed-point */
#define FDN_DAMP_ALPHA_Q15 21269 /* 8 kHz one-pole cutoff at 48 kHz sample rate */
#define SAMPLE_RATE 48000U
#define AUDIO_SAMPLE_MAX 8388607
#define AUDIO_SAMPLE_MIN (-8388608)
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define CLOCK_CONFIG_TIMEOUT 1000000U
#define TARGET_CORE_CLOCK_HZ 416000000U

#define CHANNELS 4U
#define DIFFUSION_STEPS 2U

static volatile uint32_t systick_ms = 0;
static int32_t fdn_lp_state_left[CHANNELS];
static int32_t fdn_lp_state_right[CHANNELS];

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
    return SystemCoreClock == TARGET_CORE_CLOCK_HZ;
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

int main(void)
{
    uint32_t echo_delay_pairs_left[CHANNELS] = {1447, 1721, 2039, 2417};
    uint32_t echo_delay_pairs_right[CHANNELS] = {1459, 1733, 2053, 2437};
    uint16_t diffusion_delay[DIFFUSION_STEPS][CHANNELS] = {
        {71, 107, 139, 173},
        {211, 263, 317, 379},
        {431, 509, 587, 661}};
    static int32_t input_buffer[ECHO_CHUNK_PAIRS * 2U];
    static int32_t output_buffer[ECHO_CHUNK_PAIRS * 2U];
    static int32_t silence_buffer[ECHO_CHUNK_PAIRS * 2U];
    int32_t *echo_ring_left[CHANNELS] = {NULL};
    int32_t *echo_ring_right[CHANNELS] = {NULL};
    uint32_t ring_write_left[CHANNELS] = {0U};
    uint32_t ring_write_right[CHANNELS] = {0U};
    int32_t *diffusion_ring[DIFFUSION_STEPS][CHANNELS] = {NULL};
    bool streams_were_active = false;
    bool output_prefilled = false;

    if (!sys_init() && !sys_fallback_to_hsi())
    {
        return 1;
    }

    /* SETUP */
    /* Can this be done quicker? Maybe. */
    for (uint32_t i = 0U; i < CHANNELS; i++)
    {
        echo_ring_left[i] = malloc(echo_delay_pairs_left[i] * sizeof(*echo_ring_left[i]));
        echo_ring_right[i] = malloc(echo_delay_pairs_right[i] * sizeof(*echo_ring_right[i]));
        if (echo_ring_left[i] == NULL || echo_ring_right[i] == NULL)
        {
            for (uint32_t j = 0U; j <= i; j++)
            {
                free(echo_ring_left[j]);
                free(echo_ring_right[j]);
            }
            return 1;
        }

        for (uint32_t j = 0U; j < DIFFUSION_STEPS; j++)
        {
            diffusion_ring[j][i] = malloc(diffusion_delay[j][i] * sizeof(*diffusion_ring[j][i]));
            if (diffusion_ring[j][i] == NULL)
            {
                for (uint32_t d = 0U; d <= j; d++)
                {
                    free(diffusion_ring[j][i]);
                }
                return 1;
            }
        }
        memset(echo_ring_left[i], 0, echo_delay_pairs_left[i] * sizeof(*echo_ring_left[i]));
        memset(echo_ring_right[i], 0, echo_delay_pairs_right[i] * sizeof(*echo_ring_right[i]));

        for (uint32_t j = 0U; j < DIFFUSION_STEPS; j++)
        {
            memset(diffusion_ring[j][i], 0, diffusion_delay[j][i] * sizeof(*diffusion_ring[j][i]));
        }

        ring_write_left[i] = 0U;
        ring_write_right[i] = 0U;
    }

    UAC_Init();

    while (1)
    {
        if (!UAC_AreBothStreamsActive())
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
            while (prefilled < OUTPUT_STARTUP_PREFILL_PAIRS)
            {
                uint32_t remaining = OUTPUT_STARTUP_PREFILL_PAIRS - prefilled;
                uint32_t chunk = MIN(remaining, ECHO_CHUNK_PAIRS);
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

        uint32_t readable = MIN(available, ECHO_CHUNK_PAIRS);

        /* "Why am I not using functions or structs?", you may ask.
        I've tried and I just can't get the processing time down enough to not get packet underflow.
        This makes it way harder for you to read but it makes me understand it better and it costs less on the CPU.
        */

        uint32_t read = UAC_ReadInputSamples(input_buffer, readable);
        if (read != 0U)
        {
            uint32_t ring_index_left[CHANNELS];
            uint32_t ring_index_right[CHANNELS];

            for (uint32_t ch = 0U; ch < CHANNELS; ch++)
            {
                ring_index_left[ch] = ring_write_left[ch];
                ring_index_right[ch] = ring_write_right[ch];
            }

            for (uint32_t i = 0U; i < read; i++)
            {
                int32_t dry_l = input_buffer[i * 2U];
                int32_t dry_r = input_buffer[i * 2U + 1];

                /* DIFFUSION STEPS - REDUCE NUMBER IF PACKET UNDERFLOW OR LATENCY*/
                static uint32_t diffusion_idx[DIFFUSION_STEPS][CHANNELS];
                int32_t vec[CHANNELS] = {dry_l, dry_r, dry_l, dry_r};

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

                int32_t wet_left = 0;
                int32_t wet_right = 0;

                for (uint32_t ch = 0U; ch < CHANNELS; ch++)
                {
                    /* Feedback Delay Network */
                    uint32_t left_index = ring_index_left[ch];
                    uint32_t right_index = ring_index_right[ch];
                    int32_t delayed_left = echo_ring_left[ch][left_index];
                    int32_t delayed_right = echo_ring_right[ch][right_index];

                    int64_t difference_left =
                        (int64_t)delayed_left - fdn_lp_state_left[ch];
                    int64_t difference_right =
                        (int64_t)delayed_right - fdn_lp_state_right[ch];
                    fdn_lp_state_left[ch] += (int32_t)(
                        (difference_left * FDN_DAMP_ALPHA_Q15) >> 15);
                    fdn_lp_state_right[ch] += (int32_t)(
                        (difference_right * FDN_DAMP_ALPHA_Q15) >> 15);

                    int32_t feedback_left = (int32_t)(
                        ((int64_t)fdn_lp_state_left[ch] * DECAY_GAIN_Q15) >> 15);
                    int32_t feedback_right = (int32_t)(
                        ((int64_t)fdn_lp_state_right[ch] * DECAY_GAIN_Q15) >> 15);

                    echo_ring_left[ch][left_index] = saturate_to_s24(
                        (int32_t)vec[ch] + feedback_left);
                    echo_ring_right[ch][right_index] = saturate_to_s24(
                        (int32_t)vec[ch] + feedback_right);

                    wet_left += delayed_left;
                    wet_right += delayed_right;

                    left_index++;
                    if (left_index == echo_delay_pairs_left[ch])
                    {
                        left_index = 0U;
                    }
                    right_index++;
                    if (right_index == echo_delay_pairs_right[ch])
                    {
                        right_index = 0U;
                    }
                    ring_index_left[ch] = left_index;
                    ring_index_right[ch] = right_index;
                }

                wet_left >>= (CHANNELS == 4U) ? 2U : 1U;
                wet_right >>= (CHANNELS == 4U) ? 2U : 1U;

                output_buffer[i * 2U] = (dry_l * 4 + wet_left * 6) >> 2;
                output_buffer[i * 2U + 1U] = (dry_r * 4 + wet_right * 6) >> 2;
            }

            for (uint32_t ch = 0U; ch < CHANNELS; ch++)
            {
                ring_write_left[ch] = ring_index_left[ch];
                ring_write_right[ch] = ring_index_right[ch];
            }

            uint32_t written = 0U;
            while (written < read)
            {
                uint32_t remaining = read - written;
                uint32_t accepted = UAC_WriteOutputSamples(
                    &output_buffer[written * 2U], remaining);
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