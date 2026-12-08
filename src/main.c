#include "UAC.h"
#include <stm32h750xx.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>

#define ECHO_CHUNK_PAIRS 128U
#define OUTPUT_STARTUP_PREFILL_PAIRS 480U

#define DELAY_MS WWDG_CFR_W_4
#define DECAY_GAIN_Q15 14746 /* 0.45 in Q15 fixed-point */
#define SAMPLE_RATE 48000U
#define AUDIO_SAMPLE_MAX 8388607
#define AUDIO_SAMPLE_MIN (-8388608)
#define MIN(a, b) ((a) < (b) ? (a) : (b))

#define CHANNELS 4U

static volatile uint32_t systick_ms = 0;

static int32_t saturate_to_s24(int64_t sample)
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

void sys_init(void)
{
    // SystemCoreClockUpdate();
    // SysTick_Config(SystemCoreClock / 1000U);
}
/*
void SysTick_Handler(void) {
    systick_ms++;
    if (systick_ms >= 5000U) {
        systick_ms = 0;
    }
}
*/
int main(void)
{
    uint32_t echo_delay_pairs_left[CHANNELS] = {1447, 1721, 2039, 2417};
    uint32_t echo_delay_pairs_right[CHANNELS] = {1459, 1733, 2053, 2437};
    static int32_t input_buffer[ECHO_CHUNK_PAIRS * 2U];
    static int32_t output_buffer[ECHO_CHUNK_PAIRS * 2U];
    static int32_t silence_buffer[ECHO_CHUNK_PAIRS * 2U];
    int32_t *echo_ring_left[CHANNELS] = {NULL};
    int32_t *echo_ring_right[CHANNELS] = {NULL};
    uint32_t ring_write_left[CHANNELS] = {0U};
    uint32_t ring_write_right[CHANNELS] = {0U};

    bool streams_were_active = false;
    bool output_prefilled = false;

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
        memset(echo_ring_left[i], 0, echo_delay_pairs_left[i] * sizeof(*echo_ring_left[i]));
        memset(echo_ring_right[i], 0, echo_delay_pairs_right[i] * sizeof(*echo_ring_right[i]));
        ring_write_left[i] = 0U;
        ring_write_right[i] = 0U;
    }

    sys_init();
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
                int32_t dry_left = input_buffer[i * 2U];
                int32_t dry_right = input_buffer[i * 2U + 1U];
                int32_t wet_left = 0;
                int32_t wet_right = 0;

                for (uint32_t ch = 0U; ch < CHANNELS; ch++)
                {
                    uint32_t left_index = ring_index_left[ch];
                    uint32_t right_index = ring_index_right[ch];
                    int32_t delayed_left = echo_ring_left[ch][left_index];
                    int32_t delayed_right = echo_ring_right[ch][right_index];

                    int64_t feedback_left =
                        ((int64_t)delayed_left * DECAY_GAIN_Q15) / 32768;
                    int64_t feedback_right =
                        ((int64_t)delayed_right * DECAY_GAIN_Q15) / 32768;

                    echo_ring_left[ch][left_index] = saturate_to_s24(
                        (int64_t)dry_left + feedback_left);
                    echo_ring_right[ch][right_index] = saturate_to_s24(
                        (int64_t)dry_right + feedback_right);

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

                output_buffer[i * 2U] = (dry_left * 3 + wet_left * 2) >> 2;
                output_buffer[i * 2U + 1U] = (dry_right * 3 + wet_right * 2) >> 2;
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